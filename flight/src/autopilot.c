#include "flight/autopilot.h"

#include <string.h>

#include "supervisor/telemetry.h"

// Pilot channels in the supervisor's status frame, then its own status.
enum
{
  StickRoll = 0,
  StickPitch = 1,
  TaskSwitch = 6
};
enum
{
  StatusMode = 3,
  StatusArmed = 4,
  StatusRadio = 8,
  StatusMotorLocked = 32
};

enum
{
  LandedAfterMs = 2000
};
enum
{
  StickRest = 220,
  StickRestMs = 500
}; // raw units, a quarter of the travel
enum
{
  DetourPeriodMs = 50
};
enum
{
  SwitchHighUs = 1700,
  SwitchLowUs = 1300
};

// Without a radio: how long the motor may run, and how long to wait at home for the pilot.
enum
{
  MotorWithoutRadioMs = 150000,
  WaitAtHomeMs = 20000
};

static const float STEP = EstimatorPeriodMs / 1000.0f;
// Of one lithium polymer cell, also while the motor pulls. Below the lowest one the motor controller soon
// stops the motor by itself.
static const float CELL_FULL = 4.2f, CELL_EMPTY = 3.3f, CELL_BROKEN = 2.0f; // V
static const float CELL_SMOOTHING = 0.05f;                                  // per reading, so over 0.4 seconds
static const uint32_t EMPTY_AFTER_MS = 2000;
static const float STICK_CENTRE = 0.08f;                   // smaller movements do nothing
static const float BANK_PER_SECOND = 60 * FLIGHT_PI / 180; // at full stick
static const float LEVEL_WITHIN = 5 * FLIGHT_PI / 180;
static const float CIRCLE_BANK = 20 * FLIGHT_PI / 180;
static const float LEVEL_BELOW = 2; // m
static const float HOMEWARD = 50 * FLIGHT_PI / 180;
static const float MARGIN_PER_WIND = 1.5f;                         // m for each m/s
static const float MARGIN_IN_HURRY = 15;                           // m, because it may still speed up in the turn
static const float TURN_BACK_MARGIN = 12, TURNED_BACK_MARGIN = 20; // m

void AutopilotInit(Autopilot* _a, const ControlConfig* _config)
{
  memset(_a, 0, sizeof *_a);
  EstimatorInit(&_a->estimator);
  ControlInit(&_a->controller, _config);
  ObstaclesInit(&_a->obstacles);
  CrsfParserInit(&_a->parser);
  _a->status = AutopilotAligning;
}

bool AutopilotSetMission(Autopilot* _a, const Mission* _mission)
{
  if (!MissionValid(_mission, AUTOPILOT_MIN_HEIGHT, AUTOPILOT_MAX_HEIGHT))
    return false;
  _a->mission = *_mission;
  _a->hasMission = true;
  _a->nextPoint = 0;
  _a->retriedPoint = -1;
  return true;
}

static float Stick(const Autopilot* _a, int _channel)
{
  const float value = (float)((int)_a->pilotRaw[_channel] - (int)_a->centreRaw[_channel]) / 820.0f;
  return fabsf(value) < STICK_CENTRE ? 0 : Limit(value, -1, 1);
}

// The steepest bank when there is no obstacle to avoid.
static float GentleBank(const Autopilot* _a)
{
  const float maxBank = _a->controller.config.maxBank;
  return ObstaclesCamera(&_a->obstacles) ? fminf(CAMERA_BANK, maxBank) : maxBank;
}

// Takes the present bank and height as target. A glider that is nearly level becomes level.
static void TakeControl(Autopilot* _a)
{
  const Estimator* e = &_a->estimator;
  const ControlConfig* k = &_a->controller.config;
  ControlEngage(&_a->controller, e);
  _a->target.bank = fabsf(e->roll) < 2 * LEVEL_WITHIN ? 0 : Limit(e->roll, -k->maxBank, k->maxBank);
  _a->target.height = Limit(EstimatorHeight(e), AUTOPILOT_MIN_HEIGHT, AUTOPILOT_MAX_HEIGHT);
  _a->target.speed = k->cruiseSpeed;
  _a->sticksCount = false;
  _a->movedMs = e->nowMs;
  _a->task = TaskHold;
  _a->sticksTookOver = _a->lost = false;
  _a->detour.needed = _a->search.busy = _a->blind = false;
  _a->detour.bank = 0;
}

// The pilot may have trimmed the sticks, or still hold one while switching over. They count only
// after both have rested for a moment, and that position is their centre.
static bool SticksRested(Autopilot* _a)
{
  if (_a->sticksCount)
    return true;
  for (int i = 0; i < 2; ++i)
  {
    const int moved = (int)_a->pilotRaw[i] - (int)_a->centreRaw[i];
    const int offset = (int)_a->pilotRaw[i] - 992;
    const bool resting = moved > -20 && moved < 20 && offset > -StickRest && offset < StickRest;
    if (resting)
      continue;
    _a->centreRaw[i] = _a->pilotRaw[i];
    _a->movedMs = _a->estimator.nowMs;
  }
  _a->sticksCount = _a->estimator.nowMs - _a->movedMs > StickRestMs;
  return _a->sticksCount;
}

static bool SticksMoved(Autopilot* _a)
{
  return SticksRested(_a) && (Stick(_a, StickRoll) != 0 || Stick(_a, StickPitch) != 0);
}

// The sticks move the targets, and the glider keeps what it has when the pilot lets go.
static void FollowSticks(Autopilot* _a)
{
  if (!SticksRested(_a))
    return;
  const ControlConfig* k = &_a->controller.config;
  const float roll = Stick(_a, StickRoll), forward = Stick(_a, StickPitch);
  if (roll != 0)
  {
    _a->target.bank = Limit(_a->target.bank + roll * BANK_PER_SECOND * STEP, -k->maxBank, k->maxBank);
  }
  else if (fabsf(_a->target.bank) < LEVEL_WITHIN)
  {
    _a->target.bank = 0;
  }
  const float height = _a->target.height - forward * 2 * k->maxClimb * STEP;
  _a->target.height = Limit(height, AUTOPILOT_MIN_HEIGHT, AUTOPILOT_MAX_HEIGHT);
}

static AutopilotStatus Judge(Autopilot* _a)
{
  const Estimator* e = &_a->estimator;
  if (!e->aligned)
    return e->missing == SensorCount ? AutopilotAligning : AutopilotSensorFault;
  if (!EstimatorHealthy(e))
    return AutopilotSensorFault;
  const bool still = Vec3fNorm(e->rates) < Radians(3) && Vec3fNorm(e->state.velocity) < 1;
  if (!still)
    _a->stillMs = e->nowMs;
  if (e->nowMs - _a->stillMs > LandedAfterMs)
    return AutopilotLanded;
  // Once it flies, it may also glide down below the minimum.
  if (!_a->flying && EstimatorHeight(e) < AUTOPILOT_MIN_HEIGHT)
    return AutopilotTooLow;
  return AutopilotReady;
}

// Channel 7: up flies the route, the middle holds bank and height, down flies home. A transmitter
// that does not use this channel sends the middle.
static AutopilotTask ReadTaskSwitch(const Autopilot* _a)
{
  const uint16_t us = CrsfRawToUs(_a->pilotRaw[TaskSwitch]);
  if (us > SwitchHighUs && _a->mission.routeCount > 0)
    return TaskRoute;
  return us < SwitchLowUs ? TaskHome : TaskHold;
}

static bool KnowsPosition(const Autopilot* _a)
{
  return EstimatorSensorOk(&_a->estimator, SensorGnss);
}

static float CircleBank(const Autopilot* _a)
{
  return _a->target.bank < 0 ? -CIRCLE_BANK : CIRCLE_BANK;
}

// The same, but remembers the path, so that it can be tried for obstacles.
static void FlyTo(Autopilot* _a, GroundPoint _to)
{
  _a->wanted.straight = true;
  _a->wanted.course = GuideCourse(&_a->estimator, _to);
  _a->target.bank = GuideTo(&_a->estimator, _to, _a->controller.config.rollTime);
}

static void StartLeg(Autopilot* _a, int _point)
{
  _a->nextPoint = _point % _a->mission.routeCount;
  _a->legStart = GuidePosition(&_a->estimator);
}

// Slowly, because a sudden step would stop the motor or run it at full power in a turn.
static void ChangeHeight(Autopilot* _a, float _height)
{
  const float step = 0.6f * _a->controller.config.maxClimb * STEP;
  _a->target.height += Limit(_height - _a->target.height, -step, step);
}

static void FlyRoute(Autopilot* _a)
{
  const Mission* m = &_a->mission;
  const Waypoint* to = &m->route[_a->nextPoint];
  if (GuideLegDone(&_a->estimator, _a->legStart, to->at))
  {
    // The next leg starts at the waypoint, so the track does not depend on the last turn.
    _a->legStart = to->at;
    _a->nextPoint = (_a->nextPoint + 1) % m->routeCount;
    _a->retriedPoint = -1;
    to = &m->route[_a->nextPoint];
  }
  FlyTo(_a, GuideAim(&_a->estimator, _a->legStart, to->at));
  ChangeHeight(_a, to->height);
}

static bool NearHome(const Autopilot* _a)
{
  return GuideDistance(GuidePosition(&_a->estimator), _a->mission.home.at) < 1.5f * HOME_RADIUS;
}

static void FlyHome(Autopilot* _a)
{
  const Waypoint* home = &_a->mission.home;
  FlyTo(_a, home->at);
  _a->wanted.straight = !NearHome(_a); // then along the circle
  _a->target.bank = GuideCircle(&_a->estimator, home->at, HOME_RADIUS, _a->controller.config.rollTime);
  // It does not come down on the way, because it does not know what stands there.
  ChangeHeight(_a, NearHome(_a) ? home->height : fmaxf(_a->target.height, home->height));
}

static void Descend(Autopilot* _a)
{
  // Around home if it got there, otherwise where it is.
  const bool home = _a->atHome && KnowsPosition(_a);
  _a->target.bank = home ? GuideCircle(&_a->estimator, _a->mission.home.at, HOME_RADIUS, _a->controller.config.rollTime) : CircleBank(_a);
  // The motor is off, so this only makes it hurry down through rising air.
  _a->target.height = 0;
  // Close to the ground it levels the wings, so that no wing tip touches first.
  if (EstimatorHeight(&_a->estimator) < LEVEL_BELOW)
    _a->target.bank = Limit(_a->target.bank, -LEVEL_WITHIN, LEVEL_WITHIN);
}

// Decides what to do without a pilot. Once it descends it does not change its mind.
static AutopilotTask LostTask(Autopilot* _a)
{
  const uint32_t now = _a->estimator.nowMs;
  if (!_a->lost)
  {
    _a->lost = true;
    _a->lostMs = now;
    _a->atHome = _a->descending = false;
  }
  if (!_a->hasMission || !KnowsPosition(_a))
    _a->descending = true;
  if (!_a->atHome && _a->hasMission && NearHome(_a))
  {
    _a->atHome = true;
    _a->atHomeMs = now;
  }
  if (_a->atHome && now - _a->atHomeMs > WaitAtHomeMs)
    _a->descending = true;
  if (now - _a->lostMs > MotorWithoutRadioMs)
    _a->descending = true;
  return _a->descending ? TaskDescend : TaskHome;
}

static AutopilotTask PilotTask(Autopilot* _a)
{
  const AutopilotTask chosen = ReadTaskSwitch(_a);
  const bool switched = chosen != _a->chosen;
  _a->chosen = chosen;
  const bool moved = SticksMoved(_a);
  if (_a->lost)
  {
    // The radio is back. The motor does not start again, and the glider does not fly off
    // along its route, before the pilot shows to be there.
    if (!switched && !moved)
    {
      if (_a->descending)
        return TaskDescend;
      return KnowsPosition(_a) ? TaskHome : TaskNoPosition;
    }
    _a->lost = false;
  }
  if (switched)
    _a->sticksTookOver = false;
  if (moved)
    _a->sticksTookOver = true;
  if (chosen == TaskHold || _a->sticksTookOver || !_a->hasMission)
    return TaskHold;
  return KnowsPosition(_a) ? chosen : TaskNoPosition;
}

// Notices in time that the glider would leave the area. Stays on until it flies towards home with
// room to spare.
static bool TurningBack(Autopilot* _a)
{
  if (!_a->hasMission || !KnowsPosition(_a))
    return false;
  const Estimator* e = &_a->estimator;
  const ControlConfig* k = &_a->controller.config;
  const bool already = _a->task == TaskTurnBack;
  const WayOut wayOut = GuideWayOut(&_a->mission, e, GentleBank(_a), k->rollTime);
  if (!already)
    _a->turnBackBank = wayOut.bank;
  if (already && !GuideFaces(e, _a->mission.home.at, HOMEWARD))
    return true;
  // Gusts grow with the wind and push further than predicted.
  const float extra = MARGIN_PER_WIND * hypotf(e->state.windNorth, e->state.windEast) + MARGIN_IN_HURRY * _a->controller.hurry;
  return wayOut.room < extra + (already ? TURNED_BACK_MARGIN : TURN_BACK_MARGIN);
}

static void TurnBack(Autopilot* _a)
{
  const GroundPoint home = _a->mission.home.at;
  // The same way round until it faces home, or it could sway between two borders in a corner.
  if (GuideFaces(&_a->estimator, home, HOMEWARD))
    _a->turnBackBank = 0;
  FlyTo(_a, home);
  if (_a->turnBackBank != 0)
    _a->target.bank = _a->turnBackBank;
}

// Without a picture it must not fly low. It climbs in a circle, because it knows that place best.
static void ClimbBlind(Autopilot* _a, float _heightBefore)
{
  if (_a->target.height < AUTOPILOT_BLIND_HEIGHT)
  {
    _a->target.height = _heightBefore;
    ChangeHeight(_a, AUTOPILOT_BLIND_HEIGHT);
  }
  const float enough = AUTOPILOT_BLIND_HEIGHT - (_a->blind ? 2.0f : 5.0f);
  _a->blind = EstimatorHeight(&_a->estimator) < enough;
  if (!_a->blind)
    return;
  _a->target.bank = CircleBank(_a);
  _a->wanted.straight = false;
}

static void AvoidObstacles(Autopilot* _a)
{
  const Estimator* e = &_a->estimator;
  const ControlConfig* k = &_a->controller.config;
  _a->target.bank = Limit(_a->target.bank, -GentleBank(_a), GentleBank(_a));
  if (!ObstaclesCamera(&_a->obstacles) || !KnowsPosition(_a))
  {
    _a->detour.needed = _a->search.busy = false;
    return;
  }
  const Mission* mission = _a->hasMission ? &_a->mission : NULL;
  if (!_a->search.busy && e->nowMs - _a->detourMs >= DetourPeriodMs)
  {
    _a->detourMs = e->nowMs;
    _a->wanted.bank = _a->target.bank;
    _a->wanted.now = _a->task == TaskTurnBack;
    DetourStart(&_a->search, &_a->obstacles, mission, e, k, &_a->wanted, &_a->detour);
  }
  // Until the search has finished, the glider flies on with the previous answer.
  if (_a->search.busy)
    DetourContinue(&_a->search, mission, e, &_a->detour);
  _a->target.bank = _a->detour.bank;
  if (!_a->detour.needed)
    return;
  // Once it turns to that side, the way back into the area also goes round there, or the two would
  // never agree.
  if (_a->turnBackBank * _a->detour.bank < 0 && e->roll * _a->detour.bank > 0 && fabsf(e->roll) > Radians(10))
    _a->turnBackBank = -_a->turnBackBank;
}

static void SetTarget(Autopilot* _a)
{
  AutopilotTask task;
  if (_a->radio)
  {
    task = PilotTask(_a);
  }
  else
  {
    task = LostTask(_a);
    _a->sticksCount = false; // after contact returns they must first rest again
    _a->movedMs = _a->estimator.nowMs;
  }
  if (task != TaskDescend && task != TaskHome && TurningBack(_a))
    task = TaskTurnBack;

  const AutopilotTask before = _a->task;
  _a->task = task;
  if (before == TaskDescend && task != TaskDescend)
  {
    _a->target.height = Limit(EstimatorHeight(&_a->estimator), AUTOPILOT_MIN_HEIGHT, AUTOPILOT_MAX_HEIGHT);
  }
  const float heightBefore = _a->target.height;
  _a->wanted.straight = false;
  // In hold mode it flies straight on after a detour, as after the border.
  if (task == TaskHold && _a->detour.needed)
    _a->target.bank = 0;
  switch (task)
  {
  case TaskHold:
    if (before == TaskTurnBack)
      _a->target.bank = 0;
    FollowSticks(_a);
    break;
  case TaskRoute:
    // After turning back it tries this waypoint once more. Then it skips it, or it might turn
    // back forever.
    if (before != TaskRoute)
    {
      const bool again = before == TaskTurnBack && _a->nextPoint == _a->retriedPoint;
      _a->retriedPoint = before == TaskTurnBack ? _a->nextPoint : -1;
      StartLeg(_a, _a->nextPoint + (again ? 1 : 0));
    }
    FlyRoute(_a);
    break;
  case TaskHome:
    FlyHome(_a);
    break;
  case TaskTurnBack:
    TurnBack(_a);
    break;
  case TaskNoPosition:
    _a->target.bank = CircleBank(_a);
    break;
  case TaskDescend:
    Descend(_a);
    break;
  }
  const bool seeing = !ObstaclesCamera(&_a->obstacles) || ObstaclesCanSee(&_a->obstacles, _a->estimator.nowMs);
  if (seeing || task == TaskDescend)
    _a->blind = false;
  else
    ClimbBlind(_a, heightBefore);
  AvoidObstacles(_a);
  const float maxBank = _a->controller.config.maxBank;
  _a->target.bank = Limit(_a->target.bank, -maxBank, maxBank);
}

void AutopilotImu(Autopilot* _a, const ImuSample* _sample, uint32_t _nowMs)
{
  EstimatorImu(&_a->estimator, _sample, _nowMs);
  _a->status = Judge(_a);
  if (_a->flying)
  {
    SetTarget(_a);
  }
  else
  {
    // Follow along, so that the first command fits the present flight.
    TakeControl(_a);
    _a->chosen = ReadTaskSwitch(_a);
  }
  const bool motor = _a->motorAvailable && !_a->batteryEmpty && _a->task != TaskDescend;
  const float full = _a->cellVoltage > 0 ? _a->cellVoltage / CELL_FULL : 1;
  _a->output = ControlUpdate(&_a->controller, &_a->estimator, &_a->target, motor ? full : 0);
  if (!_a->flying)
    return;
  if (ControlChecksTube(&_a->controller))
    EstimatorCheckTube(&_a->estimator, _a->controller.expectedSpeed);
  if (ControlExpectsSpeed(&_a->controller) && ControlSurelyPowered(&_a->controller))
    EstimatorExpectedSpeed(&_a->estimator, _a->controller.expectedSpeed);
}

// The motor makes the voltage dip, and it rises again when the motor stops. So once it is empty, that
// stays so, or the motor would start again and again.
void AutopilotBattery(Autopilot* _a, float _cellVoltage)
{
  if (_cellVoltage < CELL_BROKEN)
    return; // no battery can feed this computer so badly, so the measurement fails
  const float share = _a->cellVoltage > 0 ? CELL_SMOOTHING : 1;
  _a->cellVoltage += share * (_cellVoltage - _a->cellVoltage);
  if (_a->cellVoltage > CELL_EMPTY)
    _a->cellGoodMs = _a->estimator.nowMs;
  else if (_a->estimator.nowMs - _a->cellGoodMs > EMPTY_AFTER_MS)
    _a->batteryEmpty = true;
}

void AutopilotObstacles(Autopilot* _a, const ObstacleScan* _scan)
{
  ObstaclesScan(&_a->obstacles, _scan);
}

void AutopilotSupervisorByte(Autopilot* _a, uint8_t _byte)
{
  CrsfFrame frame;
  uint16_t raw[CrsfChannels];
  if (!CrsfParserFeed(&_a->parser, _byte, &frame) || !CrsfDecodeChannels(&frame, raw))
    return;
  memcpy(_a->pilotRaw, raw, sizeof raw);
  const unsigned status = raw[AutopilotStatusChannel];
  _a->flying = (status & StatusMode) == ModeAutopilot;
  _a->motorAvailable = (status & StatusArmed) != 0 && (status & StatusMotorLocked) == 0;
  _a->radio = (status & StatusRadio) != 0;
}

static uint16_t SurfaceRaw(float _value)
{
  return CrsfUsToRaw((uint16_t)(1500.5f + 500 * _value));
}

static ReportedTask TaskForPilot(AutopilotTask _task)
{
  switch (_task)
  {
  case TaskHold:
    return ReportedHold;
  case TaskRoute:
    return ReportedRoute;
  case TaskHome:
    return ReportedHome;
  case TaskTurnBack:
    return ReportedTurnBack;
  case TaskNoPosition:
    return ReportedNoPosition;
  case TaskDescend:
    return ReportedDescend;
  }
  return ReportedNothing;
}

// What the pilot sees on the transmitter. An estimate that is too poor to fly on is not shown.
static FlightReport ReportForPilot(const Autopilot* _a)
{
  const Estimator* e = &_a->estimator;
  FlightReport report = {.task = TaskForPilot(_a->task)};
  report.cellKnown = _a->cellVoltage > 0;
  report.cellMv = (int32_t)(Limit(_a->cellVoltage, 0, 100) * 1000 + 0.5f);
  report.heightKnown = report.airspeedKnown = EstimatorHealthy(e);
  if (report.heightKnown)
  {
    report.heightDm = (int32_t)(Limit(EstimatorHeight(e), -1000, 1000) * 10);
    report.airspeedDms = (int32_t)(Limit(EstimatorAirspeedNow(e), 0, 1000) * 10 + 0.5f);
  }
  return report;
}

void AutopilotFrame(Autopilot* _a, uint8_t _out[CrsfChannelsFrame])
{
  uint16_t raw[CrsfChannels];
  for (int i = 0; i < CrsfChannels; ++i)
    raw[i] = 992;
  raw[0] = CrsfUsToRaw((uint16_t)(1000.5f + 1000 * _a->output.throttle));
  raw[1] = SurfaceRaw(_a->output.aileron);
  raw[2] = SurfaceRaw(-_a->output.elevator); // longer pulses lower the nose
  raw[3] = SurfaceRaw(_a->output.rudder);
  const FlightReport report = ReportForPilot(_a);
  TelemetryPackReport(&report, raw);
  raw[14] = CrsfUsToRaw(_a->status == AutopilotReady ? 2000 : 1000);
  _a->counter = (uint16_t)((_a->counter + 1u) & CrsfRawMax);
  raw[15] = _a->counter;
  CrsfEncodeChannels(raw, _out);
}
