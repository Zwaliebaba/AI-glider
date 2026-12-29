#include "flight/autopilot.h"

#include <string.h>

#include "supervisor/telemetry.h"

// Pilot channels in the supervisor's status frame, then its own status.
enum
{
  STICK_ROLL = 0,
  STICK_PITCH = 1,
  TASK_SWITCH = 6
};
enum
{
  STATUS_MODE = 3,
  STATUS_ARMED = 4,
  STATUS_RADIO = 8,
  STATUS_MOTOR_LOCKED = 32
};

enum
{
  LANDED_AFTER_MS = 2000
};
enum
{
  STICK_REST = 220,
  STICK_REST_MS = 500
}; // raw units, a quarter of the travel
enum
{
  DETOUR_PERIOD_MS = 50
};
enum
{
  SWITCH_HIGH_US = 1700,
  SWITCH_LOW_US = 1300
};

// Without a radio: how long the motor may run, and how long to wait at home for the pilot.
enum
{
  MOTOR_WITHOUT_RADIO_MS = 150000,
  WAIT_AT_HOME_MS = 20000
};

static const float STEP = ESTIMATOR_PERIOD_MS / 1000.0f;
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

void autopilot_init(Autopilot* a, const ControlConfig* config)
{
  memset(a, 0, sizeof *a);
  estimator_init(&a->estimator);
  control_init(&a->controller, config);
  obstacles_init(&a->obstacles);
  CrsfParserInit(&a->parser);
  a->status = AUTOPILOT_ALIGNING;
}

bool autopilot_set_mission(Autopilot* a, const Mission* mission)
{
  if (!mission_valid(mission, AUTOPILOT_MIN_HEIGHT, AUTOPILOT_MAX_HEIGHT))
    return false;
  a->mission = *mission;
  a->has_mission = true;
  a->next_point = 0;
  a->retried_point = -1;
  return true;
}

static float stick(const Autopilot* a, int channel)
{
  const float value = (float)((int)a->pilot_raw[channel] - (int)a->centre_raw[channel]) / 820.0f;
  return fabsf(value) < STICK_CENTRE ? 0 : limit(value, -1, 1);
}

// The steepest bank when there is no obstacle to avoid.
static float gentle_bank(const Autopilot* a)
{
  const float max_bank = a->controller.config.max_bank;
  return obstacles_camera(&a->obstacles) ? fminf(CAMERA_BANK, max_bank) : max_bank;
}

// Takes the present bank and height as target. A glider that is nearly level becomes level.
static void take_control(Autopilot* a)
{
  const Estimator* e = &a->estimator;
  const ControlConfig* k = &a->controller.config;
  control_engage(&a->controller, e);
  a->target.bank = fabsf(e->roll) < 2 * LEVEL_WITHIN ? 0 : limit(e->roll, -k->max_bank, k->max_bank);
  a->target.height = limit(estimator_height(e), AUTOPILOT_MIN_HEIGHT, AUTOPILOT_MAX_HEIGHT);
  a->target.speed = k->cruise_speed;
  a->sticks_count = false;
  a->moved_ms = e->now_ms;
  a->task = TASK_HOLD;
  a->sticks_took_over = a->lost = false;
  a->detour.needed = a->blind = false;
  a->detour.bank = 0;
}

// The pilot may have trimmed the sticks, or still hold one while switching over. They count only
// after both have rested for a moment, and that position is their centre.
static bool sticks_rested(Autopilot* a)
{
  if (a->sticks_count)
    return true;
  for (int i = 0; i < 2; ++i)
  {
    const int moved = (int)a->pilot_raw[i] - (int)a->centre_raw[i];
    const int offset = (int)a->pilot_raw[i] - 992;
    const bool resting = moved > -20 && moved < 20 && offset > -STICK_REST && offset < STICK_REST;
    if (resting)
      continue;
    a->centre_raw[i] = a->pilot_raw[i];
    a->moved_ms = a->estimator.now_ms;
  }
  a->sticks_count = a->estimator.now_ms - a->moved_ms > STICK_REST_MS;
  return a->sticks_count;
}

static bool sticks_moved(Autopilot* a)
{
  return sticks_rested(a) && (stick(a, STICK_ROLL) != 0 || stick(a, STICK_PITCH) != 0);
}

// The sticks move the targets, and the glider keeps what it has when the pilot lets go.
static void follow_sticks(Autopilot* a)
{
  if (!sticks_rested(a))
    return;
  const ControlConfig* k = &a->controller.config;
  const float roll = stick(a, STICK_ROLL), forward = stick(a, STICK_PITCH);
  if (roll != 0)
  {
    a->target.bank = limit(a->target.bank + roll * BANK_PER_SECOND * STEP, -k->max_bank, k->max_bank);
  }
  else if (fabsf(a->target.bank) < LEVEL_WITHIN)
  {
    a->target.bank = 0;
  }
  const float height = a->target.height - forward * 2 * k->max_climb * STEP;
  a->target.height = limit(height, AUTOPILOT_MIN_HEIGHT, AUTOPILOT_MAX_HEIGHT);
}

static AutopilotStatus judge(Autopilot* a)
{
  const Estimator* e = &a->estimator;
  if (!e->aligned)
    return e->missing == SENSOR_COUNT ? AUTOPILOT_ALIGNING : AUTOPILOT_SENSOR_FAULT;
  if (!estimator_healthy(e))
    return AUTOPILOT_SENSOR_FAULT;
  const bool still = vec3f_norm(e->rates) < radians(3) && vec3f_norm(e->state.velocity) < 1;
  if (!still)
    a->still_ms = e->now_ms;
  if (e->now_ms - a->still_ms > LANDED_AFTER_MS)
    return AUTOPILOT_LANDED;
  // Once it flies, it may also glide down below the minimum.
  if (!a->flying && estimator_height(e) < AUTOPILOT_MIN_HEIGHT)
    return AUTOPILOT_TOO_LOW;
  return AUTOPILOT_READY;
}

// Channel 7: up flies the route, the middle holds bank and height, down flies home. A transmitter
// that does not use this channel sends the middle.
static AutopilotTask task_switch(const Autopilot* a)
{
  const uint16_t us = CrsfRawToUs(a->pilot_raw[TASK_SWITCH]);
  if (us > SWITCH_HIGH_US && a->mission.route_count > 0)
    return TASK_ROUTE;
  return us < SWITCH_LOW_US ? TASK_HOME : TASK_HOLD;
}

static bool knows_position(const Autopilot* a)
{
  return estimator_sensor_ok(&a->estimator, SENSOR_GNSS);
}

static float circle_bank(const Autopilot* a)
{
  return a->target.bank < 0 ? -CIRCLE_BANK : CIRCLE_BANK;
}

// The same, but remembers the path, so that it can be tried for obstacles.
static void fly_to(Autopilot* a, GroundPoint to)
{
  a->wanted.straight = true;
  a->wanted.course = guide_course(&a->estimator, to);
  a->target.bank = guide_to(&a->estimator, to, a->controller.config.roll_time);
}

static void start_leg(Autopilot* a, int point)
{
  a->next_point = point % a->mission.route_count;
  a->leg_start = guide_position(&a->estimator);
}

// Slowly, because a sudden step would stop the motor or run it at full power in a turn.
static void change_height(Autopilot* a, float height)
{
  const float step = 0.6f * a->controller.config.max_climb * STEP;
  a->target.height += limit(height - a->target.height, -step, step);
}

static void fly_route(Autopilot* a)
{
  const Mission* m = &a->mission;
  const Waypoint* to = &m->route[a->next_point];
  if (guide_leg_done(&a->estimator, a->leg_start, to->at))
  {
    // The next leg starts at the waypoint, so the track does not depend on the last turn.
    a->leg_start = to->at;
    a->next_point = (a->next_point + 1) % m->route_count;
    a->retried_point = -1;
    to = &m->route[a->next_point];
  }
  fly_to(a, guide_aim(&a->estimator, a->leg_start, to->at));
  change_height(a, to->height);
}

static bool near_home(const Autopilot* a)
{
  return guide_distance(guide_position(&a->estimator), a->mission.home.at) < 1.5f * HOME_RADIUS;
}

static void fly_home(Autopilot* a)
{
  const Waypoint* home = &a->mission.home;
  fly_to(a, home->at);
  a->wanted.straight = !near_home(a); // then along the circle
  a->target.bank = guide_circle(&a->estimator, home->at, HOME_RADIUS, a->controller.config.roll_time);
  // It does not come down on the way, because it does not know what stands there.
  change_height(a, near_home(a) ? home->height : fmaxf(a->target.height, home->height));
}

static void descend(Autopilot* a)
{
  // Around home if it got there, otherwise where it is.
  const bool home = a->at_home && knows_position(a);
  a->target.bank = home ? guide_circle(&a->estimator, a->mission.home.at, HOME_RADIUS, a->controller.config.roll_time) : circle_bank(a);
  // The motor is off, so this only makes it hurry down through rising air.
  a->target.height = 0;
  // Close to the ground it levels the wings, so that no wing tip touches first.
  if (estimator_height(&a->estimator) < LEVEL_BELOW)
    a->target.bank = limit(a->target.bank, -LEVEL_WITHIN, LEVEL_WITHIN);
}

// Decides what to do without a pilot. Once it descends it does not change its mind.
static AutopilotTask lost_task(Autopilot* a)
{
  const uint32_t now = a->estimator.now_ms;
  if (!a->lost)
  {
    a->lost = true;
    a->lost_ms = now;
    a->at_home = a->descending = false;
  }
  if (!a->has_mission || !knows_position(a))
    a->descending = true;
  if (!a->at_home && a->has_mission && near_home(a))
  {
    a->at_home = true;
    a->at_home_ms = now;
  }
  if (a->at_home && now - a->at_home_ms > WAIT_AT_HOME_MS)
    a->descending = true;
  if (now - a->lost_ms > MOTOR_WITHOUT_RADIO_MS)
    a->descending = true;
  return a->descending ? TASK_DESCEND : TASK_HOME;
}

static AutopilotTask pilot_task(Autopilot* a)
{
  const AutopilotTask chosen = task_switch(a);
  const bool switched = chosen != a->chosen;
  a->chosen = chosen;
  const bool moved = sticks_moved(a);
  if (a->lost)
  {
    // The radio is back. The motor does not start again, and the glider does not fly off
    // along its route, before the pilot shows to be there.
    if (!switched && !moved)
    {
      if (a->descending)
        return TASK_DESCEND;
      return knows_position(a) ? TASK_HOME : TASK_NO_POSITION;
    }
    a->lost = false;
  }
  if (switched)
    a->sticks_took_over = false;
  if (moved)
    a->sticks_took_over = true;
  if (chosen == TASK_HOLD || a->sticks_took_over || !a->has_mission)
    return TASK_HOLD;
  return knows_position(a) ? chosen : TASK_NO_POSITION;
}

// Notices in time that the glider would leave the area. Stays on until it flies towards home with
// room to spare.
static bool turning_back(Autopilot* a)
{
  if (!a->has_mission || !knows_position(a))
    return false;
  const Estimator* e = &a->estimator;
  const ControlConfig* k = &a->controller.config;
  const bool already = a->task == TASK_TURN_BACK;
  const WayOut way_out = guide_way_out(&a->mission, e, gentle_bank(a), k->roll_time);
  if (!already)
    a->turn_back_bank = way_out.bank;
  if (already && !guide_faces(e, a->mission.home.at, HOMEWARD))
    return true;
  // Gusts grow with the wind and push further than predicted.
  const float extra = MARGIN_PER_WIND * hypotf(e->state.wind_north, e->state.wind_east) + MARGIN_IN_HURRY * a->controller.hurry;
  return way_out.room < extra + (already ? TURNED_BACK_MARGIN : TURN_BACK_MARGIN);
}

static void turn_back(Autopilot* a)
{
  const GroundPoint home = a->mission.home.at;
  // The same way round until it faces home, or it could sway between two borders in a corner.
  if (guide_faces(&a->estimator, home, HOMEWARD))
    a->turn_back_bank = 0;
  fly_to(a, home);
  if (a->turn_back_bank != 0)
    a->target.bank = a->turn_back_bank;
}

// Without a picture it must not fly low. It climbs in a circle, because it knows that place best.
static void climb_blind(Autopilot* a, float height_before)
{
  if (a->target.height < AUTOPILOT_BLIND_HEIGHT)
  {
    a->target.height = height_before;
    change_height(a, AUTOPILOT_BLIND_HEIGHT);
  }
  const float enough = AUTOPILOT_BLIND_HEIGHT - (a->blind ? 2.0f : 5.0f);
  a->blind = estimator_height(&a->estimator) < enough;
  if (!a->blind)
    return;
  a->target.bank = circle_bank(a);
  a->wanted.straight = false;
}

static void avoid_obstacles(Autopilot* a)
{
  const Estimator* e = &a->estimator;
  const ControlConfig* k = &a->controller.config;
  a->target.bank = limit(a->target.bank, -gentle_bank(a), gentle_bank(a));
  if (!obstacles_camera(&a->obstacles) || !knows_position(a))
  {
    a->detour.needed = false;
    return;
  }
  if (e->now_ms - a->detour_ms >= DETOUR_PERIOD_MS)
  {
    a->detour_ms = e->now_ms;
    a->wanted.bank = a->target.bank;
    a->wanted.now = a->task == TASK_TURN_BACK;
    a->detour = obstacles_detour(&a->obstacles, a->has_mission ? &a->mission : NULL, e, k, &a->wanted, &a->detour);
  }
  a->target.bank = a->detour.bank;
  if (!a->detour.needed)
    return;
  // Once it turns to that side, the way back into the area also goes round there, or the two would
  // never agree.
  if (a->turn_back_bank * a->detour.bank < 0 && e->roll * a->detour.bank > 0 && fabsf(e->roll) > radians(10))
    a->turn_back_bank = -a->turn_back_bank;
}

static void set_target(Autopilot* a)
{
  AutopilotTask task;
  if (a->radio)
  {
    task = pilot_task(a);
  }
  else
  {
    task = lost_task(a);
    a->sticks_count = false; // after contact returns they must first rest again
    a->moved_ms = a->estimator.now_ms;
  }
  if (task != TASK_DESCEND && task != TASK_HOME && turning_back(a))
    task = TASK_TURN_BACK;

  const AutopilotTask before = a->task;
  a->task = task;
  if (before == TASK_DESCEND && task != TASK_DESCEND)
  {
    a->target.height = limit(estimator_height(&a->estimator), AUTOPILOT_MIN_HEIGHT, AUTOPILOT_MAX_HEIGHT);
  }
  const float height_before = a->target.height;
  a->wanted.straight = false;
  // In hold mode it flies straight on after a detour, as after the border.
  if (task == TASK_HOLD && a->detour.needed)
    a->target.bank = 0;
  switch (task)
  {
  case TASK_HOLD:
    if (before == TASK_TURN_BACK)
      a->target.bank = 0;
    follow_sticks(a);
    break;
  case TASK_ROUTE:
    // After turning back it tries this waypoint once more. Then it skips it, or it might turn
    // back forever.
    if (before != TASK_ROUTE)
    {
      const bool again = before == TASK_TURN_BACK && a->next_point == a->retried_point;
      a->retried_point = before == TASK_TURN_BACK ? a->next_point : -1;
      start_leg(a, a->next_point + (again ? 1 : 0));
    }
    fly_route(a);
    break;
  case TASK_HOME:
    fly_home(a);
    break;
  case TASK_TURN_BACK:
    turn_back(a);
    break;
  case TASK_NO_POSITION:
    a->target.bank = circle_bank(a);
    break;
  case TASK_DESCEND:
    descend(a);
    break;
  }
  const bool seeing = !obstacles_camera(&a->obstacles) || obstacles_can_see(&a->obstacles, a->estimator.now_ms);
  if (seeing || task == TASK_DESCEND)
    a->blind = false;
  else
    climb_blind(a, height_before);
  avoid_obstacles(a);
  const float max_bank = a->controller.config.max_bank;
  a->target.bank = limit(a->target.bank, -max_bank, max_bank);
}

void autopilot_imu(Autopilot* a, const ImuSample* sample, uint32_t now_ms)
{
  estimator_imu(&a->estimator, sample, now_ms);
  a->status = judge(a);
  if (a->flying)
  {
    set_target(a);
  }
  else
  {
    // Follow along, so that the first command fits the present flight.
    take_control(a);
    a->chosen = task_switch(a);
  }
  const bool motor = a->motor_available && !a->battery_empty && a->task != TASK_DESCEND;
  const float full = a->cell_voltage > 0 ? a->cell_voltage / CELL_FULL : 1;
  a->output = control_update(&a->controller, &a->estimator, &a->target, motor ? full : 0);
  if (!a->flying)
    return;
  if (control_checks_tube(&a->controller))
    estimator_check_tube(&a->estimator, a->controller.expected_speed);
  if (control_expects_speed(&a->controller) && control_surely_powered(&a->controller))
    estimator_expected_speed(&a->estimator, a->controller.expected_speed);
}

// The motor makes the voltage dip, and it rises again when the motor stops. So once it is empty, that
// stays so, or the motor would start again and again.
void autopilot_battery(Autopilot* a, float cell_voltage)
{
  if (cell_voltage < CELL_BROKEN)
    return; // no battery can feed this computer so badly, so the measurement fails
  const float share = a->cell_voltage > 0 ? CELL_SMOOTHING : 1;
  a->cell_voltage += share * (cell_voltage - a->cell_voltage);
  if (a->cell_voltage > CELL_EMPTY)
    a->cell_good_ms = a->estimator.now_ms;
  else if (a->estimator.now_ms - a->cell_good_ms > EMPTY_AFTER_MS)
    a->battery_empty = true;
}

void autopilot_obstacles(Autopilot* a, const ObstacleScan* scan)
{
  obstacles_scan(&a->obstacles, scan);
}

void autopilot_supervisor_byte(Autopilot* a, uint8_t byte)
{
  CrsfFrame frame;
  uint16_t raw[CrsfChannels];
  if (!CrsfParserFeed(&a->parser, byte, &frame) || !CrsfDecodeChannels(&frame, raw))
    return;
  memcpy(a->pilot_raw, raw, sizeof raw);
  const unsigned status = raw[AUTOPILOT_STATUS_CHANNEL];
  a->flying = (status & STATUS_MODE) == ModeAutopilot;
  a->motor_available = (status & STATUS_ARMED) != 0 && (status & STATUS_MOTOR_LOCKED) == 0;
  a->radio = (status & STATUS_RADIO) != 0;
}

static uint16_t surface_raw(float value)
{
  return CrsfUsToRaw((uint16_t)(1500.5f + 500 * value));
}

static ReportedTask reported_task(AutopilotTask task)
{
  switch (task)
  {
  case TASK_HOLD:
    return ReportedHold;
  case TASK_ROUTE:
    return ReportedRoute;
  case TASK_HOME:
    return ReportedHome;
  case TASK_TURN_BACK:
    return ReportedTurnBack;
  case TASK_NO_POSITION:
    return ReportedNoPosition;
  case TASK_DESCEND:
    return ReportedDescend;
  }
  return ReportedNothing;
}

// What the pilot sees on the transmitter. An estimate that is too poor to fly on is not shown.
static FlightReport report(const Autopilot* a)
{
  const Estimator* e = &a->estimator;
  FlightReport r = {.task = reported_task(a->task)};
  r.cellKnown = a->cell_voltage > 0;
  r.cellMv = (int32_t)(limit(a->cell_voltage, 0, 100) * 1000 + 0.5f);
  r.heightKnown = r.airspeedKnown = estimator_healthy(e);
  if (r.heightKnown)
  {
    r.heightDm = (int32_t)(limit(estimator_height(e), -1000, 1000) * 10);
    r.airspeedDms = (int32_t)(limit(estimator_airspeed_now(e), 0, 1000) * 10 + 0.5f);
  }
  return r;
}

void autopilot_frame(Autopilot* a, uint8_t out[CrsfChannelsFrame])
{
  uint16_t raw[CrsfChannels];
  for (int i = 0; i < CrsfChannels; ++i)
    raw[i] = 992;
  raw[0] = CrsfUsToRaw((uint16_t)(1000.5f + 1000 * a->output.throttle));
  raw[1] = surface_raw(a->output.aileron);
  raw[2] = surface_raw(-a->output.elevator); // longer pulses lower the nose
  raw[3] = surface_raw(a->output.rudder);
  const FlightReport for_pilot = report(a);
  TelemetryPackReport(&for_pilot, raw);
  raw[14] = CrsfUsToRaw(a->status == AUTOPILOT_READY ? 2000 : 1000);
  a->counter = (uint16_t)((a->counter + 1u) & CrsfRawMax);
  raw[15] = a->counter;
  CrsfEncodeChannels(raw, out);
}
