#include "supervisor/supervisor.h"

#include <string.h>

// Radio channels, counted from 0. ExpressLRS expects the arm switch on channel 5.
enum
{
  Roll = 0,
  Pitch = 1,
  Throttle = 2,
  Yaw = 3,
  Arm = 4,
  Mode = 5
};

// Channels in the frames from the flight computer: motor, five servos, then these.
enum
{
  AutopilotMotor = 0,
  AutopilotServo = 1,
  AutopilotReady = 14,
  AutopilotCounter = 15
};

enum
{
  SwitchOnUs = 1700,
  SwitchOffUs = 1300,
  ThrottleLowUs = 1050,
  StickMovedRaw = 240, // 150 microseconds of stick movement
  LinkGapMs = 100,     // a longer gap restarts link confirmation
  SupplyFilterMs = 100,
  SupplyBrokenMv = 2000, // the processor could hardly run on this, so the measurement fails
  CriticalSpeedUp = 6
};

static const uint8_t STICKS[4] = {Roll, Pitch, Throttle, Yaw};

static bool LinkAlive(const LinkMonitor* _link, uint32_t _now, uint32_t _timeout)
{
  return _link->seen && _now - _link->lastMs <= _timeout;
}

static void LinkReceived(LinkMonitor* _link, uint32_t _now, uint32_t _confirmMs)
{
  if (!_link->seen || _now - _link->lastMs > LinkGapMs)
    _link->sinceMs = _now;
  _link->seen = true;
  _link->lastMs = _now;
  if (_now - _link->sinceMs >= _confirmMs)
    _link->up = true;
}

static void LinkExpire(LinkMonitor* _link, uint32_t _now, uint32_t _timeout)
{
  if (!LinkAlive(_link, _now, _timeout))
  {
    _link->up = false;
    _link->seen = false;
  }
}

// Switches have a dead band, so a value in between keeps the old position.
static bool SwitchPosition(uint16_t _raw, bool _previous)
{
  const uint16_t us = CrsfRawToUs(_raw);
  return us >= SwitchOnUs || (_previous && us > SwitchOffUs);
}

SupervisorConfig SupervisorDefaultConfig(void)
{
  const SupervisorConfig config = {
    .autopilotAllowed = false,
    .radioTimeoutMs = 500,
    .autopilotTimeoutMs = 100,
    .confirmMs = 200,
    .lowSupplyMv = 4500,
    // Outputs S1 to S5: roll, pitch, yaw, then two free channels.
    .servoChannel = {Roll, Pitch, Yaw, 6, 7},
    // About 1 degree of rudder on S3. Set this per aircraft on the bench.
    .fallbackUs = {1500, 1500, 1511, 1500, 1500},
  };
  return config;
}

// The limits are guesses until board 2 has measured how far the motor pulls the cell down.
SupervisorConfig SupervisorOneCellConfig(void)
{
  SupervisorConfig config = SupervisorDefaultConfig();
  config.lowSupplyMv = 3500;
  // The autopilot stops the motor after 2 seconds below the same voltage, so on auto it comes first.
  config.motorLowMv = 3300;
  config.motorCriticalMv = 3000;
  config.motorLowMs = 3000;
  return config;
}

void SupervisorInit(Supervisor* _s, const SupervisorConfig* _config, uint32_t _nowMs)
{
  memset(_s, 0, sizeof *_s);
  _s->config = *_config;
  _s->mode = ModeWaiting;
  _s->supplyGoodMs = _s->batteryMs = _nowMs;
  for (int i = 0; i < CrsfChannels; ++i)
    _s->pilotRaw[i] = 992;
  _s->pilotRaw[Throttle] = 172;
}

void SupervisorRadioFrame(Supervisor* _s, const CrsfFrame* _frame, uint32_t _nowMs)
{
  uint8_t quality;
  if (CrsfDecodeLinkQuality(_frame, &quality))
  {
    _s->qualityZero = quality == 0;
    return;
  }
  uint16_t raw[CrsfChannels];
  if (!CrsfDecodeChannels(_frame, raw))
    return;
  // Some receivers keep repeating the last channels after the radio link is gone.
  // Only a report of a working link ends this, not the absence of reports.
  if (_s->qualityZero)
    return;
  memcpy(_s->pilotRaw, raw, sizeof raw);
  LinkReceived(&_s->radio, _nowMs, _s->config.confirmMs);
}

void SupervisorAutopilotFrame(Supervisor* _s, const CrsfFrame* _frame, uint32_t _nowMs)
{
  uint16_t raw[CrsfChannels];
  if (!CrsfDecodeChannels(_frame, raw))
    return;
  // A crashed flight computer can keep sending its last frame. Only a changing
  // counter proves that its control loop still runs.
  const bool running = raw[AutopilotCounter] != _s->autopilotRaw[AutopilotCounter];
  const bool ready = CrsfRawToUs(raw[AutopilotReady]) >= SwitchOnUs;
  if (!ready)
    _s->autopilot.up = _s->autopilot.seen = false; // its own report counts at once
  if (!running || !ready)
  {
    _s->autopilotRaw[AutopilotCounter] = raw[AutopilotCounter];
    return;
  }
  memcpy(_s->autopilotRaw, raw, sizeof raw);
  LinkReceived(&_s->autopilot, _nowMs, _s->config.confirmMs);
}

static bool StickMoved(Supervisor* _s)
{
  if (!_s->fallbackStickValid)
  {
    for (int i = 0; i < 4; ++i)
      _s->fallbackStickRaw[i] = _s->pilotRaw[STICKS[i]];
    _s->fallbackStickValid = true;
    return false;
  }
  for (int i = 0; i < 4; ++i)
  {
    const int moved = (int)_s->pilotRaw[STICKS[i]] - (int)_s->fallbackStickRaw[i];
    if (moved > StickMovedRaw || moved < -StickMovedRaw)
      return true;
  }
  return false;
}

static void UpdateArming(Supervisor* _s)
{
  // Without radio contact the last decision stands; the mode decides about the motor.
  if (!_s->radio.up)
    return;
  _s->armSwitch = SwitchPosition(_s->pilotRaw[Arm], _s->armSwitch);
  if (!_s->armSwitch)
  {
    _s->armed = false;
    _s->armPrimed = true;
    return;
  }
  if (_s->armed || !_s->armPrimed)
    return;
  // Arming hands the motor to the pilot's throttle, never to an autopilot that already flies.
  if (_s->mode == ModeAutopilot)
    return;
  // Switching on with the throttle up does not arm; switch off and on again.
  _s->armed = CrsfRawToUs(_s->pilotRaw[Throttle]) <= ThrottleLowUs;
  _s->armPrimed = false;
}

// After a fallback the motor stays off until the pilot lowers the throttle. Steering returns at
// once, but a returning radio never restarts the propeller by itself. The same holds when the
// autopilot flew without a radio: by then the glider may lie on the ground.
static void UpdateMotorLock(Supervisor* _s)
{
  const bool lowered = _s->radio.up && CrsfRawToUs(_s->pilotRaw[Throttle]) <= ThrottleLowUs;
  if (_s->mode == ModeFallback)
  {
    _s->motorLocked = true;
  }
  else if (lowered)
  {
    _s->motorLocked = _s->flownWithoutPilot = false;
  }
  else if (_s->mode == ModeAutopilot && !_s->radio.up)
  {
    _s->flownWithoutPilot = true;
  }
  else if (_s->mode == ModePilot && _s->flownWithoutPilot)
  {
    _s->motorLocked = true;
    _s->flownWithoutPilot = false;
  }
}

// A dip while the motor pulls hard is normal, and losing the motor in a climb is a danger of its own. So
// it takes time, and only running the motor on enough voltage takes time off again: the voltage that
// returns when the motor stops says little.
static void UpdateBattery(Supervisor* _s, uint16_t _supplyMv, uint32_t _now)
{
  const SupervisorConfig* k = &_s->config;
  const uint32_t elapsed = _now - _s->batteryMs;
  _s->batteryMs = _now;
  if (k->motorLowMv == 0 || _supplyMv < SupplyBrokenMv)
    return;
  const bool low = _supplyMv < k->motorLowMv;
  if (low)
    _s->batteryLowMs += _supplyMv < k->motorCriticalMv ? CriticalSpeedUp * elapsed : elapsed;
  else if (_s->motorRuns)
    _s->batteryLowMs -= elapsed < _s->batteryLowMs ? elapsed : _s->batteryLowMs;
  if (_s->batteryLowMs >= k->motorLowMs)
  {
    _s->batteryEmpty = true;
    _s->batteryLowMs = k->motorLowMs;
  }
  // The pilot may try again, for a cold cell or a last bit of power before landing. Not while the
  // autopilot flies: the throttle stick can then lie low all the time.
  const bool lowered = _s->mode == ModePilot && CrsfRawToUs(_s->pilotRaw[Throttle]) <= ThrottleLowUs;
  if (_s->batteryEmpty && lowered && !low)
  {
    _s->batteryEmpty = false;
    _s->batteryLowMs = 0;
  }
}

static SupervisorMode NextMode(Supervisor* _s)
{
  const bool pilot = _s->radio.up;
  const bool autopilot = _s->config.autopilotAllowed && _s->autopilot.up;

  bool switchedOn = false;
  if (pilot)
  {
    const bool before = _s->modeSwitch;
    _s->modeSwitch = SwitchPosition(_s->pilotRaw[Mode], before);
    switchedOn = _s->modeSwitch && !before;
  }

  switch (_s->mode)
  {
  case ModeWaiting:
    // Ignores a mode switch that is already on at power-up.
    return pilot ? ModePilot : ModeWaiting;
  case ModePilot:
    if (!pilot)
      return autopilot ? ModeAutopilot : ModeFallback;
    return switchedOn && autopilot ? ModeAutopilot : ModePilot;
  case ModeAutopilot:
    if (pilot && !_s->modeSwitch)
      return ModePilot;
    return autopilot ? ModeAutopilot : ModeFallback;
  case ModeFallback:
    // The autopilot does not get control back by itself: it may have restarted in flight.
    if (!pilot)
    {
      _s->fallbackStickValid = false;
      return ModeFallback;
    }
    if (!_s->config.autopilotAllowed || !_s->modeSwitch || StickMoved(_s))
      return ModePilot;
    return ModeFallback;
  }
  return ModeFallback;
}

static uint16_t MotorLimit(uint16_t _us)
{
  return _us < SupervisorMotorOffUs ? SupervisorMotorOffUs : _us > SupervisorMotorFullUs ? SupervisorMotorFullUs : _us;
}

SupervisorOutput SupervisorUpdate(Supervisor* _s, uint16_t _supplyMv, uint32_t _nowMs)
{
  LinkExpire(&_s->radio, _nowMs, _s->config.radioTimeoutMs);
  LinkExpire(&_s->autopilot, _nowMs, _s->config.autopilotTimeoutMs);
  UpdateArming(_s);

  const SupervisorMode mode = NextMode(_s);
  if (mode == ModeFallback && _s->mode != ModeFallback)
    _s->fallbackStickValid = false;
  _s->mode = mode;
  UpdateMotorLock(_s);
  UpdateBattery(_s, _supplyMv, _nowMs);
  const bool motorAllowed = _s->armed && !_s->motorLocked && !_s->batteryEmpty;

  if (_supplyMv >= _s->config.lowSupplyMv)
    _s->supplyGoodMs = _nowMs;
  _s->lowSupply = _nowMs - _s->supplyGoodMs > SupplyFilterMs;

  SupervisorOutput out = {.motorUs = SupervisorMotorOffUs};
  for (int i = 0; i < SupervisorServos; ++i)
    out.servoUs[i] = _s->config.fallbackUs[i];
  if (mode == ModePilot)
  {
    for (int i = 0; i < SupervisorServos; ++i)
    {
      out.servoUs[i] = CrsfRawToUs(_s->pilotRaw[_s->config.servoChannel[i]]);
    }
    if (motorAllowed)
      out.motorUs = MotorLimit(CrsfRawToUs(_s->pilotRaw[Throttle]));
  }
  else if (mode == ModeAutopilot)
  {
    for (int i = 0; i < SupervisorServos; ++i)
    {
      out.servoUs[i] = CrsfRawToUs(_s->autopilotRaw[AutopilotServo + i]);
    }
    if (motorAllowed)
      out.motorUs = MotorLimit(CrsfRawToUs(_s->autopilotRaw[AutopilotMotor]));
  }

  _s->motorRuns = out.motorUs > ThrottleLowUs;

  out.lightOk = _nowMs / 500 % 2 == 0;
  out.lightPilot = mode == ModePilot;
  // Steady: fallback. Slow blink: waiting for the radio. Fast blink: the supply is low.
  out.lightError = mode == ModeFallback  ? true
                   : _s->lowSupply       ? _nowMs / 100 % 2 == 0
                   : mode == ModeWaiting ? _nowMs / 500 % 2 == 0
                                         : false;
  return out;
}

void SupervisorStatusFrame(Supervisor* _s, uint8_t _out[CrsfChannelsFrame])
{
  uint16_t raw[CrsfChannels];
  memcpy(raw, _s->pilotRaw, sizeof raw);
  raw[14] = (uint16_t)((unsigned)_s->mode | (_s->armed ? 4u : 0u) | (_s->radio.up ? 8u : 0u) | (_s->lowSupply ? 16u : 0u) |
                       (_s->motorLocked || _s->batteryEmpty ? 32u : 0u));
  _s->statusCounter = (uint16_t)((_s->statusCounter + 1u) & CrsfRawMax);
  raw[15] = _s->statusCounter;
  CrsfEncodeChannels(raw, _out);
}

const char* SupervisorModeName(SupervisorMode _mode)
{
  switch (_mode)
  {
  case ModeWaiting:
    return "waiting";
  case ModePilot:
    return "pilot";
  case ModeAutopilot:
    return "autopilot";
  case ModeFallback:
    return "fallback";
  }
  return "unknown";
}
