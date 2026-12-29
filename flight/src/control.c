#include "flight/control.h"

#include <string.h>

static const float STEP = EstimatorPeriodMs / 1000.0f;

static const float MAX_PITCH = 25 * FLIGHT_PI / 180;
static const float MAX_PITCH_TARGET_RATE = 40 * FLIGHT_PI / 180; // rad/s
static const float MAX_PITCH_RATE = 60 * FLIGHT_PI / 180;
static const float MAX_ROLL_RATE = 45 * FLIGHT_PI / 180;
static const float WITHOUT_TUBE = 0.15f; // extra speed, as a share of cruise speed
// Without the tube it can fly much faster than it thinks. It then lowers the nose until even full
// throttle no longer holds the height. But at full throttle both gliders climb with a level nose, far
// from the stall, so the nose need not be lower than that. With less throttle it may be.
static const float NOSE_PER_THROTTLE = 50 * FLIGHT_PI / 180; // rad below level, for each 1.0 of throttle less
static const float THROTTLE_SMOOTHING = 1.0f;                // s
// It can also fly slower than it thinks. Then the nose must not go too high for the present throttle.
static const float LEVEL_THROTTLE = 0.65f; // up to here the nose stays below level
// Without power a level nose would lead to a stall. The battery voltage does not show a broken propeller,
// but a glider that keeps sinking at full throttle has no power. It may then lower the nose far enough to
// glide. It believes that at once and forgets it slowly, because a gust can hide the sinking.
static const float STEEP_GLIDE = 10 * FLIGHT_PI / 180; // rad below level
static const float POWERED_SINK = 0.45f;               // m/s, less means that the motor pulls
static const float UNPOWERED_SINK = 1.1f;              // m/s, more means that it does not
static const float FULL_THROTTLE = 0.9f;
static const float SINK_SMOOTHING = 2.0f;                        // s
static const float UNPOWERED_RISE = 0.5f, UNPOWERED_FALL = 8.0f; // s
// In air that rises too fast for an idle motor it flies up to this much faster. That more than
// doubles the sink. Circling steeply adds only a tenth of that, and stays in the rising air.
static const float NO_THRUST = 0.65f;     // of cruise throttle: the propeller then no longer pulls
static const float HURRY_SPEED = 0.6f;    // as a share of cruise speed
static const float HURRY_HEIGHT = 5.0f;   // m above the target
static const float HURRY_FULLY = 10.0f;   // m higher still
static const float HURRY_SINK = 0.5f;     // m/s that it wants to come down at least
static const float HURRY_CHANGE = 0.1f;   // per second at most
static const float ROLL_SUM_LIMIT = 0.3f; // rad/s
// More would stall the wing tip whose aileron goes down, and that wing then drops.
static const float MAX_AILERON = 0.4f;

ControlConfig Control50cmConfig(void)
{
  const ControlConfig config = {
    .cruiseSpeed = 6.4f,
    .maxBank = Radians(30),
    .maxClimb = 1.2f,
    .rollTime = 1.5f,
    .glideNose = Radians(8),
    .fullSpeed = 9.4f,
    .speedPerThrottle = 8.9f,
    .speedPerNose = 9.6f,
    .cruiseThrottle = 0.74f,
    .throttlePerClimb = 0.13f,
    .elevatorPerRate = 0.06f,
    .rudderPerRoll = 0.25f,
  };
  return config;
}

ControlConfig ControlEasystarConfig(void)
{
  const ControlConfig config = {
    .cruiseSpeed = 8.4f,
    .maxBank = Radians(30),
    .maxClimb = 2.0f,
    .rollTime = 0.8f,
    .glideNose = Radians(6),
    .fullSpeed = 15.8f,
    .speedPerThrottle = 15.9f,
    .speedPerNose = 15.4f,
    .cruiseThrottle = 0.58f,
    .throttlePerClimb = 0.11f,
    .elevatorPerRate = 0.25f,
    .aileronPerRate = 0.30f,
    .rudderPerRoll = 0.15f,
    .rudderPerYaw = 0.15f,
  };
  return config;
}

void ControlInit(Controller* _c, const ControlConfig* _config)
{
  memset(_c, 0, sizeof *_c);
  _c->config = *_config;
}

// In steady flight the nose and the motor decide the airspeed. That fits both flight models to within
// 0.4 m/s while the motor pulls.
static const float EXPECTS_FROM = 0.5f;   // of the propeller's speed with a full battery
static const float EXPECTS_AFTER = 5.0f;  // s
static const float SPEED_FOLLOWS = 3.0f;  // s, how fast a glider reaches a new speed
static const float SURELY_POWERED = 0.3f; // less than this of unpowered

static void ExpectSpeed(Controller* _c, const Estimator* _e, float _propeller)
{
  const ControlConfig* k = &_c->config;
  const float steady = k->fullSpeed - k->speedPerThrottle * (1 - _propeller) - k->speedPerNose * _e->pitch;
  _c->noseFiltered += (_e->pitch - _c->noseFiltered) * STEP / SPEED_FOLLOWS;
  _c->expectedSpeed += (steady - _c->expectedSpeed) * STEP / SPEED_FOLLOWS;
  const bool known = _propeller > EXPECTS_FROM && fabsf(_e->pitch) < MAX_PITCH;
  _c->expectedS = known ? fminf(_c->expectedS + STEP, EXPECTS_AFTER) : 0;
}

bool ControlExpectsSpeed(const Controller* _c)
{
  return _c->expectedS >= EXPECTS_AFTER;
}

bool ControlSurelyPowered(const Controller* _c)
{
  return _c->unpowered < SURELY_POWERED;
}

// Without power it glides at its normal speed with the nose less than STEEP_GLIDE down. If it needs more, the
// tube reads too low.
bool ControlChecksTube(const Controller* _c)
{
  return ControlExpectsSpeed(_c) && (ControlSurelyPowered(_c) || _c->noseFiltered < -STEEP_GLIDE);
}

// The lowest nose that is allowed, in rad.
static float LowestNose(const Controller* _c, const Estimator* _e)
{
  if (EstimatorSensorOk(_e, SensorAirspeed))
    return -MAX_PITCH;
  // Coming down through rising air needs a steeper nose than a glide.
  const float steepest = STEEP_GLIDE + (MAX_PITCH - STEEP_GLIDE) * _c->hurry;
  return fmaxf(fminf(NOSE_PER_THROTTLE * (_c->throttleFiltered - 1), -STEEP_GLIDE * _c->unpowered), -steepest);
}

static float HighestNose(const Controller* _c, const Estimator* _e)
{
  if (EstimatorSensorOk(_e, SensorAirspeed))
    return MAX_PITCH;
  const ControlConfig* k = &_c->config;
  const float powered = Limit(NOSE_PER_THROTTLE * (_c->throttleFiltered - LEVEL_THROTTLE), -k->glideNose, MAX_PITCH);
  return fmaxf(powered + (-k->glideNose - powered) * _c->unpowered, LowestNose(_c, _e));
}

// Learns from this step for the limits above.
static void WatchPower(Controller* _c, float _climb, float _throttle)
{
  _c->throttleFiltered += (_throttle - _c->throttleFiltered) * STEP / THROTTLE_SMOOTHING;
  _c->sinkFiltered += (-_climb - _c->sinkFiltered) * STEP / SINK_SMOOTHING;
  const float sinking = Limit((_c->sinkFiltered - POWERED_SINK) / (UNPOWERED_SINK - POWERED_SINK), 0, 1);
  const float unpowered = _c->throttleFiltered > FULL_THROTTLE ? sinking : 0;
  _c->unpowered += (unpowered - _c->unpowered) * STEP / (unpowered > _c->unpowered ? UNPOWERED_RISE : UNPOWERED_FALL);
}

void ControlEngage(Controller* _c, const Estimator* _e)
{
  _c->elevatorSum = _c->rollSum = _c->throttleSum = 0;
  // Not the present pitch: after a steep climb that would hold the nose up until it stalls.
  _c->pitchSum = 0;
  _c->pitchTarget = _e->pitch;
  _c->speedFiltered = EstimatorAirspeedNow(_e);
  _c->speedRate = 0;
  _c->hurry = 0;
  _c->throttleFiltered = _c->sinkFiltered = _c->unpowered = 0;
  _c->expectedSpeed = _c->speedFiltered;
  _c->expectedS = 0;
  _c->noseFiltered = 0;
}

static float Toward(float _value, float _goal, float _step)
{
  return _value + Limit(_goal - _value, -_step, _step);
}

ControlOutput ControlUpdate(Controller* _c, const Estimator* _e, const ControlTarget* _target, float _power)
{
  const ControlConfig* k = &_c->config;
  const float speed = EstimatorAirspeedNow(_e);
  const float safeSpeed = fmaxf(speed, 0.6f * k->cruiseSpeed);
  const float bank = Limit(_target->bank, -k->maxBank, k->maxBank);
  // In a turn the wing carries more, so the glider must fly faster to stay clear of the stall.
  // Gusts grow with the wind, so wind asks for extra speed too.
  const float wind = sqrtf(_e->state.windNorth * _e->state.windNorth + _e->state.windEast * _e->state.windEast);
  // Without the airspeed tube the speed is only known as well as the wind is.
  const float unsure = EstimatorSensorOk(_e, SensorAirspeed) ? 0 : WITHOUT_TUBE * k->cruiseSpeed;
  const float speedTarget = _target->speed / sqrtf(cosf(Limit(_e->roll, -1.0f, 1.0f))) + 0.15f * Limit(wind, 0, 8) + unsure +
                            HURRY_SPEED * k->cruiseSpeed * _c->hurry;

  // Smooths gusts out of the speed.
  _c->speedRate = (speed - _c->speedFiltered) / 0.4f;
  _c->speedFiltered += _c->speedRate * STEP;

  // Speed with the nose: too fast raises it, too slow lowers it.
  const float tooFast = _c->speedFiltered - speedTarget;
  const float lowest = LowestNose(_c, _e), highest = HighestNose(_c, _e);
  _c->pitchSum = Limit(_c->pitchSum + 0.03f * tooFast * STEP, lowest, highest);
  const float pitchGoal = Limit(_c->pitchSum + 0.07f * tooFast + 0.03f * _c->speedRate, lowest, highest);
  _c->pitchTarget = Toward(_c->pitchTarget, pitchGoal, MAX_PITCH_TARGET_RATE * STEP);

  // Height with the motor. Speed counts too: a glider that is too fast can climb by itself.
  const float energyError = _target->height - EstimatorHeight(_e) - speedTarget * tooFast / FLIGHT_GRAVITY;
  const float climbGoal = Limit(0.35f * energyError, -k->maxClimb, k->maxClimb);
  const float climb = -_e->state.velocity.z + _c->speedFiltered * _c->speedRate / FLIGHT_GRAVITY;
  const float missingClimb = climbGoal - climb;
  float throttle = k->cruiseThrottle + _c->throttleSum + k->throttlePerClimb * (climbGoal + 0.5f * missingClimb);
  if (_power <= 0)
  {
    throttle = 0;
    _c->throttleSum = 0;
  }
  else if ((throttle < 1 || missingClimb < 0) && (throttle > 0 || missingClimb > 0))
  {
    _c->throttleSum = Limit(_c->throttleSum + 0.3f * k->throttlePerClimb * missingClimb * STEP, -0.5f, 0.5f);
  }

  const float hurryChange = throttle < NO_THRUST * k->cruiseThrottle ? 0.2f * (HURRY_SINK - _e->state.velocity.z) : -HURRY_CHANGE;
  // Close to the target, or to the ground, it is back at its normal speed.
  const float most = Limit((EstimatorHeight(_e) - _target->height - HURRY_HEIGHT) / HURRY_FULLY, 0, 1);
  _c->hurry = Limit(_c->hurry + Limit(hurryChange, -HURRY_CHANGE, HURRY_CHANGE) * STEP, 0, most);

  // The surfaces work better at speed, so they then move less.
  const float ratio = k->cruiseSpeed / safeSpeed;
  const float strength = Limit(ratio * ratio, 0.4f, 2.5f);
  const float turnRate = FLIGHT_GRAVITY * tanf(Limit(_e->roll, -1.0f, 1.0f)) / safeSpeed;

  const float pitchRate = Limit(4 * (_c->pitchTarget - _e->pitch), -MAX_PITCH_RATE, MAX_PITCH_RATE) + turnRate * sinf(_e->roll);
  const float missingPitch = pitchRate - _e->rates.y;
  _c->elevatorSum = Limit(_c->elevatorSum + 2 * k->elevatorPerRate * missingPitch * STEP, -0.4f, 0.4f);

  const float missingRoll = Limit(2 * (bank - _e->roll), -MAX_ROLL_RATE, MAX_ROLL_RATE) - _e->rates.x;
  _c->rollSum = Limit(_c->rollSum + missingRoll * STEP, -ROLL_SUM_LIMIT, ROLL_SUM_LIMIT);
  const float roll = strength * (missingRoll + _c->rollSum);
  const float missingYaw = turnRate * cosf(_e->roll) - _e->rates.z;

  ControlOutput out;
  out.elevator = Limit(strength * (k->elevatorPerRate * missingPitch + _c->elevatorSum), -1, 1);
  out.aileron = Limit(k->aileronPerRate * roll, -MAX_AILERON, MAX_AILERON);
  out.rudder = Limit(k->rudderPerRoll * roll + strength * k->rudderPerYaw * missingYaw, -1, 1);
  out.throttle = Limit(throttle, 0, 1);
  WatchPower(_c, climb, out.throttle);
  ExpectSpeed(_c, _e, out.throttle * _power);
  return out;
}
