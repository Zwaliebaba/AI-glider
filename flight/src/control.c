#include "flight/control.h"

#include <string.h>

static const float STEP = ESTIMATOR_PERIOD_MS / 1000.0f;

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

ControlConfig control_50cm_config(void)
{
  const ControlConfig config = {
    .cruise_speed = 6.4f,
    .max_bank = radians(30),
    .max_climb = 1.2f,
    .roll_time = 1.5f,
    .glide_nose = radians(8),
    .full_speed = 9.4f,
    .speed_per_throttle = 8.9f,
    .speed_per_nose = 9.6f,
    .cruise_throttle = 0.74f,
    .throttle_per_climb = 0.13f,
    .elevator_per_rate = 0.06f,
    .rudder_per_roll = 0.25f,
  };
  return config;
}

ControlConfig control_easystar_config(void)
{
  const ControlConfig config = {
    .cruise_speed = 8.4f,
    .max_bank = radians(30),
    .max_climb = 2.0f,
    .roll_time = 0.8f,
    .glide_nose = radians(6),
    .full_speed = 15.8f,
    .speed_per_throttle = 15.9f,
    .speed_per_nose = 15.4f,
    .cruise_throttle = 0.58f,
    .throttle_per_climb = 0.11f,
    .elevator_per_rate = 0.25f,
    .aileron_per_rate = 0.30f,
    .rudder_per_roll = 0.15f,
    .rudder_per_yaw = 0.15f,
  };
  return config;
}

void control_init(Controller* c, const ControlConfig* config)
{
  memset(c, 0, sizeof *c);
  c->config = *config;
}

// In steady flight the nose and the motor decide the airspeed. That fits both flight models to within
// 0.4 m/s while the motor pulls.
static const float EXPECTS_FROM = 0.5f;   // of the propeller's speed with a full battery
static const float EXPECTS_AFTER = 5.0f;  // s
static const float SPEED_FOLLOWS = 3.0f;  // s, how fast a glider reaches a new speed
static const float SURELY_POWERED = 0.3f; // less than this of unpowered

static void expect_speed(Controller* c, const Estimator* e, float propeller)
{
  const ControlConfig* k = &c->config;
  const float steady = k->full_speed - k->speed_per_throttle * (1 - propeller) - k->speed_per_nose * e->pitch;
  c->nose_filtered += (e->pitch - c->nose_filtered) * STEP / SPEED_FOLLOWS;
  c->expected_speed += (steady - c->expected_speed) * STEP / SPEED_FOLLOWS;
  const bool known = propeller > EXPECTS_FROM && fabsf(e->pitch) < MAX_PITCH;
  c->expected_s = known ? fminf(c->expected_s + STEP, EXPECTS_AFTER) : 0;
}

bool control_expects_speed(const Controller* c)
{
  return c->expected_s >= EXPECTS_AFTER;
}

bool control_surely_powered(const Controller* c)
{
  return c->unpowered < SURELY_POWERED;
}

// Without power it glides at its normal speed with the nose less than STEEP_GLIDE down. If it needs more, the
// tube reads too low.
bool control_checks_tube(const Controller* c)
{
  return control_expects_speed(c) && (control_surely_powered(c) || c->nose_filtered < -STEEP_GLIDE);
}

// The lowest nose that is allowed, in rad.
static float lowest_nose(const Controller* c, const Estimator* e)
{
  if (estimator_sensor_ok(e, SENSOR_AIRSPEED))
    return -MAX_PITCH;
  // Coming down through rising air needs a steeper nose than a glide.
  const float steepest = STEEP_GLIDE + (MAX_PITCH - STEEP_GLIDE) * c->hurry;
  return fmaxf(fminf(NOSE_PER_THROTTLE * (c->throttle_filtered - 1), -STEEP_GLIDE * c->unpowered), -steepest);
}

static float highest_nose(const Controller* c, const Estimator* e)
{
  if (estimator_sensor_ok(e, SENSOR_AIRSPEED))
    return MAX_PITCH;
  const ControlConfig* k = &c->config;
  const float powered = limit(NOSE_PER_THROTTLE * (c->throttle_filtered - LEVEL_THROTTLE), -k->glide_nose, MAX_PITCH);
  return fmaxf(powered + (-k->glide_nose - powered) * c->unpowered, lowest_nose(c, e));
}

// Learns from this step for the limits above.
static void watch_power(Controller* c, float climb, float throttle)
{
  c->throttle_filtered += (throttle - c->throttle_filtered) * STEP / THROTTLE_SMOOTHING;
  c->sink_filtered += (-climb - c->sink_filtered) * STEP / SINK_SMOOTHING;
  const float sinking = limit((c->sink_filtered - POWERED_SINK) / (UNPOWERED_SINK - POWERED_SINK), 0, 1);
  const float unpowered = c->throttle_filtered > FULL_THROTTLE ? sinking : 0;
  c->unpowered += (unpowered - c->unpowered) * STEP / (unpowered > c->unpowered ? UNPOWERED_RISE : UNPOWERED_FALL);
}

void control_engage(Controller* c, const Estimator* e)
{
  c->elevator_sum = c->roll_sum = c->throttle_sum = 0;
  // Not the present pitch: after a steep climb that would hold the nose up until it stalls.
  c->pitch_sum = 0;
  c->pitch_target = e->pitch;
  c->speed_filtered = estimator_airspeed_now(e);
  c->speed_rate = 0;
  c->hurry = 0;
  c->throttle_filtered = c->sink_filtered = c->unpowered = 0;
  c->expected_speed = c->speed_filtered;
  c->expected_s = 0;
  c->nose_filtered = 0;
}

static float toward(float value, float goal, float step)
{
  return value + limit(goal - value, -step, step);
}

ControlOutput control_update(Controller* c, const Estimator* e, const ControlTarget* target, float power)
{
  const ControlConfig* k = &c->config;
  const float speed = estimator_airspeed_now(e);
  const float safe_speed = fmaxf(speed, 0.6f * k->cruise_speed);
  const float bank = limit(target->bank, -k->max_bank, k->max_bank);
  // In a turn the wing carries more, so the glider must fly faster to stay clear of the stall.
  // Gusts grow with the wind, so wind asks for extra speed too.
  const float wind = sqrtf(e->state.wind_north * e->state.wind_north + e->state.wind_east * e->state.wind_east);
  // Without the airspeed tube the speed is only known as well as the wind is.
  const float unsure = estimator_sensor_ok(e, SENSOR_AIRSPEED) ? 0 : WITHOUT_TUBE * k->cruise_speed;
  const float speed_target = target->speed / sqrtf(cosf(limit(e->roll, -1.0f, 1.0f))) + 0.15f * limit(wind, 0, 8) + unsure +
                             HURRY_SPEED * k->cruise_speed * c->hurry;

  // Smooths gusts out of the speed.
  c->speed_rate = (speed - c->speed_filtered) / 0.4f;
  c->speed_filtered += c->speed_rate * STEP;

  // Speed with the nose: too fast raises it, too slow lowers it.
  const float too_fast = c->speed_filtered - speed_target;
  const float lowest = lowest_nose(c, e), highest = highest_nose(c, e);
  c->pitch_sum = limit(c->pitch_sum + 0.03f * too_fast * STEP, lowest, highest);
  const float pitch_goal = limit(c->pitch_sum + 0.07f * too_fast + 0.03f * c->speed_rate, lowest, highest);
  c->pitch_target = toward(c->pitch_target, pitch_goal, MAX_PITCH_TARGET_RATE * STEP);

  // Height with the motor. Speed counts too: a glider that is too fast can climb by itself.
  const float energy_error = target->height - estimator_height(e) - speed_target * too_fast / FLIGHT_GRAVITY;
  const float climb_goal = limit(0.35f * energy_error, -k->max_climb, k->max_climb);
  const float climb = -e->state.velocity.z + c->speed_filtered * c->speed_rate / FLIGHT_GRAVITY;
  const float missing_climb = climb_goal - climb;
  float throttle = k->cruise_throttle + c->throttle_sum + k->throttle_per_climb * (climb_goal + 0.5f * missing_climb);
  if (power <= 0)
  {
    throttle = 0;
    c->throttle_sum = 0;
  }
  else if ((throttle < 1 || missing_climb < 0) && (throttle > 0 || missing_climb > 0))
  {
    c->throttle_sum = limit(c->throttle_sum + 0.3f * k->throttle_per_climb * missing_climb * STEP, -0.5f, 0.5f);
  }

  const float hurry_change = throttle < NO_THRUST * k->cruise_throttle ? 0.2f * (HURRY_SINK - e->state.velocity.z) : -HURRY_CHANGE;
  // Close to the target, or to the ground, it is back at its normal speed.
  const float most = limit((estimator_height(e) - target->height - HURRY_HEIGHT) / HURRY_FULLY, 0, 1);
  c->hurry = limit(c->hurry + limit(hurry_change, -HURRY_CHANGE, HURRY_CHANGE) * STEP, 0, most);

  // The surfaces work better at speed, so they then move less.
  const float ratio = k->cruise_speed / safe_speed;
  const float strength = limit(ratio * ratio, 0.4f, 2.5f);
  const float turn_rate = FLIGHT_GRAVITY * tanf(limit(e->roll, -1.0f, 1.0f)) / safe_speed;

  const float pitch_rate = limit(4 * (c->pitch_target - e->pitch), -MAX_PITCH_RATE, MAX_PITCH_RATE) + turn_rate * sinf(e->roll);
  const float missing_pitch = pitch_rate - e->rates.y;
  c->elevator_sum = limit(c->elevator_sum + 2 * k->elevator_per_rate * missing_pitch * STEP, -0.4f, 0.4f);

  const float missing_roll = limit(2 * (bank - e->roll), -MAX_ROLL_RATE, MAX_ROLL_RATE) - e->rates.x;
  c->roll_sum = limit(c->roll_sum + missing_roll * STEP, -ROLL_SUM_LIMIT, ROLL_SUM_LIMIT);
  const float roll = strength * (missing_roll + c->roll_sum);
  const float missing_yaw = turn_rate * cosf(e->roll) - e->rates.z;

  ControlOutput out;
  out.elevator = limit(strength * (k->elevator_per_rate * missing_pitch + c->elevator_sum), -1, 1);
  out.aileron = limit(k->aileron_per_rate * roll, -MAX_AILERON, MAX_AILERON);
  out.rudder = limit(k->rudder_per_roll * roll + strength * k->rudder_per_yaw * missing_yaw, -1, 1);
  out.throttle = limit(throttle, 0, 1);
  watch_power(c, climb, out.throttle);
  expect_speed(c, e, out.throttle * power);
  return out;
}
