// Copy of flight/src/control.c; the only changes: the 50 cm glider's rudder_per_roll can be set by the environment variable P_RUDDER_PER_ROLL_50, and MAX_AILERON by P_MAX_AILERON.
#include "flight/control.h"

#include <stdlib.h>
#include <string.h>

static const float STEP = ESTIMATOR_PERIOD_MS / 1000.0f;

static const float MAX_PITCH = 25 * FLIGHT_PI / 180;
static const float MAX_PITCH_TARGET_RATE = 40 * FLIGHT_PI / 180;  // rad/s
static const float MAX_PITCH_RATE = 60 * FLIGHT_PI / 180;
static const float MAX_ROLL_RATE = 45 * FLIGHT_PI / 180;
static const float ROLL_SUM_LIMIT = 0.3f;  // rad/s
// More would stall the wing tip whose aileron goes down, and that wing then drops.
static float max_aileron(void) {
    const char *s = getenv("P_MAX_AILERON");
    return s ? (float)atof(s) : 0.4f;
}

ControlConfig control_50cm_config(void) {
    const ControlConfig config = {
        .cruise_speed = 6.4f,
        .max_bank = radians(30),
        .max_climb = 1.2f,
        .cruise_throttle = 0.33f,
        .throttle_per_climb = 0.33f,
        .elevator_per_rate = 0.06f,
        .rudder_per_roll = 0.25f,
    };
    ControlConfig changed = config;
    if (getenv("P_RUDDER_PER_ROLL_50")) changed.rudder_per_roll = (float)atof(getenv("P_RUDDER_PER_ROLL_50"));
    return changed;
}

ControlConfig control_easystar_config(void) {
    const ControlConfig config = {
        .cruise_speed = 8.4f,
        .max_bank = radians(30),
        .max_climb = 2.0f,
        .cruise_throttle = 0.16f,
        .throttle_per_climb = 0.18f,
        .elevator_per_rate = 0.25f,
        .aileron_per_rate = 0.30f,
        .rudder_per_roll = 0.15f,
        .rudder_per_yaw = 0.15f,
    };
    return config;
}

void control_init(Controller *c, const ControlConfig *config) {
    memset(c, 0, sizeof *c);
    c->config = *config;
}

void control_engage(Controller *c, const Estimator *e) {
    c->elevator_sum = c->roll_sum = c->throttle_sum = 0;
    // Not the present pitch: after a steep climb that would hold the nose up until it stalls.
    c->pitch_sum = 0;
    c->pitch_target = e->pitch;
    c->speed_filtered = estimator_airspeed_now(e);
    c->speed_rate = 0;
}

static float toward(float value, float goal, float step) {
    return value + limit(goal - value, -step, step);
}

ControlOutput control_update(Controller *c, const Estimator *e, const ControlTarget *target,
                             bool motor_available) {
    const ControlConfig *k = &c->config;
    const float speed = estimator_airspeed_now(e);
    const float safe_speed = fmaxf(speed, 0.6f * k->cruise_speed);
    const float bank = limit(target->bank, -k->max_bank, k->max_bank);
    // In a turn the wing carries more, so the glider must fly faster to stay clear of the stall.
    // Gusts grow with the wind, so wind asks for extra speed too.
    const float wind = sqrtf(e->state.wind_north * e->state.wind_north + e->state.wind_east * e->state.wind_east);
    const float speed_target = target->speed / sqrtf(cosf(limit(e->roll, -1.0f, 1.0f))) + 0.15f * limit(wind, 0, 8);

    // Smooths gusts out of the speed.
    c->speed_rate = (speed - c->speed_filtered) / 0.4f;
    c->speed_filtered += c->speed_rate * STEP;

    // Speed with the nose: too fast raises it, too slow lowers it.
    const float too_fast = c->speed_filtered - speed_target;
    c->pitch_sum = limit(c->pitch_sum + 0.03f * too_fast * STEP, -MAX_PITCH, MAX_PITCH);
    const float pitch_goal = limit(c->pitch_sum + 0.07f * too_fast + 0.03f * c->speed_rate, -MAX_PITCH, MAX_PITCH);
    c->pitch_target = toward(c->pitch_target, pitch_goal, MAX_PITCH_TARGET_RATE * STEP);

    // Height with the motor. Speed counts too: a glider that is too fast can climb by itself.
    const float energy_error = target->height - estimator_height(e) - speed_target * too_fast / FLIGHT_GRAVITY;
    const float climb_goal = limit(0.35f * energy_error, -k->max_climb, k->max_climb);
    const float climb = -e->state.velocity.z + c->speed_filtered * c->speed_rate / FLIGHT_GRAVITY;
    const float missing_climb = climb_goal - climb;
    float throttle = k->cruise_throttle + c->throttle_sum + k->throttle_per_climb * (climb_goal + 0.5f * missing_climb);
    if (!motor_available) {
        throttle = 0;
        c->throttle_sum = 0;
    } else if ((throttle < 1 || missing_climb < 0) && (throttle > 0 || missing_climb > 0)) {
        c->throttle_sum = limit(c->throttle_sum + 0.3f * k->throttle_per_climb * missing_climb * STEP, -0.5f, 0.5f);
    }

    // The surfaces work better at speed, so they then move less.
    const float ratio = k->cruise_speed / safe_speed;
    const float strength = limit(ratio * ratio, 0.4f, 2.5f);
    const float turn_rate = FLIGHT_GRAVITY * tanf(limit(e->roll, -1.0f, 1.0f)) / safe_speed;

    const float pitch_rate = limit(4 * (c->pitch_target - e->pitch), -MAX_PITCH_RATE, MAX_PITCH_RATE) +
                             turn_rate * sinf(e->roll);
    const float missing_pitch = pitch_rate - e->rates.y;
    c->elevator_sum = limit(c->elevator_sum + 2 * k->elevator_per_rate * missing_pitch * STEP, -0.4f, 0.4f);

    const float missing_roll = limit(2 * (bank - e->roll), -MAX_ROLL_RATE, MAX_ROLL_RATE) - e->rates.x;
    c->roll_sum = limit(c->roll_sum + missing_roll * STEP, -ROLL_SUM_LIMIT, ROLL_SUM_LIMIT);
    const float roll = strength * (missing_roll + c->roll_sum);
    const float missing_yaw = turn_rate * cosf(e->roll) - e->rates.z;

    ControlOutput out;
    out.elevator = limit(strength * (k->elevator_per_rate * missing_pitch + c->elevator_sum), -1, 1);
    out.aileron = limit(k->aileron_per_rate * roll, -max_aileron(), max_aileron());
    out.rudder = limit(k->rudder_per_roll * roll + strength * k->rudder_per_yaw * missing_yaw, -1, 1);
    out.throttle = limit(throttle, 0, 1);
    return out;
}
