#include "flight/autopilot.h"

#include <string.h>

// Pilot channels in the supervisor's status frame, then its own status.
enum { STICK_ROLL = 0, STICK_PITCH = 1 };
enum { STATUS_MODE = 3, STATUS_ARMED = 4, STATUS_RADIO = 8, STATUS_MOTOR_LOCKED = 32 };

enum { LANDED_AFTER_MS = 2000 };
enum { STICK_REST = 220, STICK_REST_MS = 500 };  // raw units, a quarter of the travel

static const float STEP = ESTIMATOR_PERIOD_MS / 1000.0f;
static const float STICK_CENTRE = 0.08f;         // smaller movements do nothing
static const float BANK_PER_SECOND = 60 * FLIGHT_PI / 180;  // at full stick
static const float LEVEL_WITHIN = 5 * FLIGHT_PI / 180;
static const float RADIO_LOST_BANK = 20 * FLIGHT_PI / 180;
static const float MAX_HEIGHT = 110;  // m, below the legal 120 m

void autopilot_init(Autopilot *a, const ControlConfig *config) {
    memset(a, 0, sizeof *a);
    estimator_init(&a->estimator);
    control_init(&a->controller, config);
    crsf_parser_init(&a->parser);
    a->status = AUTOPILOT_ALIGNING;
}

static float stick(const Autopilot *a, int channel) {
    const float value = (float)((int)a->pilot_raw[channel] - (int)a->centre_raw[channel]) / 820.0f;
    return fabsf(value) < STICK_CENTRE ? 0 : limit(value, -1, 1);
}

// Takes the present bank and height as target. A glider that is nearly level becomes level.
static void take_control(Autopilot *a) {
    const Estimator *e = &a->estimator;
    const ControlConfig *k = &a->controller.config;
    control_engage(&a->controller, e);
    a->target.bank = fabsf(e->roll) < 2 * LEVEL_WITHIN ? 0 : limit(e->roll, -k->max_bank, k->max_bank);
    a->target.height = limit(estimator_height(e), AUTOPILOT_MIN_HEIGHT, MAX_HEIGHT);
    a->target.speed = k->cruise_speed;
    a->sticks_count = false;
    a->moved_ms = e->now_ms;
}

// The pilot may have trimmed the sticks, or still hold one while switching over. They count only
// after both have rested for a moment, and that position is their centre.
static bool sticks_rested(Autopilot *a) {
    if (a->sticks_count) return true;
    for (int i = 0; i < 2; ++i) {
        const int moved = (int)a->pilot_raw[i] - (int)a->centre_raw[i];
        const int offset = (int)a->pilot_raw[i] - 992;
        const bool resting = moved > -20 && moved < 20 && offset > -STICK_REST && offset < STICK_REST;
        if (resting) continue;
        a->centre_raw[i] = a->pilot_raw[i];
        a->moved_ms = a->estimator.now_ms;
    }
    a->sticks_count = a->estimator.now_ms - a->moved_ms > STICK_REST_MS;
    return a->sticks_count;
}

// The sticks move the targets, and the glider keeps what it has when the pilot lets go.
static void follow_sticks(Autopilot *a) {
    if (!sticks_rested(a)) return;
    const ControlConfig *k = &a->controller.config;
    const float roll = stick(a, STICK_ROLL), forward = stick(a, STICK_PITCH);
    if (roll != 0) {
        a->target.bank = limit(a->target.bank + roll * BANK_PER_SECOND * STEP, -k->max_bank, k->max_bank);
    } else if (fabsf(a->target.bank) < LEVEL_WITHIN) {
        a->target.bank = 0;
    }
    const float height = a->target.height - forward * 2 * k->max_climb * STEP;
    a->target.height = limit(height, AUTOPILOT_MIN_HEIGHT, MAX_HEIGHT);
}

static AutopilotStatus judge(Autopilot *a) {
    const Estimator *e = &a->estimator;
    if (!e->aligned) return e->missing == SENSOR_COUNT ? AUTOPILOT_ALIGNING : AUTOPILOT_SENSOR_FAULT;
    if (!estimator_healthy(e)) return AUTOPILOT_SENSOR_FAULT;
    const bool still = vec3f_norm(e->rates) < radians(3) && vec3f_norm(e->state.velocity) < 1;
    if (!still) a->still_ms = e->now_ms;
    if (e->now_ms - a->still_ms > LANDED_AFTER_MS) return AUTOPILOT_LANDED;
    // Once it flies, it may also glide down below the minimum.
    if (!a->flying && estimator_height(e) < AUTOPILOT_MIN_HEIGHT) return AUTOPILOT_TOO_LOW;
    return AUTOPILOT_READY;
}

void autopilot_imu(Autopilot *a, const ImuSample *sample, uint32_t now_ms) {
    estimator_imu(&a->estimator, sample, now_ms);
    a->status = judge(a);
    if (!a->flying) {
        // Follow along, so that the first command fits the present flight.
        take_control(a);
    } else if (a->radio) {
        follow_sticks(a);
    } else {
        // It cannot fly home yet. Without a pilot it circles down with the motor off.
        a->target.bank = a->target.bank < 0 ? -RADIO_LOST_BANK : RADIO_LOST_BANK;
    }
    a->output = control_update(&a->controller, &a->estimator, &a->target, a->motor_available && a->radio);
}

void autopilot_supervisor_byte(Autopilot *a, uint8_t byte) {
    CrsfFrame frame;
    uint16_t raw[CRSF_CHANNELS];
    if (!crsf_parser_feed(&a->parser, byte, &frame) || !crsf_decode_channels(&frame, raw)) return;
    memcpy(a->pilot_raw, raw, sizeof raw);
    const unsigned status = raw[AUTOPILOT_STATUS_CHANNEL];
    a->flying = (status & STATUS_MODE) == MODE_AUTOPILOT;
    a->motor_available = (status & STATUS_ARMED) != 0 && (status & STATUS_MOTOR_LOCKED) == 0;
    a->radio = (status & STATUS_RADIO) != 0;
}

static uint16_t surface_raw(float value) {
    return crsf_us_to_raw((uint16_t)(1500.5f + 500 * value));
}

void autopilot_frame(Autopilot *a, uint8_t out[CRSF_CHANNELS_FRAME]) {
    uint16_t raw[CRSF_CHANNELS];
    for (int i = 0; i < CRSF_CHANNELS; ++i) raw[i] = 992;
    raw[0] = crsf_us_to_raw((uint16_t)(1000.5f + 1000 * a->output.throttle));
    raw[1] = surface_raw(a->output.aileron);
    raw[2] = surface_raw(-a->output.elevator);  // longer pulses lower the nose
    raw[3] = surface_raw(a->output.rudder);
    raw[14] = crsf_us_to_raw(a->status == AUTOPILOT_READY ? 2000 : 1000);
    a->counter = (uint16_t)((a->counter + 1u) & CRSF_RAW_MAX);
    raw[15] = a->counter;
    crsf_encode_channels(raw, out);
}
