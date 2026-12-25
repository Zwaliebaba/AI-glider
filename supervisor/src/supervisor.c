#include "supervisor/supervisor.h"

#include <string.h>

// Radio channels, counted from 0. ExpressLRS expects the arm switch on channel 5.
enum { ROLL = 0, PITCH = 1, THROTTLE = 2, YAW = 3, ARM = 4, MODE = 5 };

// Channels in the frames from the flight computer: motor, five servos, then these.
enum { AUTOPILOT_MOTOR = 0, AUTOPILOT_SERVO = 1, AUTOPILOT_READY = 14, AUTOPILOT_COUNTER = 15 };

enum {
    SWITCH_ON_US = 1700,
    SWITCH_OFF_US = 1300,
    THROTTLE_LOW_US = 1050,
    STICK_MOVED_RAW = 240,     // 150 microseconds of stick movement
    LINK_GAP_MS = 100,         // a longer gap restarts link confirmation
    SUPPLY_FILTER_MS = 100
};

static const uint8_t sticks[4] = {ROLL, PITCH, THROTTLE, YAW};

static bool link_alive(const LinkMonitor *link, uint32_t now, uint32_t timeout) {
    return link->seen && now - link->last_ms <= timeout;
}

static void link_received(LinkMonitor *link, uint32_t now, uint32_t confirm_ms) {
    if (!link->seen || now - link->last_ms > LINK_GAP_MS) link->since_ms = now;
    link->seen = true;
    link->last_ms = now;
    if (now - link->since_ms >= confirm_ms) link->up = true;
}

static void link_expire(LinkMonitor *link, uint32_t now, uint32_t timeout) {
    if (!link_alive(link, now, timeout)) {
        link->up = false;
        link->seen = false;
    }
}

// Switches have a dead band, so a value in between keeps the old position.
static bool switch_position(uint16_t raw, bool previous) {
    const uint16_t us = crsf_raw_to_us(raw);
    return us >= SWITCH_ON_US || (previous && us > SWITCH_OFF_US);
}

SupervisorConfig supervisor_default_config(void) {
    const SupervisorConfig config = {
        .autopilot_allowed = false,
        .radio_timeout_ms = 500,
        .autopilot_timeout_ms = 100,
        .confirm_ms = 200,
        .low_supply_mv = 4500,
        // Outputs S1 to S5: roll, pitch, yaw, then two free channels.
        .servo_channel = {ROLL, PITCH, YAW, 6, 7},
        // About 1 degree of rudder on S3. Set this per aircraft on the bench.
        .fallback_us = {1500, 1500, 1511, 1500, 1500},
    };
    return config;
}

void supervisor_init(Supervisor *s, const SupervisorConfig *config, uint32_t now_ms) {
    memset(s, 0, sizeof *s);
    s->config = *config;
    s->mode = MODE_WAITING;
    s->supply_good_ms = now_ms;
    for (int i = 0; i < CRSF_CHANNELS; ++i) s->pilot_raw[i] = 992;
    s->pilot_raw[THROTTLE] = 172;
}

void supervisor_radio_frame(Supervisor *s, const CrsfFrame *frame, uint32_t now_ms) {
    uint8_t quality;
    if (crsf_decode_link_quality(frame, &quality)) {
        s->quality_zero = quality == 0;
        return;
    }
    uint16_t raw[CRSF_CHANNELS];
    if (!crsf_decode_channels(frame, raw)) return;
    // Some receivers keep repeating the last channels after the radio link is gone.
    // Only a report of a working link ends this, not the absence of reports.
    if (s->quality_zero) return;
    memcpy(s->pilot_raw, raw, sizeof raw);
    link_received(&s->radio, now_ms, s->config.confirm_ms);
}

void supervisor_autopilot_frame(Supervisor *s, const CrsfFrame *frame, uint32_t now_ms) {
    uint16_t raw[CRSF_CHANNELS];
    if (!crsf_decode_channels(frame, raw)) return;
    // A crashed flight computer can keep sending its last frame. Only a changing
    // counter proves that its control loop still runs.
    const bool running = raw[AUTOPILOT_COUNTER] != s->autopilot_raw[AUTOPILOT_COUNTER];
    const bool ready = crsf_raw_to_us(raw[AUTOPILOT_READY]) >= SWITCH_ON_US;
    if (!ready) s->autopilot.up = s->autopilot.seen = false;  // its own report counts at once
    if (!running || !ready) {
        s->autopilot_raw[AUTOPILOT_COUNTER] = raw[AUTOPILOT_COUNTER];
        return;
    }
    memcpy(s->autopilot_raw, raw, sizeof raw);
    link_received(&s->autopilot, now_ms, s->config.confirm_ms);
}

static bool stick_moved(Supervisor *s) {
    if (!s->fallback_stick_valid) {
        for (int i = 0; i < 4; ++i) s->fallback_stick_raw[i] = s->pilot_raw[sticks[i]];
        s->fallback_stick_valid = true;
        return false;
    }
    for (int i = 0; i < 4; ++i) {
        const int moved = (int)s->pilot_raw[sticks[i]] - (int)s->fallback_stick_raw[i];
        if (moved > STICK_MOVED_RAW || moved < -STICK_MOVED_RAW) return true;
    }
    return false;
}

static void update_arming(Supervisor *s) {
    // Without radio contact the last decision stands; the mode decides about the motor.
    if (!s->radio.up) return;
    s->arm_switch = switch_position(s->pilot_raw[ARM], s->arm_switch);
    if (!s->arm_switch) {
        s->armed = false;
        s->arm_primed = true;
        return;
    }
    if (s->armed || !s->arm_primed) return;
    // Arming hands the motor to the pilot's throttle, never to an autopilot that already flies.
    if (s->mode == MODE_AUTOPILOT) return;
    // Switching on with the throttle up does not arm; switch off and on again.
    s->armed = crsf_raw_to_us(s->pilot_raw[THROTTLE]) <= THROTTLE_LOW_US;
    s->arm_primed = false;
}

// After a fallback the motor stays off until the pilot lowers the throttle. Steering returns at
// once, but a returning radio never restarts the propeller by itself. The same holds when the
// autopilot flew without a radio: by then the glider may lie on the ground.
static void update_motor_lock(Supervisor *s) {
    const bool lowered = s->radio.up && crsf_raw_to_us(s->pilot_raw[THROTTLE]) <= THROTTLE_LOW_US;
    if (s->mode == MODE_FALLBACK) {
        s->motor_locked = true;
    } else if (lowered) {
        s->motor_locked = s->flown_without_pilot = false;
    } else if (s->mode == MODE_AUTOPILOT && !s->radio.up) {
        s->flown_without_pilot = true;
    } else if (s->mode == MODE_PILOT && s->flown_without_pilot) {
        s->motor_locked = true;
        s->flown_without_pilot = false;
    }
}

static SupervisorMode next_mode(Supervisor *s) {
    const bool pilot = s->radio.up;
    const bool autopilot = s->config.autopilot_allowed && s->autopilot.up;

    bool switched_on = false;
    if (pilot) {
        const bool before = s->mode_switch;
        s->mode_switch = switch_position(s->pilot_raw[MODE], before);
        switched_on = s->mode_switch && !before;
    }

    switch (s->mode) {
        case MODE_WAITING:
            // Ignores a mode switch that is already on at power-up.
            return pilot ? MODE_PILOT : MODE_WAITING;
        case MODE_PILOT:
            if (!pilot) return autopilot ? MODE_AUTOPILOT : MODE_FALLBACK;
            return switched_on && autopilot ? MODE_AUTOPILOT : MODE_PILOT;
        case MODE_AUTOPILOT:
            if (pilot && !s->mode_switch) return MODE_PILOT;
            return autopilot ? MODE_AUTOPILOT : MODE_FALLBACK;
        case MODE_FALLBACK:
            // The autopilot does not get control back by itself: it may have restarted in flight.
            if (!pilot) {
                s->fallback_stick_valid = false;
                return MODE_FALLBACK;
            }
            if (!s->config.autopilot_allowed || !s->mode_switch || stick_moved(s)) return MODE_PILOT;
            return MODE_FALLBACK;
    }
    return MODE_FALLBACK;
}

static uint16_t motor_limit(uint16_t us) {
    return us < SUPERVISOR_MOTOR_OFF_US    ? SUPERVISOR_MOTOR_OFF_US
           : us > SUPERVISOR_MOTOR_FULL_US ? SUPERVISOR_MOTOR_FULL_US
                                           : us;
}

SupervisorOutput supervisor_update(Supervisor *s, uint16_t supply_mv, uint32_t now_ms) {
    link_expire(&s->radio, now_ms, s->config.radio_timeout_ms);
    link_expire(&s->autopilot, now_ms, s->config.autopilot_timeout_ms);
    update_arming(s);

    const SupervisorMode mode = next_mode(s);
    if (mode == MODE_FALLBACK && s->mode != MODE_FALLBACK) s->fallback_stick_valid = false;
    s->mode = mode;
    update_motor_lock(s);
    const bool motor_allowed = s->armed && !s->motor_locked;

    if (supply_mv >= s->config.low_supply_mv) s->supply_good_ms = now_ms;
    s->low_supply = now_ms - s->supply_good_ms > SUPPLY_FILTER_MS;

    SupervisorOutput out = {.motor_us = SUPERVISOR_MOTOR_OFF_US};
    for (int i = 0; i < SUPERVISOR_SERVOS; ++i) out.servo_us[i] = s->config.fallback_us[i];
    if (mode == MODE_PILOT) {
        for (int i = 0; i < SUPERVISOR_SERVOS; ++i) {
            out.servo_us[i] = crsf_raw_to_us(s->pilot_raw[s->config.servo_channel[i]]);
        }
        if (motor_allowed) out.motor_us = motor_limit(crsf_raw_to_us(s->pilot_raw[THROTTLE]));
    } else if (mode == MODE_AUTOPILOT) {
        for (int i = 0; i < SUPERVISOR_SERVOS; ++i) {
            out.servo_us[i] = crsf_raw_to_us(s->autopilot_raw[AUTOPILOT_SERVO + i]);
        }
        if (motor_allowed) out.motor_us = motor_limit(crsf_raw_to_us(s->autopilot_raw[AUTOPILOT_MOTOR]));
    }

    out.light_ok = now_ms / 500 % 2 == 0;
    out.light_pilot = mode == MODE_PILOT;
    // Steady: fallback. Slow blink: waiting for the radio. Fast blink: 5 V supply is low.
    out.light_error = mode == MODE_FALLBACK  ? true
                      : s->low_supply        ? now_ms / 100 % 2 == 0
                      : mode == MODE_WAITING ? now_ms / 500 % 2 == 0
                                             : false;
    return out;
}

void supervisor_status_frame(Supervisor *s, uint8_t out[CRSF_CHANNELS_FRAME]) {
    uint16_t raw[CRSF_CHANNELS];
    memcpy(raw, s->pilot_raw, sizeof raw);
    raw[14] = (uint16_t)((unsigned)s->mode | (s->armed ? 4u : 0u) | (s->radio.up ? 8u : 0u) |
                         (s->low_supply ? 16u : 0u) | (s->motor_locked ? 32u : 0u));
    s->status_counter = (uint16_t)((s->status_counter + 1u) & CRSF_RAW_MAX);
    raw[15] = s->status_counter;
    crsf_encode_channels(raw, out);
}

const char *supervisor_mode_name(SupervisorMode mode) {
    switch (mode) {
        case MODE_WAITING: return "waiting";
        case MODE_PILOT: return "pilot";
        case MODE_AUTOPILOT: return "autopilot";
        case MODE_FALLBACK: return "fallback";
    }
    return "unknown";
}
