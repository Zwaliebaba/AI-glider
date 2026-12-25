// Decides who controls the glider: the pilot, the flight computer, or nobody.
//
// Pure logic without hardware access. Times are in milliseconds from any
// free-running 32-bit counter; the counter may wrap around.
#ifndef SUPERVISOR_SUPERVISOR_H
#define SUPERVISOR_SUPERVISOR_H

#include <stdbool.h>
#include <stdint.h>

#include "supervisor/crsf.h"

enum {
    SUPERVISOR_SERVOS = 5,
    SUPERVISOR_MOTOR_OFF_US = 1000,
    SUPERVISOR_MOTOR_FULL_US = 2000
};

typedef enum {
    MODE_WAITING,    // no radio contact since power-up
    MODE_PILOT,      // the pilot flies
    MODE_AUTOPILOT,  // the flight computer flies
    MODE_FALLBACK    // nobody flies: motor off, surfaces in a fixed gentle turn
} SupervisorMode;

typedef struct {
    bool autopilot_allowed;  // false until the flight computer may steer (stage 5)
    uint32_t radio_timeout_ms;
    uint32_t autopilot_timeout_ms;
    uint32_t confirm_ms;  // uninterrupted frames needed before a link counts as up
    uint16_t low_supply_mv;
    uint8_t servo_channel[SUPERVISOR_SERVOS];  // radio channel index, from 0, per servo
    uint16_t fallback_us[SUPERVISOR_SERVOS];
} SupervisorConfig;

typedef struct {
    bool up;
    bool seen;
    uint32_t last_ms;
    uint32_t since_ms;  // start of the current uninterrupted run
} LinkMonitor;

typedef struct {
    uint16_t motor_us;
    uint16_t servo_us[SUPERVISOR_SERVOS];
    bool light_ok, light_pilot, light_error;
} SupervisorOutput;

typedef struct {
    SupervisorConfig config;
    SupervisorMode mode;
    bool armed;
    bool motor_locked;  // since a fallback, until the pilot lowers the throttle
    bool flown_without_pilot;  // the radio was lost while the autopilot flew

    LinkMonitor radio;
    uint16_t pilot_raw[CRSF_CHANNELS];
    bool quality_zero;  // the receiver reports that the radio link is gone
    bool arm_switch, mode_switch;
    bool arm_primed;  // arm switch seen off since the last disarm

    LinkMonitor autopilot;
    uint16_t autopilot_raw[CRSF_CHANNELS];

    uint16_t fallback_stick_raw[4];  // stick positions to detect that the pilot takes over
    bool fallback_stick_valid;

    bool low_supply;
    uint32_t supply_good_ms;
    uint16_t status_counter;
} Supervisor;

SupervisorConfig supervisor_default_config(void);
void supervisor_init(Supervisor *s, const SupervisorConfig *config, uint32_t now_ms);

void supervisor_radio_frame(Supervisor *s, const CrsfFrame *frame, uint32_t now_ms);
void supervisor_autopilot_frame(Supervisor *s, const CrsfFrame *frame, uint32_t now_ms);

// Call at a fixed rate, at least 50 times per second.
SupervisorOutput supervisor_update(Supervisor *s, uint16_t supply_mv, uint32_t now_ms);

// Builds the frame for the flight computer: pilot channels 1 to 14, then status and counter.
void supervisor_status_frame(Supervisor *s, uint8_t out[CRSF_CHANNELS_FRAME]);

const char *supervisor_mode_name(SupervisorMode mode);

#endif
