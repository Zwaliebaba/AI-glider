// Review D: error terms that the simulator does not model, injected into patched copies of
// sensors.cpp and flight.cpp. With every field at its default the patched copies compute exactly
// what the originals compute (checked by probe_identity.cpp).
#pragma once

#include <cstdint>

struct Inject {
    // Faults and time-dependent terms start at this simulator time (ms). "since" below is the time
    // from then on, in seconds.
    std::uint32_t start_ms = 0xffffffffu;

    // ---------------- inertial sensor ----------------
    bool imu = false;                    // switches the block below on
    double imu_arm[3] = {0, 0, 0};       // m, sensor position from the centre of gravity, body axes
    double imu_tilt[3] = {0, 0, 0};      // rad, mounting error about body x, y, z
    double gyro_scale = 0;               // fraction, all axes
    double accel_scale = 0;              // fraction, all axes
    double gyro_step[3] = {0, 0, 0};     // rad/s, added from start_ms
    double gyro_ramp[3] = {0, 0, 0};     // rad/s per s, from start_ms
    double accel_step[3] = {0, 0, 0};    // m/s^2, from start_ms
    double accel_ramp[3] = {0, 0, 0};    // m/s^2 per s, from start_ms
    double vib_hz = 0;                   // Hz of the tone at full throttle; scales with sqrt(throttle)
    double vib_hz_fixed = 0;             // Hz, used instead when > 0 (does not change with throttle)
    double vib_accel[3] = {0, 0, 0};     // m/s^2 amplitude at full throttle; scales with throttle
    double vib_gyro[3] = {0, 0, 0};      // rad/s amplitude at full throttle; scales with throttle
    double vib_white_accel = 0;          // m/s^2 per 1 kHz sample at full throttle, white
    double vib_white_gyro = 0;           // rad/s per 1 kHz sample at full throttle, white
    double accel_range = 16 * 9.81;      // m/s^2, clipping (the original value)
    double gyro_range = 0;               // rad/s, clipping; 0 = none (the original)
    double imu_drop = 0;                 // probability that a 200 Hz sample is lost
    bool imu_frozen = false;             // from start_ms the sensor repeats its last sample

    // ---------------- satellite navigation ----------------
    std::uint32_t gnss_delay_ms = 120;   // true delay; the estimator assumes 120 ms
    double gnss_filter_tau = 0;          // s, first-order lag of the receiver's own filter
    double gnss_noise_gain = 1;          // multiplies wander and white noise of position and velocity
    double gnss_outage_period = 0;       // s; with gnss_outage_length: silent that long every period
    double gnss_outage_length = 0;       // s
    double gnss_jump[3] = {0, 0, 0};     // m, position step from start_ms for gnss_jump_seconds
    double gnss_jump_seconds = 0;
    double gnss_ramp[3] = {0, 0, 0};     // m/s, position creep from start_ms (multipath)
    double gnss_vel_step[3] = {0, 0, 0}; // m/s velocity error from start_ms for gnss_jump_seconds
    bool gnss_frozen = false;            // from start_ms the receiver repeats its last fix

    // ---------------- barometer ----------------
    double baro_cp = 0;                  // static-pressure error as a share of dynamic pressure
    double baro_throttle = 0;            // Pa at full throttle
    double baro_step = 0;                // Pa from start_ms
    double baro_ramp = 0;                // Pa per s from start_ms
    double baro_noise = 0;               // Pa extra white noise
    bool baro_frozen = false;            // repeats its last reading from start_ms

    // ---------------- airspeed tube ----------------
    double pitot_scale = 0;              // extra scale error of the dynamic pressure (installation)
    double pitot_offset = 0;             // Pa
    double pitot_fault_scale = 0;        // from start_ms: dynamic pressure times (1 + this)
    double pitot_ramp = 0;               // Pa per s from start_ms
    bool pitot_frozen = false;           // repeats its last reading from start_ms
    double pitot_throttle = 0;           // Pa more at full throttle (suction at the static side)

    // ---------------- compass ----------------
    double compass_hard[3] = {0, 0, 0};      // offset as a share of the field, body axes
    double compass_throttle[3] = {0, 0, 0};  // share of the field at full throttle
    double compass_soft[3] = {0, 0, 0};      // scale error per body axis
    double compass_step[3] = {0, 0, 0};      // offset from start_ms
    bool compass_frozen = false;

    // ---------------- servos, motor, radio (flight.cpp) ----------------
    bool servo = false;                  // switches the servo block on
    double servo_tau = 0.04;             // s, first-order lag (the original value)
    std::uint32_t pwm_period_ms = 0;     // > 0: commands reach the servo only once per period
    std::uint32_t pwm_phase_ms = 0;      // at this millisecond of the period
    std::uint32_t servo_dead_ms = 0;     // pure delay before the servo starts to move
    double servo_rate = 0;               // rad/s of surface, 0 = no limit
    double servo_deadband = 0;           // rad of surface: smaller errors do not move the servo
    double servo_backlash = 0;           // rad of surface, total play between servo and surface
    double servo_offset[3] = {0, 0, 0};  // rad of surface: elevator, aileron, rudder trim error
    double motor_tau = 0;                // s, thrust lag; 0 = at once (the original)
    double thrust_gain = 1;              // thrust at a given throttle
    double throttle_power = 1;           // thrust follows throttle^power (1 = the original)
    std::uint16_t fallback_rudder_us = 1520;  // the original value
    double radio_loss = 0;               // probability that a radio frame is lost
    double radio_fade_period = 0;        // s; with radio_fade_length: no frames that long every period
    double radio_fade_length = 0;        // s
    std::uint16_t supply_mv = 5000;      // the original value

    // ---------------- before the throw, and the propeller (flight.cpp) ----------------
    double hand_sway_rate = 0;           // rad/s amplitude of a slow sway of the hand that holds the glider
    double hand_sway_period = 4;         // s
    double hand_tremor_rate = 0;         // rad/s amplitude of a 9 Hz tremor
    double prop_drag_area = 0;           // m^2 of drag area added while the motor is off
};

extern Inject g_inject;
