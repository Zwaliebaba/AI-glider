// Verifier 2: hooks injected into copies of simulator/src/flight.cpp and sensors.cpp.
// With every field at its default the copies compute what the originals compute (checked by identity run).
#pragma once
#include <cstdint>

struct Hooks {
    // ---- world (flight.cpp) ----
    double updraught = 0;            // m/s of uniformly rising air (positive up)
    double thermal_core = 0;         // m/s at the centre, Gaussian w = core * exp(-(r/R)^2)
    double thermal_radius = 40;      // m
    double thermal_x0 = 0, thermal_y0 = 0;  // centre at t = thermal_t0_ms
    std::uint32_t thermal_t0_ms = 0;
    double thermal_drift_x = 0, thermal_drift_y = 0;  // m/s
    int gust_model = 0;              // 0: the simulator's; 1: Dryden of MIL-F-8785C below 1000 ft (u, v, w)
    bool roll_gust = false;          // adds the roll gust p_g of MIL-F-8785C (with either model)
    // ---- servos and timing (flight.cpp) ----
    bool servo = false;              // switches the block below on
    double servo_offset[3] = {0, 0, 0};  // rad at the surface: elevator, aileron, rudder (added after the lag)
    double servo_tau = 0.04;         // s
    std::uint32_t pre_delay_ms = 0;  // pure delay between supervisor output and the pulse generator (wire, loop wait)
    std::uint32_t pwm_period_ms = 0; // > 0: the command is latched once per period (timer preload)
    std::uint32_t pwm_phase_ms = 0;
    std::uint32_t post_delay_ms = 0; // pure delay after the latch (pulse length, servo dead time)
    // ---- sensors (sensors.cpp) ----
    std::uint32_t start_ms = 0xffffffffu;  // faults below begin at this simulator time
    double airspeed_gain = 1;        // dynamic pressure times this, always (installation / tube loss)
    double airspeed_fault_gain = 1;  // dynamic pressure times this from start_ms
    bool airspeed_stuck = false;     // from start_ms the trapped pressure of that moment stays (sensor noise continues)
    bool airspeed_frozen = false;    // from start_ms the last reading is repeated exactly
    bool baro_stuck = false;         // from start_ms the pressure of that moment stays (sensor noise continues)
    bool baro_frozen = false;        // exact repeat
    double gyro_step[3] = {0, 0, 0}; // rad/s added from start_ms
    double compass_offset[3] = {0, 0, 0};  // share of the field, body axes, always
};
extern Hooks g_h;
