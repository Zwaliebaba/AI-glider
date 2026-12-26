// Specialist F: hooks added to private copies of aircraft.c, flight.cpp and sensors.cpp.
// With every field at its default the copies compute exactly what the repository code computes
// (checked by verify_model.c and verify_flight.cpp).
#ifndef EXTRAS_F_H
#define EXTRAS_F_H

#ifdef __cplusplus
extern "C" {
#endif

#include "sim/aircraft.h"

// Constants that aircraft.c hard-codes. Defaults are the hard-coded values.
typedef struct {
    double wing_zero_lift;      // rad, code: -4 deg
    double oswald;              // code: 0.85
    double wing_cm;             // code: -0.08
    double wing_slope_factor;   // multiplies 2*pi/(1+2/AR) of the wing, code: 1
    double htail_slope_factor;  // multiplies the horizontal tail lift slope, code: 1
    double vtail_slope_factor;  // multiplies the fin lift slope, code: 1
    double downwash_factor;     // multiplies 2*CL/(pi*AR), code: 1
    double tail_max_lift;       // code: 0.8
    double tail_cd0;            // code: 0.025
    double re_exponent;         // code: 0.5
    double stall_blend;         // rad, code: 3 deg
    double plate_cap;           // code: 0.8
    double plate_gain;          // code: 1.1, post-stall lift = gain * sin(2 alpha), capped
} ModelExtras;

extern ModelExtras g_extras;
ModelExtras model_extras_default(void);

// out: earth-frame acceleration (3), body angular acceleration (3)
void aircraft_derivative_F(const Aircraft *aircraft, const AircraftState *s, const Controls *controls,
                           Vec3 wind, double out[6]);

// Constants that flight.cpp and sensors.cpp hard-code. Defaults are the hard-coded values.
typedef struct {
    int use_config[2];          // 0: the repository's parameter set; 1: config[] below
    AircraftConfig config[2];   // index 0: 50 cm, index 1: EasyStar
    double servo_lag;           // s, code: 0.04
    double launch_speed;        // m/s, code: 7.5
    double gust_scale;          // multiplies 0.20/0.20/0.08 of the mean wind, code: 1
    double gust_tau;            // s, code: 2
    double imu_noise_scale;     // multiplies white noise and vibration of gyro and accelerometer, code: 1
    double imu_offset_scale;    // multiplies the constant gyro and accelerometer offsets, code: 1
    int gnss_delay_ms;          // code: 120
    double gnss_scale;          // multiplies GNSS wander and white noise, code: 1
    double baro_scale;          // multiplies barometer wander and white noise, code: 1
    double airspeed_scale;      // multiplies airspeed scale error, offset and noise, code: 1
    double compass_scale;       // multiplies compass offset, motor disturbance and noise, code: 1
} WorldExtras;

extern WorldExtras g_world;
WorldExtras world_extras_default(void);

#ifdef __cplusplus
}
#endif
#endif
