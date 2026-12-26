// Declarations for the patched copy aircraft_x.c (see make_aircraft_x.sh).
#ifndef AIRCRAFT_X_H
#define AIRCRAFT_X_H
#include "sim/aircraft.h"
typedef struct {
    Vec3 velocity;
    Vec3 acceleration;
    Vec3 angular_acceleration;
    Quat attitude_rate;
} Derivative;
Derivative derivative(const Aircraft *aircraft, const AircraftState *s, const Controls *controls, Vec3 wind);
extern void (*probe_hook)(int panel, double alpha, double reynolds, const Section *section);
#endif
