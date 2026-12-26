// Harness shared by every probe of specialist A.
//
// It textually includes a copy of sim/src/aircraft.c so that the static functions
// coefficients(), thrust() and derivative() can be called directly. By default the
// copy is the byte-identical aircraft_copy.c; with -DVARIANT it is aircraft_var.c,
// the patched copy whose switches (struct Knobs KN) are all off by default.
#ifndef A_ACCESS_H
#define A_ACCESS_H

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef VARIANT
#include "aircraft_var.c"
#else
#include "aircraft_copy.c"
#endif

typedef struct {
    Vec3 force;   // body axes, N, aerodynamic + thrust (gravity removed)
    Vec3 moment;  // body axes, N m, about the centre of gravity
} Load;

// Aerodynamic + propulsive load on the aircraft in a given state.
static Load load_of(const Aircraft *a, const AircraftState *s, const Controls *c, Vec3 wind) {
    const Derivative d = derivative(a, s, c, wind);
    const AircraftConfig *k = &a->config;
    const Vec3 specific = vec3_sub(d.acceleration, vec3(0, 0, SIM_GRAVITY));
    Load l;
    l.force = vec3_scale(quat_unrotate(s->attitude, specific), k->mass);
    const Vec3 I = k->inertia, w = s->rates;
    const Vec3 h = vec3(I.x * w.x, I.y * w.y, I.z * w.z);
    const Vec3 Ia = vec3(I.x * d.angular_acceleration.x, I.y * d.angular_acceleration.y,
                         I.z * d.angular_acceleration.z);
    l.moment = vec3_add(Ia, vec3_cross(w, h));
    return l;
}

// State with identity attitude, body-axis air velocity (u, v, w) and body rates (p, q, r).
static AircraftState state_uvw(Vec3 uvw, Vec3 pqr) {
    AircraftState s;
    memset(&s, 0, sizeof s);
    s.attitude.w = 1;
    s.velocity = uvw;
    s.rates = pqr;
    return s;
}

// State at airspeed V, angle of attack alpha and sideslip beta (rad), zero rates.
static AircraftState state_ab(double V, double alpha, double beta) {
    return state_uvw(vec3(V * cos(alpha) * cos(beta), V * sin(beta), V * sin(alpha) * cos(beta)),
                     vec3(0, 0, 0));
}

typedef struct {
    double CL, CD, CY, Cl, Cm, Cn;  // wind axes for CL, CD; body axes for the moments
} Coef;

static double wing_area(const AircraftConfig *k) { return k->span * k->chord; }

// Whole-aircraft coefficients. Moments about the centre of gravity, referred to S, c (pitch)
// and b (roll, yaw).
static Coef coef_of(const Aircraft *a, const AircraftState *s, const Controls *c) {
    const AircraftConfig *k = &a->config;
    const Load l = load_of(a, s, c, vec3(0, 0, 0));
    const Vec3 air = quat_unrotate(s->attitude, s->velocity);
    const double V = vec3_norm(air);
    const double q = 0.5 * SIM_AIR_DENSITY * V * V, S = wing_area(k);
    const double alpha = atan2(air.z, air.x);
    Coef r;
    // Drag along the air velocity, lift perpendicular to it in the x-z plane.
    const double X = l.force.x, Z = l.force.z;
    r.CL = (X * sin(alpha) - Z * cos(alpha)) / (q * S);
    r.CD = -(vec3_dot(l.force, air) / V) / (q * S);
    r.CY = l.force.y / (q * S);
    r.Cl = l.moment.x / (q * S * k->span);
    r.Cm = l.moment.y / (q * S * k->chord);
    r.Cn = l.moment.z / (q * S * k->span);
    return r;
}

static double deg(double rad) { return rad * 180.0 / SIM_PI; }
static double rad(double d) { return d * SIM_PI / 180.0; }

#endif
