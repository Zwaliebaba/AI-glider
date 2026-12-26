// Verifier 3, claim 8: does the 50 cm stand-in transfer to a Ranger-like airframe? Stock library only:
// every change is a field of AircraftConfig. Trim by force balance (one tiny step gives the
// accelerations), spiral root from the time history of the bank angle.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "sim/aircraft.h"
static const Vec3 CALM = {0, 0, 0};

// earth-frame acceleration (x forward, z down) and pitch acceleration in steady symmetric flight
static void accel(const AircraftConfig *c, double V, double gamma, double alpha, double elev, double thr, double *ax, double *az, double *qd) {
    Aircraft a;
    aircraft_init(&a, c);
    a.state.attitude = quat_from_euler(0, alpha - gamma, 0);
    a.state.velocity = vec3(V * cos(gamma), 0, V * sin(gamma));
    Controls u = {0};
    u.elevator = elev; u.throttle = thr;
    const Vec3 v0 = a.state.velocity;
    const double dt = 1e-7;
    aircraft_step(&a, &u, CALM, dt);
    *ax = (a.state.velocity.x - v0.x) / dt; *az = (a.state.velocity.z - v0.z) / dt; *qd = a.state.rates.y / dt;
}
// glide with neutral elevator at speed V: solve gamma, alpha and the tail incidence
static void glide_trim(AircraftConfig *c, double V, double *gamma, double *alpha, int solve_tail) {
    double g = 0.15, al = 0.08;
    for (int outer = 0; outer < 60; ++outer) {
        // alpha: force normal to the flight path = 0; gamma: force along the path = 0; tail incidence: moment = 0
        double lo = -0.15, hi = 0.14, ax, az, qd;
        for (int i = 0; i < 50; ++i) {
            al = 0.5 * (lo + hi);
            accel(c, V, g, al, 0, 0, &ax, &az, &qd);
            const double normal = -ax * sin(g) + az * cos(g);   // positive: sinking away from the path -> more alpha
            if (normal > 0) lo = al; else hi = al;
        }
        lo = 0.0, hi = 0.8;
        for (int i = 0; i < 50; ++i) {
            g = 0.5 * (lo + hi);
            accel(c, V, g, al, 0, 0, &ax, &az, &qd);
            const double along = ax * cos(g) + az * sin(g);     // positive: speeding up -> too steep
            if (along > 0) hi = g; else lo = g;
        }
        if (solve_tail) {
            lo = deg_to_rad(-12), hi = deg_to_rad(12);
            AircraftConfig t = *c;
            t.tail_incidence = hi; accel(&t, V, g, al, 0, 0, &ax, &az, &qd); const double qhi = qd;
            for (int i = 0; i < 50; ++i) {
                t.tail_incidence = 0.5 * (lo + hi);
                accel(&t, V, g, al, 0, 0, &ax, &az, &qd);
                if ((qd > 0) == (qhi > 0)) hi = t.tail_incidence; else lo = t.tail_incidence;
            }
            c->tail_incidence = 0.5 * (lo + hi);
        }
    }
    *gamma = g, *alpha = al;
}
// level flight at speed V: alpha, elevator and throttle
static void level_trim(const AircraftConfig *c, double V, double *alpha, double *elev, double *thr) {
    double al = 0.05, el = 0, th = 0.3, ax, az, qd;
    for (int outer = 0; outer < 60; ++outer) {
        double lo = -0.15, hi = 0.14;
        for (int i = 0; i < 50; ++i) { al = 0.5 * (lo + hi); accel(c, V, 0, al, el, th, &ax, &az, &qd); if (az > 0) lo = al; else hi = al; }
        lo = deg_to_rad(-25), hi = deg_to_rad(25);
        accel(c, V, 0, al, hi, th, &ax, &az, &qd); const double qhi = qd;
        for (int i = 0; i < 50; ++i) { el = 0.5 * (lo + hi); accel(c, V, 0, al, el, th, &ax, &az, &qd); if ((qd > 0) == (qhi > 0)) hi = el; else lo = el; }
        lo = 0, hi = 1;
        for (int i = 0; i < 50; ++i) { th = 0.5 * (lo + hi); accel(c, V, 0, al, el, th, &ax, &az, &qd); if (ax > 0) hi = th; else lo = th; }
    }
    *alpha = al, *elev = el, *thr = th;
}
// spiral root: slope of ln|bank| once the fast modes have died, from a 1 deg bank
static double spiral_root(const AircraftConfig *c, double V, double gamma, double alpha, double elev, double thr) {
    Aircraft a;
    aircraft_init(&a, c);
    a.state.attitude = quat_from_euler(deg_to_rad(1), alpha - gamma, 0);
    a.state.velocity = vec3(V * cos(gamma), 0, V * sin(gamma));
    Controls u = {0};
    u.elevator = elev; u.throttle = thr;
    double st = 0, sy = 0, stt = 0, sty = 0; int n = 0;
    for (long i = 1; i <= 40000; ++i) {
        aircraft_step(&a, &u, CALM, 0.001);
        const double t = i * 0.001, b = fabs(rad_to_deg(quat_roll(a.state.attitude)));
        if (t < 3) continue;
        if (b < 1e-3 || b > 12) break;        // stay in the linear range and above round-off
        if (i % 50 == 0) { const double y = log(b); st += t; sy += y; stt += t * t; sty += t * y; ++n; }
    }
    return n > 5 ? (n * sty - st * sy) / (n * stt - st * st) : NAN;
}
static double trimmed_max_lift(const AircraftConfig *c, double V) {
    double best = 0;
    for (double ad = 1; ad <= 16; ad += 0.05) {
        const double alpha = deg_to_rad(ad);
        double lo = deg_to_rad(-25), hi = deg_to_rad(25), ax, az, qd, el = 0;
        accel(c, V, 0, alpha, lo, 0, &ax, &az, &qd); const double qlo = qd;
        accel(c, V, 0, alpha, hi, 0, &ax, &az, &qd); const double qhi = qd;
        if (qlo * qhi > 0) continue;
        for (int i = 0; i < 40; ++i) { el = 0.5 * (lo + hi); accel(c, V, 0, alpha, el, 0, &ax, &az, &qd); if ((qd > 0) == (qhi > 0)) hi = el; else lo = el; }
        const double lift = c->mass * (SIM_GRAVITY - az);  // level flight path: vertical aerodynamic force
        const double cl = lift / (0.5 * SIM_AIR_DENSITY * V * V * c->span * c->chord);
        if (cl > best) best = cl;
    }
    return best;
}
static void report(const char *name, AircraftConfig c, double V, double cruise, int retrim) {
    double gamma, alpha, la, le, lt;
    glide_trim(&c, V, &gamma, &alpha, retrim);
    const double root_glide = spiral_root(&c, V, gamma, alpha, 0, 0);
    level_trim(&c, cruise, &la, &le, &lt);
    const double root_level = spiral_root(&c, cruise, 0, la, le, lt);
    Aircraft a;
    aircraft_init(&a, &c);
    a.state.attitude = quat_from_euler(0, alpha - gamma, 0);
    a.state.velocity = vec3(V * cos(gamma), 0, V * sin(gamma));
    Controls u = {0};
    u.rudder = deg_to_rad(1);
    for (long i = 0; i < 60000; ++i) aircraft_step(&a, &u, CALM, 0.001);
    const double clmax = trimmed_max_lift(&c, 0.85 * V);
    const double vs = sqrt(2 * c.mass * SIM_GRAVITY / (SIM_AIR_DENSITY * c.span * c.chord * clmax));
    const double power = aircraft_power(&c, lt, cruise);
    printf("%-34s tail inc %+5.2f | glide %.2f m/s sink %.3f L/D %.2f | spiral root glide %+.3f /s, level %+.3f /s | 1 deg rudder: bank %5.1f deg, %.2f m/s | stall %.2f m/s | level at %.1f: throttle %.3f, %.2f W, %.0f min on 3.7 Wh\n",
           name, rad_to_deg(c.tail_incidence), V, V * sin(gamma), 1 / tan(gamma), root_glide, root_level, rad_to_deg(quat_roll(a.state.attitude)), vec3_norm(a.state.velocity), vs, cruise, lt, power, 3.7 * 60 / power);
}
int main(void) {
    const AircraftConfig base = aircraft_50cm_config();
    // the repository's trim speed: neutral glide of the unmodified config (found by scanning V for zero moment)
    double lo = 4.5, hi = 9, g, al, ax, az, qd;
    for (int i = 0; i < 40; ++i) {
        const double V = 0.5 * (lo + hi);
        AircraftConfig c = base;
        glide_trim(&c, V, &g, &al, 0);
        accel(&c, V, g, al, 0, 0, &ax, &az, &qd);
        if (qd > 0) hi = V; else lo = V;
    }
    const double V0 = 0.5 * (lo + hi);
    printf("trim speed of the repository's 50 cm glider: %.3f m/s\n", V0);
    report("50 cm stand-in (4/16 deg)", base, V0, 6.4, 0);
    const double pairs[][2] = {{4, 8}, {3, 3}, {0, 0}};
    for (int i = 0; i < 3; ++i) {
        AircraftConfig c = base;
        c.inner_dihedral = deg_to_rad(pairs[i][0]); c.outer_dihedral = deg_to_rad(pairs[i][1]);
        char name[64];
        snprintf(name, sizeof name, "50 cm planform, dihedral %g/%g", pairs[i][0], pairs[i][1]);
        report(name, c, V0, 6.4, 0);
        snprintf(name, sizeof name, "  same, re-trimmed");
        report(name, c, V0, 6.4, 1);
    }
    // Ranger-like: span 0.60, chord 0.09, 85 g, tail volumes of the 50 cm glider on a 0.28 m arm, inertia scaled with m b^2
    AircraftConfig r = base;
    r.mass = 0.085; r.span = 0.60; r.chord = 0.09; r.tail_arm = 0.28;
    const double ms = r.mass / base.mass, bs = r.span / base.span;
    r.horizontal_tail_area = base.horizontal_tail_area * base.tail_arm / (base.span * base.chord * base.chord) * (r.span * r.chord * r.chord) / r.tail_arm;
    r.vertical_tail_area = base.vertical_tail_area * base.tail_arm / (base.span * base.chord * base.span) * (r.span * r.chord * r.span) / r.tail_arm;
    r.inertia = vec3(base.inertia.x * ms * bs * bs, base.inertia.y * ms * (r.tail_arm / base.tail_arm) * (r.tail_arm / base.tail_arm), 0);
    r.inertia.z = base.inertia.z * (r.inertia.x + r.inertia.y) / (base.inertia.x + base.inertia.y);
    r.propeller_diameter = 0.065;
    printf("Ranger-like: S_h %.5f m2, S_v %.5f m2, inertia %.6f %.6f %.6f\n", r.horizontal_tail_area, r.vertical_tail_area, r.inertia.x, r.inertia.y, r.inertia.z);
    const double d[][2] = {{4, 16}, {5, 5}, {3, 3}, {1, 1}};
    for (int i = 0; i < 4; ++i) {
        AircraftConfig c = r;
        c.inner_dihedral = deg_to_rad(d[i][0]); c.outer_dihedral = deg_to_rad(d[i][1]);
        char name[64];
        snprintf(name, sizeof name, "Ranger-like, dihedral %g/%g", d[i][0], d[i][1]);
        report(name, c, V0, 6.4, 1);
    }
    return 0;
}
