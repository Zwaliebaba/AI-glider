// Verifier 3, claim 5: the model's own 1-g stall speed, two independent ways.
// (a) trimmed lift curve from forces: one tiny step gives the acceleration, hence the force and moment.
// (b) slowest steady wings-level glide in a slow elevator ramp.
#include <stdio.h>
#include <math.h>
#include "sim/aircraft.h"

static void forces(const AircraftConfig *c, double V, double alpha, double elev, double *lift, double *drag, double *pitch_acc) {
    Aircraft a;
    aircraft_init(&a, c);
    // level attitude, air comes from ahead and below: body velocity (V cos a, 0, V sin a)
    a.state.velocity = vec3(V * cos(alpha), 0, V * sin(alpha));
    Controls u = {0};
    u.elevator = elev;
    const double dt = 1e-7;
    const Vec3 v0 = a.state.velocity;
    aircraft_step(&a, &u, vec3(0, 0, 0), dt);
    const double ax = (a.state.velocity.x - v0.x) / dt, az = (a.state.velocity.z - v0.z) / dt - SIM_GRAVITY;
    // force in earth = body axes here (attitude identity). Lift is normal to the airflow, drag along it.
    const double fx = c->mass * ax, fz = c->mass * az;
    *drag = -(fx * cos(alpha) + fz * sin(alpha));
    *lift = fx * sin(alpha) - fz * cos(alpha);
    *pitch_acc = a.state.rates.y / dt;
}

int main(void) {
    for (int k = 0; k < 2; ++k) {
        const AircraftConfig c = k ? aircraft_easystar_config() : aircraft_50cm_config();
        const double S = c.span * c.chord, cruise = k ? 8.4 : 6.4;
        const double V = k ? 7.0 : 5.2;
        double best = 0, best_alpha = 0, best_elev = 0, untrimmed = 0;
        for (double ad = 0; ad <= 14; ad += 0.02) {
            const double alpha = deg_to_rad(ad);
            // bisection on elevator for zero pitching acceleration
            double lo = deg_to_rad(-25), hi = deg_to_rad(25), L, D, q;
            forces(&c, V, alpha, lo, &L, &D, &q); const double qlo = q;
            forces(&c, V, alpha, hi, &L, &D, &q); const double qhi = q;
            forces(&c, V, alpha, 0, &L, &D, &q);
            const double cl0 = L / (0.5 * SIM_AIR_DENSITY * V * V * S);
            if (cl0 > untrimmed) untrimmed = cl0;
            if (qlo * qhi > 0) continue;
            for (int i = 0; i < 60; ++i) {
                const double mid = 0.5 * (lo + hi);
                forces(&c, V, alpha, mid, &L, &D, &q);
                if ((q > 0) == (qhi > 0)) hi = mid; else lo = mid;
            }
            const double cl = L / (0.5 * SIM_AIR_DENSITY * V * V * S);
            if (cl > best) { best = cl; best_alpha = ad; best_elev = rad_to_deg(0.5 * (lo + hi)); }
        }
        const double vs = sqrt(2 * c.mass * SIM_GRAVITY / (SIM_AIR_DENSITY * S * best));
        const double vs_section = sqrt(2 * c.mass * SIM_GRAVITY / (SIM_AIR_DENSITY * S * c.max_lift));
        printf("%s: (a) trimmed aircraft C_Lmax = %.4f at body alpha %.2f deg, elevator %+.2f deg (elevator-neutral max %.4f; section max %.2f)\n", k ? "EasyStar" : "50 cm", best, best_alpha, best_elev, untrimmed, c.max_lift);
        printf("     level-flight stall speed = %.3f m/s = %.3f of cruise %.1f (cruise/stall %.3f); from the section value alone %.3f m/s\n", vs, vs / cruise, cruise, cruise / vs, vs_section);

        // (b) slow elevator ramp in a glide, 0.05 deg/s, exactly symmetric start; stop when sink or pitch rate departs
        Aircraft a;
        aircraft_init(&a, &c);
        a.state.position = vec3(0, 0, -3000);
        a.state.velocity = vec3(k ? 8.16 : 5.9, 0, 0.85);
        Controls u = {0};
        double vmin = 1e9, e_at = 0, t_at = 0;
        double vavg = 0; int n = 0;
        for (long i = 0; i < 400000; ++i) {
            const double t = i * 0.001;
            u.elevator = deg_to_rad(t < 20 ? 0 : 0.05 * (t - 20));
            aircraft_step(&a, &u, vec3(0, 0, 0), 0.001);
            // 2 s running mean of airspeed to remove any residual phugoid
            vavg += vec3_norm(a.state.velocity); ++n;
            if (n == 2000) {
                vavg /= n;
                const double bank = fabs(rad_to_deg(quat_roll(a.state.attitude)));
                if (bank > 2 || fabs(a.state.rates.y) > 0.3) { printf("     (b) departure at t=%.0f s, elevator %+.2f deg, bank %.1f deg\n", t, rad_to_deg(u.elevator), bank); break; }
                if (vavg < vmin) { vmin = vavg; e_at = rad_to_deg(u.elevator); t_at = t; }
                vavg = 0; n = 0;
            }
        }
        printf("     (b) slowest steady glide before departure: %.3f m/s at elevator %+.2f deg (t=%.0f s) = %.3f of cruise\n", vmin, e_at, t_at, vmin / cruise);
    }
    return 0;
}
