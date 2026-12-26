// Probe E1: convergence of aircraft_step (classic RK4) against step size.
// Build (from the repository root):
//   gcc -std=c17 -O2 -Isim/include $WORK/E/conv.c $WORK/build/sim/libglider_sim.a -lm -o $WORK/E/conv
// Scenarios, for both airframes:
//   glide  : trim speed, 15 deg of bank, neutral controls (the repository's own step-size test)
//   spiral : 5 deg of rudder held, the spiral dive of decision D1
//   stall  : elevator held at +12 deg from trim speed, so the wing goes through the stall repeatedly
//   throw  : 7.5 m/s along the body axis at 3 deg nose up, neutral controls (state at release of the hand launch)
// Reference: dt = 1/64 ms. Error = |position difference| at time T, also airspeed and attitude angle.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "sim/aircraft.h"

typedef struct { const char *name; double speed, bank_deg, pitch_deg; Controls c; double T; } Scenario;

static Aircraft run(AircraftConfig cfg, const Scenario *s, double dt) {
    Aircraft a;
    aircraft_init(&a, &cfg);
    a.state.attitude = quat_from_euler(deg_to_rad(s->bank_deg), deg_to_rad(s->pitch_deg), 0);
    a.state.velocity = quat_rotate(a.state.attitude, vec3(s->speed, 0, 0));
    if (s->pitch_deg == 0) a.state.velocity = vec3(s->speed, 0, 0);  // as aircraft_test does
    const long n = lround(s->T / dt);
    const Vec3 calm = {0, 0, 0};
    for (long i = 0; i < n; ++i) aircraft_step(&a, &s->c, calm, dt);
    return a;
}

static double angle_between(Quat a, Quat b) {
    double d = fabs(a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z);
    if (d > 1) d = 1;
    return 2 * acos(d);
}

int main(void) {
    const struct { const char *name; AircraftConfig cfg; double trim; } frames[] = {
        {"50cm", aircraft_50cm_config(), 6.0}, {"EasyStar", aircraft_easystar_config(), 8.0}};
    const double steps_ms[] = {32, 16, 8, 4, 2, 1, 0.5, 0.25, 0.125};
    for (int f = 0; f < 2; ++f) {
        const Scenario scenarios[] = {
            {"glide", frames[f].trim, 15, 0, {0}, 20},
            {"spiral", frames[f].trim, 0, 0, {.rudder = deg_to_rad(5)}, 20},
            {"stall", frames[f].trim, 0, 0, {.elevator = deg_to_rad(12)}, 4},
            {"stall", frames[f].trim, 0, 0, {.elevator = deg_to_rad(12)}, 10},
            {"throw", 7.5, 0, 3, {0}, 5},
        };
        for (size_t k = 0; k < sizeof scenarios / sizeof scenarios[0]; ++k) {
            const Scenario *s = &scenarios[k];
            const Aircraft ref = run(frames[f].cfg, s, 1.0 / 64000);
            const double vref = vec3_norm(ref.state.velocity);
            printf("%s %s T=%.0fs  reference: pos (%.6f %.6f %.6f) speed %.6f bank %.4f pitch %.4f deg\n",
                   frames[f].name, s->name, s->T, ref.state.position.x, ref.state.position.y, ref.state.position.z,
                   vref, rad_to_deg(quat_roll(ref.state.attitude)), rad_to_deg(quat_pitch(ref.state.attitude)));
            printf("    dt_ms   pos_err_m   speed_err   att_err_deg   order(pos)\n");
            double previous = 0;
            for (size_t i = 0; i < sizeof steps_ms / sizeof steps_ms[0]; ++i) {
                const Aircraft a = run(frames[f].cfg, s, steps_ms[i] / 1000);
                const double e = vec3_norm(vec3_sub(a.state.position, ref.state.position));
                const double ev = fabs(vec3_norm(a.state.velocity) - vref);
                const double ea = rad_to_deg(angle_between(a.state.attitude, ref.state.attitude));
                printf("  %7.3f  %10.3e  %10.3e  %10.3e   %s%.2f\n", steps_ms[i], e, ev, ea,
                       previous > 0 && e > 0 ? "" : "-", previous > 0 && e > 0 ? log2(previous / e) : 0.0);
                previous = e;
            }
        }
    }
    return 0;
}
