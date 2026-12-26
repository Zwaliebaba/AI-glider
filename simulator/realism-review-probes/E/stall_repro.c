// Probe E3: is the outcome of a stall a property of the equations, or of round-off and step size?
// Holds +12 deg of elevator from trim speed and prints bank and height lost after 4 s,
// for several step sizes and several start banks. Compile aircraft.c itself with different
// compilers and options (see run_stall_repro.sh) to see whether the outcome is reproducible.
#include <math.h>
#include <stdio.h>
#include "sim/aircraft.h"

int main(void) {
    const struct { const char *name; AircraftConfig cfg; double trim; } frames[] = {
        {"50cm", aircraft_50cm_config(), 6.0}, {"EasyStar", aircraft_easystar_config(), 8.0}};
    const double banks[] = {0, 1e-6, 0.1, 2};
    const double steps_ms[] = {2, 1, 0.5, 0.25, 0.125};
    const Vec3 calm = {0, 0, 0};
    for (int f = 0; f < 2; ++f) {
        for (int b = 0; b < 4; ++b) {
            printf("%-8s start bank %g deg:", frames[f].name, banks[b]);
            for (int k = 0; k < 5; ++k) {
                Aircraft a;
                aircraft_init(&a, &frames[f].cfg);
                a.state.velocity = vec3(frames[f].trim, 0, 0);
                a.state.attitude = quat_from_euler(deg_to_rad(banks[b]), 0, 0);
                const Controls c = {.elevator = deg_to_rad(12)};
                const double dt = steps_ms[k] / 1000;
                for (long i = 0; i < lround(4 / dt); ++i) aircraft_step(&a, &c, calm, dt);
                printf("  dt %5.3f ms: bank %+7.2f deg, height lost %6.2f m;", steps_ms[k],
                       rad_to_deg(quat_roll(a.state.attitude)), a.state.position.z);
            }
            printf("\n");
        }
    }
    return 0;
}
