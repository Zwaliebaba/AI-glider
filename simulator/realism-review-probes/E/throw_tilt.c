// Probe E13: is a hands-off throw sensitive to the roll instability beyond the stall (probe E2/E3)?
// The glider is released as Flight::launch does (launch speed along the body axis, nose up, 1.8 m above
// the ground, calm air, neutral surfaces, motor off) but with a small bank or a slower throw.
// Reported: largest bank before the ground, bank, distance and sink at the ground.
// Build: gcc -std=c17 -O2 -Isim/include $WORK/E/throw_tilt.c $WORK/build/sim/libglider_sim.a -lm -o $WORK/E/throw_tilt
#include <math.h>
#include <stdio.h>
#include "sim/aircraft.h"

int main(void) {
    const struct { const char *name; AircraftConfig cfg; } frames[] = {{"50cm", aircraft_50cm_config()}, {"EasyStar", aircraft_easystar_config()}};
    const Vec3 calm = {0, 0, 0};
    const Controls none = {0};
    for (int f = 0; f < 2; ++f) {
        printf("%s: hands-off throw, released 1.8 m up at 3 deg nose up\n", frames[f].name);
        printf("  speed m/s  bank at release deg   largest bank deg   bank at ground deg   distance m   sink at ground m/s   time s\n");
        const double speeds[] = {7.5, 6.75, 6.0};
        const double banks[] = {0, 0.1, 1, 2, 5};
        for (int v = 0; v < 3; ++v) {
            for (int b = 0; b < 5; ++b) {
                Aircraft a;
                aircraft_init(&a, &frames[f].cfg);
                a.state.position = vec3(0, 0, -1.8);
                a.state.attitude = quat_from_euler(deg_to_rad(banks[b]), deg_to_rad(3), 0);
                a.state.velocity = quat_rotate(a.state.attitude, vec3(speeds[v], 0, 0));
                double largest = 0, t = 0;
                while (a.state.position.z < 0 && t < 20) {
                    aircraft_step(&a, &none, calm, 0.001);
                    t += 0.001;
                    const double bank = fabs(rad_to_deg(quat_roll(a.state.attitude)));
                    if (bank > largest) largest = bank;
                }
                printf("  %6.2f       %6.1f               %8.2f           %8.2f          %7.2f       %6.2f            %5.2f\n", speeds[v], banks[b], largest,
                       rad_to_deg(quat_roll(a.state.attitude)), hypot(a.state.position.x, a.state.position.y), a.state.velocity.z, t);
            }
        }
    }
    return 0;
}
