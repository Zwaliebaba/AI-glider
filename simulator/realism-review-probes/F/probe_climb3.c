// Is the full-throttle climb that aircraft_test checks a property of exact left-right symmetry?
// Same launch as the test (level, 8 or 6 m/s, full throttle, 40 s) with a small initial bank.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sim/aircraft.h"
int main(int argc, char **argv) {
    const int es = argc > 1 && strcmp(argv[1], "es") == 0;
    const double throttle = argc > 2 ? atof(argv[2]) : 1.0;
    const AircraftConfig config = es ? aircraft_easystar_config() : aircraft_50cm_config();
    const double banks[] = {0, 1e-9, 1e-3, 0.1, 1, 5};
    printf("%s, throttle %.2f\n initial bank deg | at 40 s: climb m/s, airspeed m/s, pitch deg, bank deg, height m | largest |bank| deg\n", es ? "EasyStar" : "50 cm", throttle);
    for (size_t b = 0; b < sizeof banks / sizeof banks[0]; ++b) {
        Aircraft a;
        aircraft_init(&a, &config);
        a.state.velocity = vec3(es ? 8 : 6, 0, 0);
        a.state.attitude = quat_from_euler(deg_to_rad(banks[b]), 0, 0);
        const Controls full = {.throttle = throttle};
        double worst = 0;
        for (int i = 0; i < 20000; ++i) {
            aircraft_step(&a, &full, vec3(0, 0, 0), 0.002);
            const double bank = fabs(rad_to_deg(quat_roll(a.state.attitude)));
            if (bank > worst) worst = bank;
        }
        const AircraftState *s = &a.state;
        printf(" %10g | %7.2f %7.2f %7.1f %7.1f %8.1f | %7.1f\n", banks[b], -s->velocity.z, vec3_norm(s->velocity),
               rad_to_deg(quat_pitch(s->attitude)), rad_to_deg(quat_roll(s->attitude)), -s->position.z, worst);
    }
    return 0;
}
