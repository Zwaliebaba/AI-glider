// Full-throttle "climb" of both airframes as aircraft_test flies it: time history.
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "sim/aircraft.h"
int main(int argc, char **argv) {
    const int es = argc > 1 && strcmp(argv[1], "es") == 0;
    const double throttle = argc > 2 ? atof(argv[2]) : 1.0;
    const AircraftConfig config = es ? aircraft_easystar_config() : aircraft_50cm_config();
    Aircraft a;
    aircraft_init(&a, &config);
    a.state.velocity = vec3(es ? 8 : 6, 0, 0);
    const Controls full = {.throttle = throttle};
    printf("t_s height_m climb_mps airspeed pitch_deg\n");
    double lo = 1e9, hi = -1e9, vlo = 1e9, vhi = -1e9, plo = 1e9, phi = -1e9;
    for (int i = 0; i <= 20000; ++i) {
        const AircraftState *s = &a.state;
        if (i % 1000 == 0) printf("%4.0f %8.2f %7.2f %7.2f %7.1f\n", i * 0.002, -s->position.z, -s->velocity.z, vec3_norm(s->velocity), rad_to_deg(quat_pitch(s->attitude)));
        if (i >= 10000) {
            const double c = -s->velocity.z, v = vec3_norm(s->velocity), p = rad_to_deg(quat_pitch(s->attitude));
            if (c < lo) lo = c; if (c > hi) hi = c; if (v < vlo) vlo = v; if (v > vhi) vhi = v; if (p < plo) plo = p; if (p > phi) phi = p;
        }
        aircraft_step(&a, &full, vec3(0, 0, 0), 0.002);
    }
    printf("20..40 s: climb %.2f..%.2f m/s, airspeed %.2f..%.2f m/s, pitch %.1f..%.1f deg, mean climb %.2f\n", lo, hi, vlo, vhi, plo, phi, 0.0);
    return 0;
}
