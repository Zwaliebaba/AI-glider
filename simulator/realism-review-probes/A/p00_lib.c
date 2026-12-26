// p00: proves that the harness (textual copy of aircraft.c) reproduces the prebuilt library.
// Built twice: once with the copy compiled in (this file includes access.h), and the
// trajectory is compared with one produced by calling the library object from p00_lib.c.
#include <stdio.h>
#include "sim/aircraft.h"

int main(void) {
    const AircraftConfig cfgs[2] = {aircraft_50cm_config(), aircraft_easystar_config()};
    for (int k = 0; k < 2; ++k) {
        Aircraft a;
        aircraft_init(&a, &cfgs[k]);
        a.state.velocity = vec3(7, 0, 0);
        a.state.attitude = quat_from_euler(deg_to_rad(20), 0, 0);
        for (int i = 0; i < 20000; ++i) {
            const Controls c = {.elevator = deg_to_rad(6 * sin(i * 0.004)),
                                .rudder = deg_to_rad(3 * cos(i * 0.003)),
                                .aileron = deg_to_rad(4 * sin(i * 0.002)),
                                .throttle = 0.5 + 0.5 * sin(i * 0.001)};
            aircraft_step(&a, &c, vec3(-1, 0.5, 0.1), 0.001);
        }
        const AircraftState *s = &a.state;
        printf("%d %.17g %.17g %.17g %.17g %.17g %.17g %.17g\n", k, s->position.x, s->position.y,
               s->position.z, s->velocity.x, s->rates.y, s->attitude.w, s->energy_used);
    }
    return 0;
}
