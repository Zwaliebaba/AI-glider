// Prints trajectories of both airframes under varied controls with full precision.
// Built once against the repository library and once against aircraft_F.c; the outputs must be identical.
#include <stdio.h>
#include "sim/aircraft.h"
int main(void) {
    for (int which = 0; which < 2; ++which) {
        const AircraftConfig config = which ? aircraft_easystar_config() : aircraft_50cm_config();
        Aircraft a;
        aircraft_init(&a, &config);
        a.state.velocity = vec3(which ? 8 : 6, 0.3, 0);
        a.state.attitude = quat_from_euler(deg_to_rad(30), deg_to_rad(5), 0);
        for (int i = 0; i < 30000; ++i) {
            const Controls c = {.elevator = deg_to_rad(12 * sin(i * 0.004)), .rudder = deg_to_rad(6 * cos(i * 0.003)),
                                .throttle = 0.5 + 0.5 * sin(i * 0.001), .aileron = deg_to_rad(8 * sin(i * 0.007))};
            aircraft_step(&a, &c, vec3(-2, 1, 0.2 * sin(i * 0.01)), 0.001);
            if (i % 1000 == 999) {
                const AircraftState *s = &a.state;
                printf("%d %d %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g\n", which, i,
                       s->position.x, s->position.y, s->position.z, s->velocity.x, s->velocity.y, s->velocity.z,
                       s->attitude.w, s->attitude.x, s->rates.x, s->rates.y, s->energy_used);
            }
        }
    }
    return 0;
}
