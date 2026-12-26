// Verifier 3, claim 1: held stall from an exactly level start; which wing drops, per step size.
#include <stdio.h>
#include <stdlib.h>
#include "sim/aircraft.h"
int main(int argc, char **argv) {
    const double elev_deg = argc > 1 ? atof(argv[1]) : 10.0;
    const double steps[] = {0.004, 0.002, 0.001, 0.0005, 0.00025, 0.000125};
    for (int a = 0; a < 2; ++a) {
        for (unsigned k = 0; k < sizeof steps / sizeof *steps; ++k) {
            const AircraftConfig c = a ? aircraft_easystar_config() : aircraft_50cm_config();
            Aircraft ac;
            aircraft_init(&ac, &c);
            ac.state.position = vec3(0, 0, -100);
            ac.state.velocity = vec3(a ? 8.0 : 5.9, 0, 0.0);
            Controls u = {0};
            u.elevator = deg_to_rad(elev_deg);
            const double dt = steps[k];
            const long n = (long)(4.0 / dt + 0.5);
            double first = 0; double tfirst = -1;
            for (long i = 0; i < n; ++i) {
                aircraft_step(&ac, &u, vec3(0, 0, 0), dt);
                const double b = rad_to_deg(quat_roll(ac.state.attitude));
                if (tfirst < 0 && (b > 1 || b < -1)) { tfirst = (i + 1) * dt; first = b; }
            }
            printf("%s elevator %+.0f deg dt %.6f s: bank at 4 s = %+9.3f deg, yaw %+8.2f, first |bank|>1 deg at t=%.2f s (%+.1f)\n", a ? "EasyStar" : "50cm", elev_deg, dt,
                   rad_to_deg(quat_roll(ac.state.attitude)), rad_to_deg(quat_yaw(ac.state.attitude)), tfirst, first);
        }
    }
    return 0;
}
