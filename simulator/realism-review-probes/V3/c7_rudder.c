// Verifier 3, claim 7: steady state after 60 s (and 120 s) of fixed rudder, stock library, calm air.
#include <stdio.h>
#include <math.h>
#include "sim/aircraft.h"
int main(void) {
    for (int k = 0; k < 2; ++k) {
        const AircraftConfig c = k ? aircraft_easystar_config() : aircraft_50cm_config();
        const double angles[] = {0.25, 0.5, 1, 1.5, 2, 2.5, 3, 3.5, 4, 5, 6};
        printf("%s\n  rudder  bank60   V60   sink60 | bank120  V120  sink120 | max bank, max V in 120 s\n", k ? "EasyStar" : "50 cm");
        for (unsigned i = 0; i < sizeof angles / sizeof *angles; ++i) {
            Aircraft a;
            aircraft_init(&a, &c);
            a.state.position = vec3(0, 0, -5000);
            a.state.velocity = vec3(k ? 8.0 : 6.0, 0, 0);   // as aircraft_test: launched level at 6 (8) m/s
            Controls u = {0};
            u.rudder = deg_to_rad(angles[i]);
            double b60 = 0, v60 = 0, s60 = 0, bmax = 0, vmax = 0;
            for (long n = 1; n <= 120000; ++n) {
                aircraft_step(&a, &u, vec3(0, 0, 0), 0.001);
                const double b = rad_to_deg(quat_roll(a.state.attitude)), v = vec3_norm(a.state.velocity);
                if (fabs(b) > bmax) bmax = fabs(b);
                if (v > vmax) vmax = v;
                if (n == 60000) b60 = b, v60 = v, s60 = a.state.velocity.z;
            }
            printf("  %5.2f  %6.1f  %5.2f  %5.2f  | %6.1f  %5.2f  %5.2f  | %6.1f %6.2f\n", angles[i], b60, v60, s60, rad_to_deg(quat_roll(a.state.attitude)),
                   vec3_norm(a.state.velocity), a.state.velocity.z, bmax, vmax);
        }
    }
    return 0;
}
