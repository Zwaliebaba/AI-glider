// D1: bank, airspeed and sink against a fixed rudder angle, both airframes, motor off, calm air.
// Flown as aircraft_test flies fixed_rudder_failsafe: level launch at 6 (8) m/s, 60 s, step 2 ms.
// Also 180 s, because "settles" and "slowly diverges" look the same after 60 s.
#include <stdio.h>
#include "sim/aircraft.h"
int main(void) {
    for (int es = 0; es < 2; ++es) {
        const AircraftConfig config = es ? aircraft_easystar_config() : aircraft_50cm_config();
        printf("%s\n rudder deg | 60 s: bank deg, airspeed m/s, sink m/s | 180 s: bank deg, airspeed m/s, sink m/s | largest airspeed, bank in 180 s\n", es ? "EasyStar 3" : "50 cm glider");
        for (double rudder = 0.5; rudder <= 6.01; rudder += 0.5) {
            Aircraft a;
            aircraft_init(&a, &config);
            a.state.velocity = vec3(es ? 8 : 6, 0, 0);
            const Controls c = {.rudder = deg_to_rad(rudder)};
            double vmax = 0, bmax = 0, b60 = 0, v60 = 0, s60 = 0;
            for (int i = 0; i < 90000; ++i) {
                aircraft_step(&a, &c, vec3(0, 0, 0), 0.002);
                const double v = vec3_norm(a.state.velocity), b = rad_to_deg(quat_roll(a.state.attitude));
                if (v > vmax) vmax = v;
                if (fabs(b) > bmax) bmax = fabs(b);
                if (i == 29999) b60 = b, v60 = v, s60 = a.state.velocity.z;
            }
            printf(" %5.1f | %6.1f %6.2f %6.2f | %6.1f %6.2f %6.2f | %6.2f %6.1f\n", rudder, b60, v60, s60,
                   rad_to_deg(quat_roll(a.state.attitude)), vec3_norm(a.state.velocity), a.state.velocity.z, vmax, bmax);
        }
    }
    return 0;
}
