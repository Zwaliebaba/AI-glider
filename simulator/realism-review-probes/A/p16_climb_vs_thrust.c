// p16: full-throttle climb of the 50 cm glider (hands-off trim, model as it stands) against the
// static thrust that 11.1 W (3 A from one cell) can give through a 65 mm propeller (p15).
#include "trimlib.h"
int main(void) {
    const double T0[] = {0.75, 0.613, 0.543, 0.448};
    for (int i = 0; i < 4; ++i) {
        AircraftConfig c = aircraft_50cm_config();
        c.static_thrust = T0[i];
        Aircraft a;
        aircraft_init(&a, &c);
        Trim g = {.V = 6, .alpha = rad(3), .theta = rad(-5)};
        Trim t = trim_solve(&a, g, 0);
        for (int j = 1; j <= 20; ++j) {
            t.throttle = j * 0.05;
            const Trim s = trim_solve(&a, t, 0);
            if (s.ok) t = s;
        }
        Trim gl = {.V = 6.4, .alpha = rad(2), .throttle = 0.4};
        const Trim lv = trim_solve(&a, gl, 1);
        printf("static thrust %.3f N: full-throttle climb %.2f m/s at V %.2f m/s, pitch %.1f deg; level throttle at 6.4 m/s %.3f\n", T0[i], t.V * sin(t.theta - t.alpha), t.V,
               deg(t.theta), lv.throttle);
    }
    return 0;
}
