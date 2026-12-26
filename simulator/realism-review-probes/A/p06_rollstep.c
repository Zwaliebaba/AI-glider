// p06: EasyStar response to an aileron step from trimmed level flight (elevator and throttle of
// the trim held, rudder neutral). Bank angle after 0.25, 0.5 and 1.0 s and roll rate after 0.1 s.
#include "trimlib.h"
static void run(const AircraftConfig *cfg, double V) {
    Aircraft a0;
    aircraft_init(&a0, cfg);
    Trim g = {.V = V, .alpha = rad(2), .throttle = 0.2};
    const Trim t = trim_solve(&a0, g, 1);
    printf("\nV = %.1f m/s (CL %.3f, %.2f x the 6.55 m/s stall speed)\n  da_deg stick  p(0.1s) deg/s  bank(0.25s)  bank(0.5s)  bank(1.0s)  bank(1s)/da\n", V,
           2 * cfg->mass * SIM_GRAVITY / (SIM_AIR_DENSITY * V * V * wing_area(cfg)), V / 6.551);
    for (int d = 0; d <= 25; d += (d < 10 ? 5 : d < 16 ? 2 : 3)) {
        if (d == 0) continue;
        Aircraft a = a0;
        a.state = state_ab(V, t.alpha, 0);
        a.state.attitude = quat_from_euler(0, t.alpha, 0);
        a.state.velocity = vec3(V, 0, 0);
        const Controls c = {.elevator = t.elevator, .throttle = t.throttle, .aileron = rad(d)};
        double p01 = 0, b025 = 0, b05 = 0, b1 = 0;
        for (int i = 1; i <= 1000; ++i) {
            aircraft_step(&a, &c, vec3(0, 0, 0), 0.001);
            if (i == 100) p01 = deg(a.state.rates.x);
            if (i == 250) b025 = deg(quat_roll(a.state.attitude));
            if (i == 500) b05 = deg(quat_roll(a.state.attitude));
            if (i == 1000) b1 = deg(quat_roll(a.state.attitude));
        }
        printf("  %5d  %4.2f   %9.2f    %9.2f   %9.2f   %9.2f    %7.3f\n", d, d / 25.0, p01, b025, b05, b1, b1 / d);
    }
}
int main(void) {
    const AircraftConfig ces = aircraft_easystar_config();
    run(&ces, 8.4);
    run(&ces, 7.0);
    run(&ces, 7.5);
    run(&ces, 12.0);
    return 0;
}
