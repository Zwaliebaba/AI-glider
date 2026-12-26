// p18: glide speed against a fixed elevator (stick trim) for the model and its variants
// (build with -DVARIANT; KN_* switches). "10% of trim" in simulator/README.md is 2.5 deg.
#include "trimlib.h"
static void one(const char *name, const AircraftConfig *cfg, double Vg) {
    Aircraft a;
    aircraft_init(&a, cfg);
    Trim t = {.V = Vg, .alpha = rad(3), .theta = rad(-5)};
    t = trim_solve(&a, t, 0);
    printf("  %-8s neutral %.3f m/s;", name, t.V);
    for (int i = 1; i <= 12; ++i) {
        t.elevator = rad(-0.25 * i);
        const Trim s = trim_solve(&a, t, 0);
        if (!s.ok) break;
        t = s;
        if (i % 4 == 0 || i == 10) printf("  %+.1f deg: %.2f m/s (sink %.2f);", -0.25 * i, t.V, t.V * sin(t.alpha - t.theta));
    }
    printf("\n");
}
int main(void) {
    const AircraftConfig c50 = aircraft_50cm_config(), ces = aircraft_easystar_config();
    one("50 cm", &c50, 6);
    one("EasyStar", &ces, 8);
    return 0;
}
