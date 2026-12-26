// p19: decision D3 (50 cm tail area 0.0125 m2, "with less, two degrees of elevator led to a dive").
// For each tail area the tail incidence is reset so that the neutral glide stays at 5.905 m/s;
// then: static margin, speed with 2 deg and 3 deg of down elevator, elevator for CL = 0.
// Build with -DVARIANT; KN_DOWNWASH_SCALE etc. select the variant.
#include "trimlib.h"

static double neutral_speed(AircraftConfig c, double inc) {
    c.tail_incidence = inc;
    Aircraft a;
    aircraft_init(&a, &c);
    Trim t = {.V = 6, .alpha = rad(3), .theta = rad(-5)};
    t = trim_solve(&a, t, 0);
    return t.ok ? t.V : 99;
}

int main(void) {
    const double areas[] = {0.0125, 0.0110, 0.0100, 0.0090, 0.0080, 0.0070};
    for (int i = 0; i < 6; ++i) {
        AircraftConfig c = aircraft_50cm_config();
        c.horizontal_tail_area = areas[i];
        double lo = rad(-3), hi = rad(4);  // speed rises with incidence
        for (int k = 0; k < 50; ++k) {
            const double mid = 0.5 * (lo + hi);
            if (neutral_speed(c, mid) > 5.9048) hi = mid; else lo = mid;
        }
        c.tail_incidence = 0.5 * (lo + hi);
        Aircraft a;
        aircraft_init(&a, &c);
        Trim t = {.V = 6, .alpha = rad(3), .theta = rad(-5)};
        t = trim_solve(&a, t, 0);
        const Controls n = {0};
        const Derivs d = derivs_at(&a, t.V, t.alpha, n);
        printf("  tail %.4f m2 (volume %.3f): incidence %+.2f deg, neutral %.3f m/s, static margin %.3f c;", areas[i],
               areas[i] * c.tail_arm / (c.span * c.chord * c.chord), deg(c.tail_incidence), t.V, -d.Cma / d.CLa);
        double v2 = 0, v3 = 0;
        int ok = 1;
        for (int j = 1; j <= 12 && ok; ++j) {
            t.elevator = rad(-0.25 * j);
            const Trim s = trim_solve(&a, t, 0);
            if (!s.ok || s.V > 40) { ok = 0; break; }
            t = s;
            if (j == 8) v2 = t.V;
            if (j == 12) v3 = t.V;
        }
        // simulated: 2 deg down elevator from the neutral glide, speed after 30 s (as aircraft_test does it)
        Aircraft b;
        aircraft_init(&b, &c);
        const Controls e2 = {.elevator = rad(-2)};
        b.state.velocity = vec3(6, 0, 0);
        double vmax = 0;
        for (int k = 0; k < 30000; ++k) {
            aircraft_step(&b, &e2, vec3(0, 0, 0), 0.001);
            vmax = fmax(vmax, vec3_norm(b.state.velocity));
        }
        printf(" -2 deg: %.2f m/s, -3 deg: %.2f m/s; flown 30 s with -2 deg: %.2f m/s at the end, %.2f at most\n", v2, v3, vec3_norm(b.state.velocity), vmax);
    }
    return 0;
}
