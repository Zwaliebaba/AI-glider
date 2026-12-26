// p05: control power against deflection. Rolling moment and steady roll rate against aileron,
// pitching moment against elevator, yawing moment against rudder. Level-flight trim alpha at
// each speed (elevator and throttle of that trim held).
#include "trimlib.h"

static double steady_roll_rate(const Aircraft *a, double V, double alpha, Controls c) {
    // Roll rate p at which the rolling moment vanishes (bisection on p, body x axis).
    double lo = -30, hi = 30;
    for (int i = 0; i < 80; ++i) {
        const double mid = 0.5 * (lo + hi);
        AircraftState s = state_ab(V, alpha, 0);
        s.rates.x = mid;
        const Coef k = coef_of(a, &s, &c);
        if (k.Cl > 0) lo = mid;
        else hi = mid;
    }
    return 0.5 * (lo + hi);
}

static void ailerons(const AircraftConfig *cfg, double V) {
    Aircraft a;
    aircraft_init(&a, cfg);
    Trim g = {.V = V, .alpha = rad(2), .throttle = 0.2};
    const Trim t = trim_solve(&a, g, 1);
    const AircraftState s = state_ab(V, t.alpha, 0);
    printf("\nEasyStar aileron at V = %.1f m/s (level trim: alpha_body %.2f deg, CL %.3f, elevator %.2f deg, throttle %.3f)\n", V, deg(t.alpha),
           2 * cfg->mass * SIM_GRAVITY / (SIM_AIR_DENSITY * V * V * wing_area(cfg)), deg(t.elevator), t.throttle);
    printf("  da_deg   stick    Cl        Cn      Cl/Cl_lin  p_ss deg/s  p_ss/da (1/s)\n");
    Controls c0 = {.elevator = t.elevator, .throttle = t.throttle};
    Controls c1 = c0;
    c1.aileron = rad(1);
    const double per_deg = coef_of(&a, &s, &c1).Cl;
    double peak = 0, peak_at = 0, peak_p = 0, peak_p_at = 0;
    for (int i = 0; i <= 50; ++i) {
        Controls c = c0;
        c.aileron = rad(i * 0.5);
        const Coef k = coef_of(&a, &s, &c);
        const double p = steady_roll_rate(&a, V, t.alpha, c);
        if (k.Cl > peak) peak = k.Cl, peak_at = i * 0.5;
        if (p > peak_p) peak_p = p, peak_p_at = i * 0.5;
        if (i % 4 == 0 || (i >= 12 && i <= 28 && i % 2 == 0))
            printf("  %5.1f   %5.2f  %8.5f %8.5f   %6.3f    %8.2f   %7.3f\n", i * 0.5, i * 0.5 / 25, k.Cl, k.Cn, i ? k.Cl / (per_deg * i * 0.5) : 1.0, deg(p),
                   i ? p / rad(i * 0.5) : 0.0);
    }
    printf("  static rolling moment peaks at %.1f deg (Cl = %.5f); steady roll rate peaks at %.1f deg (%.1f deg/s)\n", peak_at, peak, peak_p_at,
           deg(peak_p));
}

static void elevators(const char *name, const AircraftConfig *cfg, double V) {
    Aircraft a;
    aircraft_init(&a, cfg);
    Trim g = {.V = V, .alpha = rad(2), .throttle = 0.2};
    const Trim t = trim_solve(&a, g, 1);
    printf("\n%s elevator at V = %.1f m/s, alpha_body = %.2f deg (level trim) and at two other alphas: Cm about the CG\n", name, V, deg(t.alpha));
    printf("  de_deg   Cm(trim alpha)  Cm(alpha+4)  Cm(alpha-4)   tail-lift-direction check: dCm/dde local (per deg, trim alpha)\n");
    double last = 0;
    for (int i = -25; i <= 25; ++i) {
        double cm[3];
        for (int j = 0; j < 3; ++j) {
            const AircraftState s = state_ab(V, t.alpha + rad(j == 0 ? 0 : j == 1 ? 4 : -4), 0);
            const Controls c = {.elevator = rad(i), .throttle = t.throttle};
            cm[j] = coef_of(&a, &s, &c).Cm;
        }
        if (i % 5 == 0 || abs(i) > 9) printf("  %+5d   %9.4f     %9.4f    %9.4f     %+8.5f\n", i, cm[0], cm[1], cm[2], i > -25 ? cm[0] - last : 0.0);
        last = cm[0];
    }
}

static void rudders(const char *name, const AircraftConfig *cfg, double V) {
    Aircraft a;
    aircraft_init(&a, cfg);
    Trim g = {.V = V, .alpha = rad(2), .throttle = 0.2};
    const Trim t = trim_solve(&a, g, 1);
    printf("\n%s rudder at V = %.1f m/s: Cn at sideslip 0, +5, +10, -10 deg (positive sideslip = wind from the right)\n", name, V);
    printf("  dr_deg   Cn(b=0)   Cn(b=5)   Cn(b=10)  Cn(b=-10)\n");
    for (int i = -25; i <= 25; i += 5) {
        double cn[4];
        const double betas[4] = {0, 5, 10, -10};
        for (int j = 0; j < 4; ++j) {
            const AircraftState s = state_ab(V, t.alpha, rad(betas[j]));
            const Controls c = {.elevator = t.elevator, .rudder = rad(i), .throttle = t.throttle};
            cn[j] = coef_of(&a, &s, &c).Cn;
        }
        printf("  %+5d  %8.5f  %8.5f  %8.5f  %8.5f\n", i, cn[0], cn[1], cn[2], cn[3]);
    }
}

int main(void) {
    const AircraftConfig c50 = aircraft_50cm_config(), ces = aircraft_easystar_config();
    ailerons(&ces, 8.4);
    ailerons(&ces, 7.0);
    ailerons(&ces, 12.0);
    elevators("50 cm", &c50, 6.4);
    elevators("EasyStar", &ces, 8.4);
    rudders("50 cm", &c50, 6.4);
    rudders("EasyStar", &ces, 8.4);
    return 0;
}
