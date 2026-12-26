// p13: how far the estimated parameters of AircraftConfig move the headline numbers. Uses the
// model as it stands (textual copy); only the configuration changes. The ranges are the ones the
// repository itself gives (sizing/sizing.py: profile drag 0.022..0.035, parasite 0.012..0.020 S,
// battery-to-thrust efficiency 0.30..0.45) or a plain +-x% where it gives none.
#include "trimlib.h"

static void row(const char *label, const AircraftConfig *cfg, double Vg, double Vc) {
    Aircraft a;
    aircraft_init(&a, cfg);
    Trim g = {.V = Vg, .alpha = rad(3), .theta = rad(-5)};
    const Trim t0 = trim_solve(&a, g, 0);
    const Controls n = {0};
    const Derivs d = derivs_at(&a, t0.V, t0.alpha, n);
    double vmin = t0.V;
    Trim t = t0;
    for (int i = 1; i <= 100; ++i) {
        t.elevator = rad(i * 0.1);
        const Trim nx = trim_solve(&a, t, 0);
        if (!nx.ok || fabs(nx.alpha - t.alpha) > rad(2)) break;
        t = nx;
        vmin = fmin(vmin, t.V);
    }
    Trim gl = {.V = Vc, .alpha = rad(2), .throttle = 0.4};
    const Trim lv = trim_solve(&a, gl, 1);
    Trim gc = t0;
    for (int j = 1; j <= 20; ++j) {
        gc.throttle = j * 0.05;
        const Trim s = trim_solve(&a, gc, 0);
        if (s.ok) gc = s;
    }
    printf("  %-34s trim V %6.3f  sink %6.3f  L/D %5.2f  Vmin %5.3f  SM %6.4f  level thr %.3f  level P %6.2f W  climb %5.2f m/s\n", label, t0.V,
           t0.V * sin(t0.alpha - t0.theta), d.CL / d.CD, vmin, -d.Cma / d.CLa, lv.throttle, aircraft_power(cfg, lv.throttle, Vc), gc.V * sin(gc.theta - gc.alpha));
}

static void block(const char *name, AircraftConfig base, double Vg, double Vc) {
    printf("%s\n", name);
    row("as it stands", &base, Vg, Vc);
    AircraftConfig c;
    const double S = base.span * base.chord;
#define CASE(label, stmt) c = base; stmt; row(label, &c, Vg, Vc)
    CASE("wing profile drag 0.022", c.wing_profile_drag = 0.022);
    CASE("wing profile drag 0.035", c.wing_profile_drag = 0.035);
    CASE("body drag area 0.012 S", c.body_drag_area = 0.012 * S);
    CASE("body drag area 0.020 S", c.body_drag_area = 0.020 * S);
    CASE("max_lift -15%", c.max_lift *= 0.85);
    CASE("max_lift +15%", c.max_lift *= 1.15);
    CASE("CG 5% chord forward", c.wing_ahead_of_cg -= 0.05 * base.chord);
    CASE("CG 5% chord aft", c.wing_ahead_of_cg += 0.05 * base.chord);
    CASE("tail incidence -0.5 deg", c.tail_incidence -= rad(0.5));
    CASE("tail incidence +0.5 deg", c.tail_incidence += rad(0.5));
    CASE("tail area -20%", c.horizontal_tail_area *= 0.8);
    CASE("mass +10%", c.mass *= 1.1);
    CASE("static thrust -20%", c.static_thrust *= 0.8);
    CASE("static thrust +20%", c.static_thrust *= 1.2);
    CASE("zero-thrust speed +35%", c.zero_thrust_speed *= 1.35);
    CASE("drive efficiency x 0.70", c.drive_efficiency *= 0.70);
}

int main(void) {
    block("50 cm glider (cruise 6.4 m/s)", aircraft_50cm_config(), 6, 6.4);
    block("EasyStar 3 (cruise 8.4 m/s)", aircraft_easystar_config(), 8, 8.4);
    return 0;
}
