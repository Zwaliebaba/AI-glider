// p08: one line of key numbers per airframe for the model selected by the KN_* environment
// switches (build with -DVARIANT; no switch set = the model as it stands).
#include "trimlib.h"

static void line(const char *name, const AircraftConfig *cfg, double Vg, double Vcruise) {
    Aircraft a;
    aircraft_init(&a, cfg);
    Trim g = {.V = Vg, .alpha = rad(3), .theta = rad(-5)};
    // Optional retrim: P08_RETRIM=1 finds the elevator that restores the trim speed of the model
    // as it stands (5.9048 and 8.1613 m/s), as a builder would with the tail incidence.
    double trim_elev = 0;
    if (getenv("P08_RETRIM")) {
        const double target = cfg->span < 1 ? 5.9048 : 8.1613;
        double lo = rad(-4), hi = rad(4);
        for (int i = 0; i < 60; ++i) {
            g.elevator = 0.5 * (lo + hi);
            const Trim tt = trim_solve(&a, g, 0);
            if (tt.V > target) lo = g.elevator; else hi = g.elevator;
        }
        trim_elev = 0.5 * (lo + hi);
        g.elevator = trim_elev;
    }
    const Trim t0 = trim_solve(&a, g, 0);
    const Controls n = {.elevator = trim_elev};
    const Derivs d = derivs_at(&a, t0.V, t0.alpha, n);
    const double sink = t0.V * sin(t0.alpha - t0.theta);

    // Slowest steady glide on the attached branch and the elevator it needs; minimum sink.
    double vmin = t0.V, emin = 0, sinkmin = sink;
    Trim t = t0;
    for (int i = 1; i <= 100; ++i) {
        t.elevator = trim_elev + rad(i * 0.1);
        const Trim nx = trim_solve(&a, t, 0);
        if (!nx.ok || fabs(nx.alpha - t.alpha) > rad(2)) break;
        t = nx;
        if (t.V < vmin) vmin = t.V, emin = i * 0.1;
        sinkmin = fmin(sinkmin, t.V * sin(t.alpha - t.theta));
    }
    // Elevator for CL = 0 (vertical dive): bisection on trim CL using mode-2 style solve at fixed V is
    // awkward; use the linear estimate from derivatives instead.
    const double de_per_cl = -(d.Cma / d.CLa) / d.Cmde;  // rad of elevator per unit trim CL

    Trim gl = {.V = Vcruise, .alpha = rad(2), .throttle = 0.4};
    const Trim lv = trim_solve(&a, gl, 1);
    Trim gc = t0;
    gc.throttle = 1;
    Trim cl = trim_solve(&a, gc, 0);
    for (int i = 1; i <= 10 && !cl.ok; ++i) {  // continuation in throttle if the direct solve fails
        gc = t0;
        for (int j = 1; j <= 10; ++j) {
            gc.throttle = j * 0.1;
            gc = trim_solve(&a, gc, 0);
        }
        cl = gc;
    }

    // The two fixed-rudder cases of aircraft_test (60 s from 6 or 8 m/s, dt 2 ms).
    const Controls r1 = {.rudder = rad(1), .elevator = trim_elev}, r5 = {.rudder = rad(5), .elevator = trim_elev};
    const Aircraft f1 = fly_fixed(cfg, r1, Vg, 0, 60, 0.002), f5 = fly_fixed(cfg, r5, Vg, 0, 60, 0.002);
    const Aircraft f1b = fly_fixed(cfg, r1, Vg, 0, 180, 0.002);

    if (trim_elev != 0) printf("  (retrimmed with %+.2f deg of elevator) ", deg(trim_elev));
    printf("%-9s trim V %.3f sink %.3f L/D %.2f | Vmin %.3f (elev %+.1f) sinkmin %.3f | SM %.4f Cmde/deg %.5f dCLtrim/deg_elev %.4f | "
           "Clb %.4f Clp %.4f Clr %.4f Cnb %.4f Cnr %.4f spiral %.5f Clda %.4f | level thr %.3f (elev %+.2f) | full-thr climb %.2f at V %.2f | "
           "1deg rudder 60s: bank %.2f V %.2f; 180s: bank %.2f V %.2f | 5deg rudder 60s: bank %.1f V %.2f\n",
           name, t0.V, sink, d.CL / d.CD, vmin, emin, sinkmin, -d.Cma / d.CLa, d.Cmde * SIM_PI / 180, 1 / deg(de_per_cl), d.Clb, d.Clp, d.Clr,
           d.Cnb, d.Cnr, d.Clb * d.Cnr - d.Cnb * d.Clr, d.Clda, lv.throttle, deg(lv.elevator), cl.V * sin(cl.theta - cl.alpha), cl.V,
           deg(quat_roll(f1.state.attitude)), vec3_norm(f1.state.velocity), deg(quat_roll(f1b.state.attitude)), vec3_norm(f1b.state.velocity),
           deg(quat_roll(f5.state.attitude)), vec3_norm(f5.state.velocity));
}

int main(void) {
    const AircraftConfig c50 = aircraft_50cm_config(), ces = aircraft_easystar_config();
    line("50cm", &c50, 6, 6.4);
    line("EasyStar", &ces, 8, 8.4);
    return 0;
}
