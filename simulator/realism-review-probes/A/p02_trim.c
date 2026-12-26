// p02: trim, performance and derivatives of the model as it stands (or of a variant with -DVARIANT).
#include "trimlib.h"

static void report(const char *name, const AircraftConfig *cfg, double Vguess, double Vcruise) {
    Aircraft a;
    aircraft_init(&a, cfg);
    const double W = cfg->mass * SIM_GRAVITY, S = wing_area(cfg), c = cfg->chord, b = cfg->span;
    printf("\n================ %s ================\n", name);
    printf("W = %.4f N, S = %.5f m2, W/S = %.2f N/m2, AR = %.3f\n", W, S, W / S, b / c);

    // 1. Neutral glide, static solve against time integration.
    Trim g = {.V = Vguess, .alpha = rad(3), .theta = rad(-5)};
    Trim t0 = trim_solve(&a, g, 0);
    const AircraftState s0 = state_ab(t0.V, t0.alpha, 0);
    const Controls neutral = {0};
    const Coef k0 = coef_of(&a, &s0, &neutral);
    const double gamma0 = t0.alpha - t0.theta;  // descent angle, positive down
    printf("neutral glide (static solve, ok=%d): V = %.4f m/s, alpha_body = %.3f deg, CL = %.4f, CD = %.4f, L/D = %.3f, sink = %.4f m/s, Re_wing = %.0f\n",
           t0.ok, t0.V, deg(t0.alpha), k0.CL, k0.CD, k0.CL / k0.CD, t0.V * sin(gamma0),
           SIM_AIR_DENSITY * t0.V * c / SIM_AIR_VISCOSITY);
    const Aircraft sim = fly_fixed(cfg, neutral, Vguess, 0, 120, 0.001);
    printf("neutral glide (120 s simulation, dt 1 ms): V = %.4f m/s, sink = %.4f m/s, glide ratio = %.3f\n",
           vec3_norm(sim.state.velocity), sim.state.velocity.z,
           hypot(sim.state.velocity.x, sim.state.velocity.y) / sim.state.velocity.z);

    // 2. Derivatives at the neutral trim.
    const Derivs d = derivs_at(&a, t0.V, t0.alpha, neutral);
    printf("derivatives at the neutral trim (per rad; rates per pb/2V, qc/2V, rb/2V):\n");
    printf("  CLa = %.4f  Cma = %.4f  static margin -dCm/dCL = %.4f c  -> neutral point %.4f c behind the wing quarter chord, CG %.4f c behind it\n",
           d.CLa, d.Cma, -d.Cma / d.CLa, cfg->wing_ahead_of_cg / c - d.Cma / d.CLa, cfg->wing_ahead_of_cg / c);
    printf("  Cmq = %.3f  CLq = %.3f  Cmde = %.4f /rad (%.5f /deg)  CLde = %.4f\n", d.Cmq, d.CLq, d.Cmde, d.Cmde * SIM_PI / 180, d.CLde);
    printf("  CYb = %.4f  Clb = %.4f  Cnb = %.4f\n", d.CYb, d.Clb, d.Cnb);
    printf("  Clp = %.4f  Cnp = %.4f  Clr = %.4f  Cnr = %.4f  CYp = %.4f  CYr = %.4f\n", d.Clp, d.Cnp, d.Clr, d.Cnr, d.CYp, d.CYr);
    printf("  Cndr = %.4f  Cldr = %.4f  CYdr = %.4f  Clda = %.4f  Cnda = %.4f\n", d.Cndr, d.Cldr, d.CYdr, d.Clda, d.Cnda);
    printf("  spiral criterion Clb*Cnr - Cnb*Clr = %.5f (positive = stable)\n", d.Clb * d.Cnr - d.Cnb * d.Clr);

    // 3. Glide trim against elevator (continuation in both directions).
    printf("glide trim against elevator (throttle 0):\n  elev_deg    V     alpha   CL      L/D    sink    dV/delev\n");
    double best_ld = 0, best_ld_v = 0, min_sink = 1e9, min_sink_v = 0, slowest = 1e9, slowest_e = 0;
    for (int dir = -1; dir <= 1; dir += 2) {
        Trim t = t0;
        double lastV = t0.V;
        for (int i = (dir > 0 ? 0 : 1); i <= 100; ++i) {
            t.elevator = rad(dir * i * 0.25);
            const Trim n = trim_solve(&a, t, 0);
            if (!n.ok || n.V < 0.5 || fabs(n.alpha - t.alpha) > rad(4)) {
                printf("  %+6.2f   (no attached-flow trim continues from here: ok=%d, V=%.2f, alpha=%.2f)\n", dir * i * 0.25, n.ok, n.V, deg(n.alpha));
                break;
            }
            t = n;
            const AircraftState s = state_ab(t.V, t.alpha, 0);
            const Controls ce = {.elevator = t.elevator};
            const Coef k = coef_of(&a, &s, &ce);
            const double sink = t.V * sin(t.alpha - t.theta);
            if (k.CL / k.CD > best_ld) best_ld = k.CL / k.CD, best_ld_v = t.V;
            if (sink < min_sink) min_sink = sink, min_sink_v = t.V;
            if (t.V < slowest) slowest = t.V, slowest_e = dir * i * 0.25;
            if (i % 4 == 0 || (dir > 0 && i % 2 == 0 && i < 20))
                printf("  %+6.2f  %6.3f  %6.2f  %6.4f  %6.3f  %6.4f  %+7.3f\n", dir * i * 0.25, t.V, deg(t.alpha), k.CL, k.CL / k.CD, sink,
                       i ? (t.V - lastV) / (dir * 0.25) : 0.0);
            lastV = t.V;
        }
    }
    printf("  best glide %.3f at %.3f m/s; minimum sink %.4f m/s at %.3f m/s; slowest attached trim %.3f m/s at elevator %+.2f deg\n",
           best_ld, best_ld_v, min_sink, min_sink_v, slowest, slowest_e);

    // 4. Level flight against speed.
    printf("level flight: V, alpha, elevator, throttle, thrust, electrical power (incl. avionics), T*V/(P - avionics)\n");
    for (double V = 0.9 * Vcruise - 0.6; V <= 1.7 * Vcruise; V += (fabs(V - Vcruise) < 1e-9 ? 0.2 * Vcruise : 0.1 * Vcruise)) {
        for (int pass = 0; pass < 2; ++pass) {
            const double Vv = pass == 0 ? V : Vcruise;
            if (pass == 1 && !(V < Vcruise && V + 0.1 * Vcruise > Vcruise)) continue;
            Trim gl = {.V = Vv, .alpha = rad(2), .elevator = 0, .throttle = 0.3};
            const Trim l = trim_solve(&a, gl, 1);
            const double T = thrust(cfg, l.throttle, Vv), P = aircraft_power(cfg, l.throttle, Vv);
            printf("  V=%6.3f ok=%d alpha=%6.2f elev=%+6.2f thr=%.4f T=%.4f N  P=%.3f W  eta=%.3f\n", Vv, l.ok, deg(l.alpha), deg(l.elevator),
                   l.throttle, T, P, T * Vv / (P - cfg->avionics_power));
        }
    }

    // 5. Climb at fixed (neutral) elevator against throttle.
    printf("climb with neutral elevator: throttle, V, climb rate, pitch, power\n");
    Trim tc = t0;
    for (int i = 0; i <= 10; ++i) {
        tc.throttle = i * 0.1;
        const Trim n = trim_solve(&a, tc, 0);
        if (!n.ok) {
            printf("  thr=%.1f no trim\n", tc.throttle);
            continue;
        }
        tc = n;
        printf("  thr=%.1f  V=%6.3f  climb=%+6.3f m/s  pitch=%+6.2f deg  alpha=%5.2f  P=%.2f W\n", tc.throttle, tc.V, tc.V * sin(tc.theta - tc.alpha),
               deg(tc.theta), deg(tc.alpha), aircraft_power(cfg, tc.throttle, tc.V));
    }
    const Controls full = {.throttle = 1};
    const Aircraft cl = fly_fixed(cfg, full, Vguess, 0, 60, 0.001);
    printf("  60 s simulation at full throttle: V = %.3f, climb = %.3f m/s\n", vec3_norm(cl.state.velocity), -cl.state.velocity.z);
}

int main(void) {
    const AircraftConfig c50 = aircraft_50cm_config(), ces = aircraft_easystar_config();
    report("50 cm glider", &c50, 6.0, 6.4);
    report("EasyStar 3", &ces, 8.0, 8.4);
    return 0;
}
