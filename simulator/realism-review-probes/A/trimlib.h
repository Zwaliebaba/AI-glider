// Trim solver and finite-difference derivatives on top of access.h.
#ifndef A_TRIMLIB_H
#define A_TRIMLIB_H
#include "access.h"

typedef struct {
    double V, alpha, theta;  // airspeed m/s, body angle of attack rad, pitch attitude rad
    double elevator, throttle;
    int ok;
} Trim;

// Residual of steady straight symmetric flight: body-axis X and Z force (N) and pitching moment.
static void trim_residual(const Aircraft *a, const Trim *t, double r[3]) {
    const AircraftState s = state_ab(t->V, t->alpha, 0);
    const Controls c = {.elevator = t->elevator, .throttle = t->throttle};
    const Load l = load_of(a, &s, &c, vec3(0, 0, 0));
    const double W = a->config.mass * SIM_GRAVITY;
    r[0] = l.force.x - W * sin(t->theta);
    r[1] = l.force.z + W * cos(t->theta);
    r[2] = l.moment.y;
}

static int solve3(double J[3][3], const double r[3], double dx[3]) {
    double A[3][4];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) A[i][j] = J[i][j];
        A[i][3] = -r[i];
    }
    for (int i = 0; i < 3; ++i) {
        int p = i;
        for (int k = i + 1; k < 3; ++k)
            if (fabs(A[k][i]) > fabs(A[p][i])) p = k;
        if (fabs(A[p][i]) < 1e-14) return 0;
        for (int j = 0; j < 4; ++j) {
            const double tmp = A[i][j];
            A[i][j] = A[p][j];
            A[p][j] = tmp;
        }
        for (int k = 0; k < 3; ++k) {
            if (k == i) continue;
            const double f = A[k][i] / A[i][i];
            for (int j = 0; j < 4; ++j) A[k][j] -= f * A[i][j];
        }
    }
    for (int i = 0; i < 3; ++i) dx[i] = A[i][3] / A[i][i];
    return 1;
}

// mode 0: glide/climb at fixed elevator and throttle; unknowns V, alpha, theta.
// mode 1: level flight (theta = alpha) at fixed V; unknowns alpha, elevator, throttle.
// mode 2: fixed V and fixed throttle; unknowns alpha, theta, elevator.
static Trim trim_solve(const Aircraft *a, Trim guess, int mode) {
    Trim t = guess;
    t.ok = 0;
    for (int it = 0; it < 200; ++it) {
        if (mode == 1) t.theta = t.alpha;
        double r[3], J[3][3];
        trim_residual(a, &t, r);
        const double W = a->config.mass * SIM_GRAVITY;
        if (fabs(r[0]) + fabs(r[1]) < 1e-10 * W && fabs(r[2]) < 1e-10 * W * a->config.chord) {
            t.ok = 1;
            break;
        }
        double *x[3];
        if (mode == 0) x[0] = &t.V, x[1] = &t.alpha, x[2] = &t.theta;
        else if (mode == 1) x[0] = &t.alpha, x[1] = &t.elevator, x[2] = &t.throttle;
        else x[0] = &t.alpha, x[1] = &t.theta, x[2] = &t.elevator;
        for (int j = 0; j < 3; ++j) {
            const double h = 1e-6, keep = *x[j];
            double rp[3], rm[3];
            Trim tp = t, tm = t;
            double *xp = (double *)((char *)&tp + ((char *)x[j] - (char *)&t));
            double *xm = (double *)((char *)&tm + ((char *)x[j] - (char *)&t));
            *xp = keep + h;
            *xm = keep - h;
            if (mode == 1) tp.theta = tp.alpha, tm.theta = tm.alpha;
            trim_residual(a, &tp, rp);
            trim_residual(a, &tm, rm);
            for (int i = 0; i < 3; ++i) J[i][j] = (rp[i] - rm[i]) / (2 * h);
        }
        double dx[3];
        if (!solve3(J, r, dx)) break;
        // Damped Newton step.
        double scale = 1;
        for (int j = 0; j < 3; ++j) {
            const double lim = (x[j] == &t.V) ? 1.0 : 0.05;
            if (fabs(dx[j]) * scale > lim) scale = lim / fabs(dx[j]);
        }
        for (int j = 0; j < 3; ++j) *x[j] += scale * dx[j];
    }
    return t;
}

typedef struct {
    double CL, CD, Cm;
    double CLa, Cma, Cmq, CLq;          // per rad, per (q c / 2V)
    double CYb, Clb, Cnb;               // per rad
    double Clp, Cnp, CYp, Clr, Cnr, CYr;  // per (p b / 2V), (r b / 2V)
    double Cmde, CLde, Cndr, Cldr, CYdr, Clda, Cnda;  // per rad of surface
} Derivs;

static Derivs derivs_at(const Aircraft *a, double V, double alpha, Controls c0) {
    const AircraftConfig *k = &a->config;
    Derivs d;
    const double h = 1e-5;
    AircraftState s0 = state_ab(V, alpha, 0);
    const Coef c = coef_of(a, &s0, &c0);
    d.CL = c.CL, d.CD = c.CD, d.Cm = c.Cm;
    {
        AircraftState sp = state_ab(V, alpha + h, 0), sm = state_ab(V, alpha - h, 0);
        const Coef p = coef_of(a, &sp, &c0), m = coef_of(a, &sm, &c0);
        d.CLa = (p.CL - m.CL) / (2 * h), d.Cma = (p.Cm - m.Cm) / (2 * h);
    }
    {
        AircraftState sp = state_ab(V, alpha, h), sm = state_ab(V, alpha, -h);
        const Coef p = coef_of(a, &sp, &c0), m = coef_of(a, &sm, &c0);
        d.CYb = (p.CY - m.CY) / (2 * h), d.Clb = (p.Cl - m.Cl) / (2 * h), d.Cnb = (p.Cn - m.Cn) / (2 * h);
    }
    const double w = 1e-4;  // rad/s
    for (int axis = 0; axis < 3; ++axis) {
        AircraftState sp = s0, sm = s0;
        double *rp = axis == 0 ? &sp.rates.x : axis == 1 ? &sp.rates.y : &sp.rates.z;
        double *rm = axis == 0 ? &sm.rates.x : axis == 1 ? &sm.rates.y : &sm.rates.z;
        *rp = w, *rm = -w;
        const Coef p = coef_of(a, &sp, &c0), m = coef_of(a, &sm, &c0);
        const double len = axis == 1 ? k->chord : k->span;
        const double hat = 2 * w * len / (2 * V);  // difference of the non-dimensional rate
        if (axis == 0) d.Clp = (p.Cl - m.Cl) / hat, d.Cnp = (p.Cn - m.Cn) / hat, d.CYp = (p.CY - m.CY) / hat;
        if (axis == 1) d.Cmq = (p.Cm - m.Cm) / hat, d.CLq = (p.CL - m.CL) / hat;
        if (axis == 2) d.Clr = (p.Cl - m.Cl) / hat, d.Cnr = (p.Cn - m.Cn) / hat, d.CYr = (p.CY - m.CY) / hat;
    }
    {
        Controls cp = c0, cm = c0;
        cp.elevator += h, cm.elevator -= h;
        const Coef p = coef_of(a, &s0, &cp), m = coef_of(a, &s0, &cm);
        d.Cmde = (p.Cm - m.Cm) / (2 * h), d.CLde = (p.CL - m.CL) / (2 * h);
    }
    {
        Controls cp = c0, cm = c0;
        cp.rudder += h, cm.rudder -= h;
        const Coef p = coef_of(a, &s0, &cp), m = coef_of(a, &s0, &cm);
        d.Cndr = (p.Cn - m.Cn) / (2 * h), d.Cldr = (p.Cl - m.Cl) / (2 * h), d.CYdr = (p.CY - m.CY) / (2 * h);
    }
    {
        Controls cp = c0, cm = c0;
        cp.aileron += h, cm.aileron -= h;
        const Coef p = coef_of(a, &s0, &cp), m = coef_of(a, &s0, &cm);
        d.Clda = (p.Cl - m.Cl) / (2 * h), d.Cnda = (p.Cn - m.Cn) / (2 * h);
    }
    return d;
}

// Flies with fixed controls from a trimmed-looking start and returns the state after `seconds`.
static Aircraft fly_fixed(const AircraftConfig *cfg, Controls c, double V0, double bank_deg,
                          double seconds, double dt) {
    Aircraft a;
    aircraft_init(&a, cfg);
    a.state.velocity = vec3(V0, 0, 0);
    a.state.attitude = quat_from_euler(deg_to_rad(bank_deg), 0, 0);
    const long n = lround(seconds / dt);
    for (long i = 0; i < n; ++i) aircraft_step(&a, &c, vec3(0, 0, 0), dt);
    return a;
}

#endif
