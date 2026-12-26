// Verifier 3: own open-loop driver over drawn airframes. Uses only aircraft_init/aircraft_step of the
// (reviewed) parameterised copy aircraft_F.c and F's CSV reader; trim, stall, rudder runs and the
// aircraft_test bands are written independently here.
//   c_ol <a50|es> <samples.csv> <out.csv> <trimmed_samples_out.csv>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "samples.h"

static const Vec3 CALM = {0, 0, 0};

// Aerodynamic lift, drag (N) and pitch acceleration at speed V, angle of attack alpha, zero rates.
static void forces(const AircraftConfig *c, double V, double alpha, double elev, double *lift, double *drag, double *qdot) {
    Aircraft a;
    aircraft_init(&a, c);
    a.state.velocity = vec3(V * cos(alpha), 0, V * sin(alpha));
    Controls u = {0};
    u.elevator = elev;
    const double dt = 1e-7;
    const Vec3 v0 = a.state.velocity;
    aircraft_step(&a, &u, CALM, dt);
    const double fx = c->mass * (a.state.velocity.x - v0.x) / dt, fz = c->mass * ((a.state.velocity.z - v0.z) / dt - SIM_GRAVITY);
    *drag = -(fx * cos(alpha) + fz * sin(alpha));
    *lift = fx * sin(alpha) - fz * cos(alpha);
    *qdot = a.state.rates.y / dt;
}

// alpha at which lift and drag together carry the weight in a steady glide at speed V (below the stall)
static double alpha_for_weight(const AircraftConfig *c, double V, double *gamma) {
    const double W = c->mass * SIM_GRAVITY;
    double lo = deg_to_rad(-6), hi = deg_to_rad(6), L, D, q;
    for (int i = 0; i < 50; ++i) {
        const double mid = 0.5 * (lo + hi);
        forces(c, V, mid, 0, &L, &D, &q);
        if (L * L + D * D * (L > 0 ? 1 : -1) < W * W && L < W) lo = mid; else hi = mid;
    }
    forces(c, V, 0.5 * (lo + hi), 0, &L, &D, &q);
    *gamma = atan2(D, L);
    return 0.5 * (lo + hi);
}

// Tail incidence for which the neutral glide trims at speed V. Returns 0 if no solution in +-12 deg.
static int retrim(AircraftConfig *c, double V, double *alpha_out, double *gamma_out) {
    double alpha = 0, gamma = 0;
    for (int outer = 0; outer < 40; ++outer) {
        alpha = alpha_for_weight(c, V, &gamma);
        double lo = deg_to_rad(-12), hi = deg_to_rad(12), L, D, q;
        AircraftConfig t = *c;
        t.tail_incidence = lo; forces(&t, V, alpha, 0, &L, &D, &q); const double qlo = q;
        t.tail_incidence = hi; forces(&t, V, alpha, 0, &L, &D, &q); const double qhi = q;
        if (qlo * qhi > 0) return 0;
        for (int i = 0; i < 50; ++i) {
            t.tail_incidence = 0.5 * (lo + hi);
            forces(&t, V, alpha, 0, &L, &D, &q);
            if ((q > 0) == (qhi > 0)) hi = t.tail_incidence; else lo = t.tail_incidence;
        }
        const double next = 0.5 * (lo + hi);
        const double change = fabs(next - c->tail_incidence);
        c->tail_incidence = next;
        if (change < 1e-9) break;
    }
    *alpha_out = alpha, *gamma_out = gamma;
    return 1;
}

static double trimmed_max_lift(const AircraftConfig *c, double V) {
    const double S = c->span * c->chord;
    double best = 0;
    for (double ad = 1; ad <= 16; ad += 0.05) {
        const double alpha = deg_to_rad(ad);
        double lo = deg_to_rad(-25), hi = deg_to_rad(25), L, D, q;
        forces(c, V, alpha, lo, &L, &D, &q); const double qlo = q;
        forces(c, V, alpha, hi, &L, &D, &q); const double qhi = q;
        if (qlo * qhi > 0) continue;
        for (int i = 0; i < 40; ++i) {
            const double mid = 0.5 * (lo + hi);
            forces(c, V, alpha, mid, &L, &D, &q);
            if ((q > 0) == (qhi > 0)) hi = mid; else lo = mid;
        }
        const double cl = L / (0.5 * SIM_AIR_DENSITY * V * V * S);
        if (cl > best) best = cl;
    }
    return best;
}

static Aircraft launch_as(const AircraftConfig *c, double speed, double bank_deg) {
    Aircraft a;
    aircraft_init(&a, c);
    a.state.velocity = vec3(speed, 0, 0);
    a.state.attitude = quat_from_euler(deg_to_rad(bank_deg), 0, 0);
    return a;
}
static void fly(Aircraft *a, Controls u, double seconds) {
    const long n = lround(seconds / 0.002);
    for (long i = 0; i < n; ++i) aircraft_step(a, &u, CALM, 0.002);
}
static double airspeed(const Aircraft *a) { return vec3_norm(a->state.velocity); }
static double bank(const Aircraft *a) { return rad_to_deg(quat_roll(a->state.attitude)); }

int main(int argc, char **argv) {
    if (argc < 5) return 2;
    const int es = strcmp(argv[1], "es") == 0;
    static SampleRow rows[MAX_ROWS];
    const int n = samples_read(argv[2], rows, MAX_ROWS);
    FILE *out = fopen(argv[3], "w"), *ts = fopen(argv[4], "w");
    const double cruise = es ? 8.4 : 6.4, launch = es ? 8.0 : 6.0;
    // header of the trimmed sample file = header of the input
    { FILE *in = fopen(argv[2], "r"); static char line[4096]; if (fgets(line, sizeof line, in)) fputs(line, ts); fclose(in); }
    fprintf(out, "label,trim_ok,tail_incidence_deg,trim_speed,stall_cl,stall_speed,cruise_over_stall,bank1,v1,critical_rudder,"
                 "t_trim_airspeed,t_glide_ratio,t_bank_after_upset,t_rudder2_bank5s,t_rudder1_bank,t_rudder1_airspeed,t_rudder5_airspeed,t_elevator2_airspeed,t_climb_rate,t_climb_power,t_aileron5_bank1s,t_static_power,test_all\n");
    double V0 = 0;
    for (int r = 0; r < n; ++r) {
        AircraftConfig c = samples_config(&rows[r]);
        g_extras = r == 0 ? model_extras_default() : samples_extras(&rows[r]);
        double alpha = 0, gamma = 0;
        int ok = 1;
        if (r == 0) {
            // nominal trim speed: the speed at which the repository's tail incidence balances the moment
            double lo = 4.0, hi = 14.0;
            for (int i = 0; i < 50; ++i) {
                const double V = 0.5 * (lo + hi);
                double L, D, q, g;
                const double a0 = alpha_for_weight(&c, V, &g);
                forces(&c, V, a0, 0, &L, &D, &q);
                if (q > 0) hi = V; else lo = V;   // nose-up moment left over: it wants to fly slower
            }
            V0 = 0.5 * (lo + hi);
            alpha = alpha_for_weight(&c, V0, &gamma);
        } else {
            ok = retrim(&c, V0, &alpha, &gamma);
        }
        const double S = c.span * c.chord;
        const double clmax = trimmed_max_lift(&c, 0.85 * V0);
        const double vs = sqrt(2 * c.mass * SIM_GRAVITY / (SIM_AIR_DENSITY * S * clmax));
        // fixed rudder from the trimmed glide
        double bank1 = 0, v1 = 0; int critical = 99;
        for (int deg = 1; deg <= 8; ++deg) {
            Aircraft a;
            aircraft_init(&a, &c);
            a.state.attitude = quat_from_euler(0, alpha - gamma, 0);
            a.state.velocity = vec3(V0 * cos(gamma), 0, V0 * sin(gamma));
            Controls u = {0};
            u.rudder = deg_to_rad(deg);
            double vmax = 0, bmax = 0;
            for (long i = 0; i < 30000; ++i) {
                aircraft_step(&a, &u, CALM, 0.002);
                const double v = airspeed(&a), b = fabs(bank(&a));
                if (v > vmax) vmax = v;
                if (b > bmax) bmax = b;
            }
            if (deg == 1) bank1 = bank(&a), v1 = airspeed(&a);
            if (vmax > 1.5 * V0 || bmax > 60) { critical = deg; break; }
        }
        // the bands of sim/tests/aircraft_test.c
        double t[12] = {0}; int all = 1;
        if (!es) {
            Aircraft a = launch_as(&c, 6, 0); fly(&a, (Controls){0}, 60);
            t[0] = airspeed(&a); t[1] = hypot(a.state.velocity.x, a.state.velocity.y) / a.state.velocity.z;
            a = launch_as(&c, 6, 45); fly(&a, (Controls){0}, 30); t[2] = fabs(bank(&a));
            a = launch_as(&c, 6, 0); fly(&a, (Controls){.rudder = deg_to_rad(2)}, 5); t[3] = bank(&a);
            a = launch_as(&c, 6, 0); fly(&a, (Controls){.rudder = deg_to_rad(1)}, 60); t[4] = bank(&a); t[5] = airspeed(&a);
            a = launch_as(&c, 6, 0); fly(&a, (Controls){.rudder = deg_to_rad(5)}, 60); t[6] = airspeed(&a);
            a = launch_as(&c, 6, 0); fly(&a, (Controls){.elevator = deg_to_rad(-2)}, 60); t[7] = airspeed(&a);
            a = launch_as(&c, 6, 0); fly(&a, (Controls){.throttle = 1}, 40); t[8] = -a.state.velocity.z; t[9] = aircraft_power(&a.config, 1, airspeed(&a));
            const double band[10][2] = {{5.8, 6.5}, {6.5, 9.3}, {0, 1}, {5, 60}, {3, 15}, {5.5, 8}, {12, 30}, {6.5, 9}, {2, 4}, {6.8, 10.2}};
            for (int i = 0; i < 10; ++i) if (!(t[i] >= band[i][0] && t[i] <= band[i][1])) all = 0;
        } else {
            Aircraft a = launch_as(&c, 8, 45); fly(&a, (Controls){0}, 60);
            t[0] = airspeed(&a); t[1] = hypot(a.state.velocity.x, a.state.velocity.y) / a.state.velocity.z; t[2] = fabs(bank(&a));
            a = launch_as(&c, 8, 0); fly(&a, (Controls){.rudder = deg_to_rad(1)}, 60); t[4] = bank(&a);
            a = launch_as(&c, 8, 0); fly(&a, (Controls){.aileron = deg_to_rad(5)}, 1); t[10] = bank(&a);
            a = launch_as(&c, 8, 0); fly(&a, (Controls){.throttle = 1}, 40); t[8] = -a.state.velocity.z;
            t[11] = aircraft_power(&c, 1, 0);
            const int idx[7] = {0, 1, 2, 4, 10, 8, 11};
            const double band[7][2] = {{7.5, 9}, {8, 12}, {0, 3}, {3, 20}, {5, 30}, {2.5, 6}, {130, 175}};
            for (int i = 0; i < 7; ++i) if (!(t[idx[i]] >= band[i][0] && t[idx[i]] <= band[i][1])) all = 0;
        }
        fprintf(out, "%s,%d,%.6f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%d", rows[r].label, ok, rad_to_deg(c.tail_incidence), V0, clmax, vs, cruise / vs, bank1, v1, critical);
        for (int i = 0; i < 12; ++i) fprintf(out, ",%.5f", t[i]);
        fprintf(out, ",%d\n", all);
        (void)launch;
        // trimmed sample row
        rows[r].v[COL_TAIL_INCIDENCE_DEG] = rad_to_deg(c.tail_incidence);
        fprintf(ts, "%s", rows[r].label);
        for (int i = 0; i < COL_COUNT; ++i) fprintf(ts, ",%.10g", rows[r].v[i]);
        fprintf(ts, "\n");
        fflush(out);
    }
    fclose(out); fclose(ts);
    return 0;
}
