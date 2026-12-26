// Specialist F, open-loop probe: observables of the flight model for every row of a sample file.
//
//   ol <a50|es> <samples.csv> <out.csv> <first row> <last row> [retrim <samples_out.csv>]
//
// Row 0 (the nominal set) is always computed, because it defines the nominal trim speed; rows
// first..last are written. Runs are split in ranges so that each stays under three minutes.
//
// With "retrim", the tail incidence of every row is first solved so that the glide with neutral
// controls trims at the airframe's nominal speed (the trim speed of row 0), and the rows with the
// solved tail incidence are written to <samples_out.csv>. That is what a builder does with the
// elevator pushrod after the first hand glides.
//
// Linked against aircraft_F.c, the bit-identical copy of sim/src/aircraft.c that exposes the
// derivative and the hard-coded constants.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "samples.h"

static const double DT = 0.002;  // as in aircraft_test
static const Vec3 CALM = {0, 0, 0};
static const Controls NEUTRAL = {0};

// ---------------------------------------------------------------------------------------------
// Steady straight flight: unknowns and residuals

typedef struct {
    double speed, descent, pitch;  // m/s, rad (flight path below the horizon), rad
    int ok;
} Trim;

static AircraftState symmetric_state(double speed, double descent, double pitch) {
    AircraftState s;
    memset(&s, 0, sizeof s);
    s.attitude = quat_from_euler(0, pitch, 0);
    s.velocity = vec3(speed * cos(descent), 0, speed * sin(descent));
    return s;
}

static void residual(const Aircraft *a, const Controls *c, double speed, double descent, double pitch,
                     double r[3]) {
    const AircraftState s = symmetric_state(speed, descent, pitch);
    double d[6];
    aircraft_derivative_F(a, &s, c, CALM, d);
    r[0] = d[0], r[1] = d[2], r[2] = d[4];
}

static int solve3(double j[3][3], const double r[3], double step[3]) {
    const double det = j[0][0] * (j[1][1] * j[2][2] - j[1][2] * j[2][1]) -
                       j[0][1] * (j[1][0] * j[2][2] - j[1][2] * j[2][0]) +
                       j[0][2] * (j[1][0] * j[2][1] - j[1][1] * j[2][0]);
    if (fabs(det) < 1e-300) return 0;
    for (int k = 0; k < 3; ++k) {
        double m[3][3];
        memcpy(m, j, sizeof m);
        for (int i = 0; i < 3; ++i) m[i][k] = -r[i];
        step[k] = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
                   m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
                   m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])) / det;
    }
    return 1;
}

// A generic damped Newton iteration on three unknowns. `evaluate` fills the residuals.
typedef void (*Evaluate)(void *context, const double x[3], double r[3]);

static int newton3(Evaluate evaluate, void *context, double x[3], const double h[3], const double cap[3]) {
    for (int iteration = 0; iteration < 80; ++iteration) {
        double r[3];
        evaluate(context, x, r);
        if (fabs(r[0]) < 1e-10 && fabs(r[1]) < 1e-10 && fabs(r[2]) < 1e-7) return 1;
        double j[3][3];
        for (int k = 0; k < 3; ++k) {
            double up[3], down[3], xu[3], xd[3];
            memcpy(xu, x, sizeof xu), memcpy(xd, x, sizeof xd);
            xu[k] += h[k], xd[k] -= h[k];
            evaluate(context, xu, up), evaluate(context, xd, down);
            for (int i = 0; i < 3; ++i) j[i][k] = (up[i] - down[i]) / (2 * h[k]);
        }
        double step[3];
        if (!solve3(j, r, step)) return 0;
        double scale = 1;
        for (int k = 0; k < 3; ++k) {
            if (fabs(step[k]) * scale > cap[k]) scale = cap[k] / fabs(step[k]);
        }
        for (int k = 0; k < 3; ++k) x[k] += scale * step[k];
        if (!isfinite(x[0]) || !isfinite(x[1]) || !isfinite(x[2])) return 0;
    }
    return 0;
}

typedef struct {
    const Aircraft *aircraft;
    Controls controls;
    double speed;       // for the level-flight solve
    AircraftConfig config;  // for the retrim solve
} Context;

static void glide_evaluate(void *context, const double x[3], double r[3]) {
    const Context *k = context;
    residual(k->aircraft, &k->controls, x[0], x[1], x[2], r);
}

static void simulate(Aircraft *a, const Controls *c, double seconds) {
    const long steps = lround(seconds / DT);
    for (long i = 0; i < steps; ++i) aircraft_step(a, c, CALM, DT);
}

static Aircraft launch_as(const AircraftConfig *config, double speed, double bank_deg) {
    Aircraft a;
    aircraft_init(&a, config);
    a.state.velocity = vec3(speed, 0, 0);
    a.state.attitude = quat_from_euler(deg_to_rad(bank_deg), 0, 0);
    return a;
}

// Steady glide for given controls. Starts from a simulated glide, then polishes with Newton.
static Trim glide_trim(const AircraftConfig *config, const Controls *controls, double launch_speed,
                       const Trim *guess) {
    Aircraft a;
    aircraft_init(&a, config);
    double x[3];
    if (guess && guess->ok) {
        x[0] = guess->speed, x[1] = guess->descent, x[2] = guess->pitch;
    } else {
        a = launch_as(config, launch_speed, 0);
        simulate(&a, controls, 40);
        const Vec3 v = a.state.velocity;
        x[0] = vec3_norm(v), x[1] = atan2(v.z, v.x), x[2] = quat_pitch(a.state.attitude);
    }
    Context context = {.aircraft = &a, .controls = *controls};
    const double h[3] = {1e-5, 1e-6, 1e-6}, cap[3] = {0.5, 0.05, 0.05};
    Trim t = {x[0], x[1], x[2], 0};
    double y[3] = {x[0], x[1], x[2]};
    if (newton3(glide_evaluate, &context, y, h, cap) && y[0] > 1 && y[0] < 60) {
        t.speed = y[0], t.descent = y[1], t.pitch = y[2], t.ok = 1;
    }
    return t;
}

// Level flight at a given speed: unknowns pitch, elevator, throttle.
static void level_evaluate(void *context, const double x[3], double r[3]) {
    const Context *k = context;
    Controls c = k->controls;
    c.elevator = x[1], c.throttle = x[2];
    residual(k->aircraft, &c, k->speed, 0, x[0], r);
}

// Tail incidence that gives a wanted glide speed with neutral controls: unknowns descent, pitch,
// tail incidence.
static void retrim_evaluate(void *context, const double x[3], double r[3]) {
    const Context *k = context;
    AircraftConfig config = k->config;
    config.tail_incidence = x[2];
    Aircraft a;
    aircraft_init(&a, &config);
    residual(&a, &NEUTRAL, k->speed, x[0], x[1], r);
}

// ---------------------------------------------------------------------------------------------
// Linearisation about a symmetric trim. States: u, w, q, theta | v, p, r, phi (body axes).

enum { STATES = 8 };

static void body_rates(const Aircraft *a, const Controls *c, const double x[STATES], double f[STATES]) {
    const double u = x[0], w = x[1], q = x[2], theta = x[3], v = x[4], p = x[5], r = x[6], phi = x[7];
    AircraftState s;
    memset(&s, 0, sizeof s);
    s.attitude = quat_from_euler(phi, theta, 0);
    s.velocity = quat_rotate(s.attitude, vec3(u, v, w));
    s.rates = vec3(p, q, r);
    double d[6];
    aircraft_derivative_F(a, &s, c, CALM, d);
    const Vec3 body = vec3_sub(quat_unrotate(s.attitude, vec3(d[0], d[1], d[2])),
                               vec3_cross(s.rates, vec3(u, v, w)));
    f[0] = body.x, f[1] = body.z, f[2] = d[4];
    f[3] = q * cos(phi) - r * sin(phi);
    f[4] = body.y, f[5] = d[3], f[6] = d[5];
    f[7] = p + tan(theta) * (q * sin(phi) + r * cos(phi));
}

static void linearise(const Aircraft *a, const Controls *c, const Trim *t, double matrix[STATES][STATES],
                      double control[4][STATES]) {
    const double alpha = t->pitch + t->descent;
    double x0[STATES] = {t->speed * cos(alpha), t->speed * sin(alpha), 0, t->pitch, 0, 0, 0, 0};
    const double h[STATES] = {1e-4, 1e-4, 1e-4, 1e-5, 1e-4, 1e-4, 1e-4, 1e-5};
    for (int k = 0; k < STATES; ++k) {
        double up[STATES], down[STATES], xu[STATES], xd[STATES];
        memcpy(xu, x0, sizeof xu), memcpy(xd, x0, sizeof xd);
        xu[k] += h[k], xd[k] -= h[k];
        body_rates(a, c, xu, up), body_rates(a, c, xd, down);
        for (int i = 0; i < STATES; ++i) matrix[i][k] = (up[i] - down[i]) / (2 * h[k]);
    }
    // Control derivatives: elevator, rudder, aileron, throttle.
    for (int k = 0; k < 4; ++k) {
        Controls cu = *c, cd = *c;
        const double step = 1e-4;
        double *pu = k == 0 ? &cu.elevator : k == 1 ? &cu.rudder : k == 2 ? &cu.aileron : &cu.throttle;
        double *pd = k == 0 ? &cd.elevator : k == 1 ? &cd.rudder : k == 2 ? &cd.aileron : &cd.throttle;
        *pu += step, *pd -= step;
        if (k == 3) *pd = c->throttle;  // the throttle is clamped at zero: one-sided
        double up[STATES], down[STATES];
        body_rates(a, &cu, x0, up), body_rates(a, &cd, x0, down);
        for (int i = 0; i < STATES; ++i) control[k][i] = (up[i] - down[i]) / (k == 3 ? step : 2 * step);
    }
}

// ---------------------------------------------------------------------------------------------
// Stall: the largest trimmed lift coefficient of the whole aircraft in straight flight.

static double pitching(const Aircraft *a, double speed, double alpha, double elevator, double *lift) {
    const AircraftState s = symmetric_state(speed, 0, alpha);
    const Controls c = {.elevator = elevator};
    double d[6];
    aircraft_derivative_F(a, &s, &c, CALM, d);
    const AircraftConfig *k = &a->config;
    if (lift) *lift = k->mass * (SIM_GRAVITY - d[2]) / (0.5 * SIM_AIR_DENSITY * speed * speed * k->span * k->chord);
    return d[4];
}

typedef struct {
    double max_lift, alpha, elevator;  // trimmed
    double untrimmed_max_lift;         // elevator neutral, moment not balanced
} Stall;

static Stall stall_sweep(const Aircraft *a, double speed) {
    Stall result = {0, 0, 0, 0};
    const double limit = a->config.max_deflection;
    for (double alpha_deg = -2; alpha_deg <= 35; alpha_deg += 0.1) {
        const double alpha = deg_to_rad(alpha_deg);
        double lift;
        pitching(a, speed, alpha, 0, &lift);
        if (lift > result.untrimmed_max_lift) result.untrimmed_max_lift = lift;
        double low = -limit, high = limit;
        const double m_low = pitching(a, speed, alpha, low, NULL), m_high = pitching(a, speed, alpha, high, NULL);
        if (m_low * m_high > 0) continue;  // the elevator cannot hold this angle of attack
        for (int i = 0; i < 50; ++i) {
            const double middle = 0.5 * (low + high);
            const double m = pitching(a, speed, alpha, middle, NULL);
            if ((m > 0) == (m_high > 0)) high = middle;
            else low = middle;
        }
        const double elevator = 0.5 * (low + high);
        pitching(a, speed, alpha, elevator, &lift);
        if (lift > result.max_lift) result.max_lift = lift, result.alpha = alpha, result.elevator = elevator;
    }
    return result;
}

// ---------------------------------------------------------------------------------------------

static double airspeed(const Aircraft *a) { return vec3_norm(a->state.velocity); }
static double bank_deg(const Aircraft *a) { return rad_to_deg(quat_roll(a->state.attitude)); }

static Aircraft from_trim(const AircraftConfig *config, const Trim *t) {
    Aircraft a;
    aircraft_init(&a, config);
    a.state = symmetric_state(t->speed, t->descent, t->pitch);
    return a;
}

typedef struct {
    double bank60, speed60, speed_max, bank_max, height_lost;
} RudderRun;

static RudderRun rudder_run(const AircraftConfig *config, double speed, double rudder_deg, double seconds, double dt) {
    Aircraft a = launch_as(config, speed, 0);
    const Controls c = {.rudder = deg_to_rad(rudder_deg)};
    RudderRun r = {0, 0, 0, 0, 0};
    const long steps = lround(seconds / dt);
    for (long i = 0; i < steps; ++i) {
        aircraft_step(&a, &c, CALM, dt);
        if (i % 10 == 0) {
            r.speed_max = fmax(r.speed_max, airspeed(&a));
            r.bank_max = fmax(r.bank_max, fabs(bank_deg(&a)));
        }
    }
    r.bank60 = bank_deg(&a), r.speed60 = airspeed(&a), r.height_lost = a.state.position.z;
    return r;
}

static FILE *out;
static int first_row = 1;
static char header[16384], values[32768];

static void put(const char *name, double value) {
    if (first_row) strcat(header, ","), strcat(header, name);
    char text[40];
    snprintf(text, sizeof text, ",%.9g", value);
    strcat(values, text);
}

static void put_matrix(const char *prefix, double matrix[STATES][STATES]) {
    for (int i = 0; i < STATES; ++i) {
        for (int j = 0; j < STATES; ++j) {
            char name[16];
            snprintf(name, sizeof name, "%s%d%d", prefix, i, j);
            put(name, matrix[i][j]);
        }
    }
}

int main(int argc, char **argv) {
    if (argc < 6) {
        fprintf(stderr, "usage: ol <a50|es> <samples.csv> <out.csv> <first> <last> [retrim <samples_out.csv>]\n");
        return 2;
    }
    const int first = atoi(argv[4]), last = atoi(argv[5]);
    const int easystar = strcmp(argv[1], "es") == 0;
    static SampleRow rows[MAX_ROWS];
    const int count = samples_read(argv[2], rows, MAX_ROWS);
    out = fopen(argv[3], "w");
    const int retrim = argc > 7 && strcmp(argv[6], "retrim") == 0;
    FILE *samples_out = retrim ? fopen(argv[7], "w") : NULL;
    if (samples_out) {
        FILE *in = fopen(argv[2], "r");
        char line[4096];
        if (fgets(line, sizeof line, in)) fputs(line, samples_out);
        fclose(in);
    }

    const double launch_speed = easystar ? 8 : 6;        // as aircraft_test launches them
    const double cruise_speed = easystar ? 8.4 : 6.4;     // control.c
    double nominal_speed = 0, nominal_descent = 0, nominal_pitch = 0;

    // The nominal row must reproduce the repository's parameter set.
    {
        const AircraftConfig mine = samples_config(&rows[0]);
        const AircraftConfig theirs = easystar ? aircraft_easystar_config() : aircraft_50cm_config();
        double worst = 0;
        const double *a = (const double *)&mine, *b = (const double *)&theirs;
        for (size_t i = 0; i < sizeof mine / sizeof(double); ++i) {
            if (b[i] != 0) worst = fmax(worst, fabs(a[i] / b[i] - 1));
            else worst = fmax(worst, fabs(a[i]));
        }
        fprintf(stderr, "nominal row against the repository's parameter set: largest relative difference %.2g\n", worst);
    }

    for (int n = 0; n < count && n <= last; ++n) {
        if (n != 0 && n < first) continue;
        const int wanted = n >= first;
        SampleRow *row = &rows[n];
        g_extras = samples_extras(row);
        AircraftConfig config = samples_config(row);
        values[0] = 0;

        if (retrim && n > 0) {
            Context context = {.config = config, .speed = nominal_speed};
            double x[3] = {nominal_descent, nominal_pitch, config.tail_incidence};
            const double h[3] = {1e-6, 1e-6, 1e-6}, cap[3] = {0.05, 0.05, 0.02};
            const int ok = newton3(retrim_evaluate, &context, x, h, cap);
            if (ok && fabs(x[2]) < deg_to_rad(15)) {
                config.tail_incidence = x[2];
                row->v[COL_TAIL_INCIDENCE_DEG] = rad_to_deg(x[2]);
            } else {
                fprintf(stderr, "%s: retrim failed, tail incidence kept\n", row->label);
            }
        }
        if (samples_out && wanted) {
            fprintf(samples_out, "%s", row->label);
            for (int i = 0; i < COL_COUNT; ++i) fprintf(samples_out, ",%.10g", row->v[i]);
            fprintf(samples_out, "\n");
        }

        Aircraft aircraft;
        aircraft_init(&aircraft, &config);
        const double area = config.span * config.chord;
        const double weight = config.mass * SIM_GRAVITY;

        // A. Steady glide with neutral controls. The simulated glide is the one aircraft_test flies
        // (level at 6 m/s; the EasyStar at 8 m/s with 45 degrees of bank), and it starts the Newton solve.
        Aircraft glide = launch_as(&config, launch_speed, easystar ? 45 : 0);
        simulate(&glide, &NEUTRAL, 60);
        const double t_trim_airspeed = airspeed(&glide);
        const double t_glide_ratio = hypot(glide.state.velocity.x, glide.state.velocity.y) / glide.state.velocity.z;
        const double t_glide_bank = fabs(bank_deg(&glide));
        const Trim guess = {t_trim_airspeed, asin(clamp(glide.state.velocity.z / t_trim_airspeed, -1, 1)),
                            quat_pitch(glide.state.attitude), 1};
        Trim trim = glide_trim(&config, &NEUTRAL, launch_speed, &guess);
        if (!trim.ok) trim = guess, trim.ok = 0;
        if (n == 0) nominal_speed = trim.speed, nominal_descent = trim.descent, nominal_pitch = trim.pitch;
        if (!wanted) continue;
        const double alpha = trim.pitch + trim.descent;
        put("trim_ok", trim.ok);
        put("trim_speed", trim.speed);
        put("sink", trim.speed * sin(trim.descent));
        put("glide_ratio", 1 / tan(trim.descent));
        put("trim_alpha_deg", rad_to_deg(alpha));
        put("trim_cl", weight * cos(trim.descent) / (0.5 * SIM_AIR_DENSITY * trim.speed * trim.speed * area));
        put("tail_incidence_deg", rad_to_deg(config.tail_incidence));

        // B. Stall.
        const double reference = sqrt(2 * weight / (SIM_AIR_DENSITY * area * config.max_lift));
        const Stall stall = stall_sweep(&aircraft, reference);
        const double stall_speed = sqrt(2 * weight / (SIM_AIR_DENSITY * area * stall.max_lift));
        put("stall_speed_section", reference);  // from the wing section's C_Lmax alone
        put("stall_cl_trimmed", stall.max_lift);
        put("stall_speed", stall_speed);
        put("stall_alpha_deg", rad_to_deg(stall.alpha));
        put("stall_elevator_deg", rad_to_deg(stall.elevator));
        put("trim_over_stall", trim.speed / stall_speed);
        put("cruise_over_stall", cruise_speed / stall_speed);

        // C. Linear model about the glide.
        double matrix[STATES][STATES], control[4][STATES];
        linearise(&aircraft, &NEUTRAL, &trim, matrix, control);
        put_matrix("A", matrix);
        // Static margin: distance of the neutral point behind the centre of gravity over the chord.
        put("static_margin", config.inertia.y * matrix[2][1] / (config.mass * matrix[1][1]) / config.chord);
        put("pitch_acc_per_rad_elevator", control[0][2]);
        put("yaw_acc_per_rad_rudder", control[1][6]);
        put("roll_acc_per_rad_rudder", control[1][5]);
        put("roll_acc_per_rad_aileron", control[2][5]);
        put("yaw_acc_per_rad_aileron", control[2][6]);
        // Steady roll rate per degree of aileron, deg/s per deg, from roll damping alone.
        put("roll_rate_per_aileron", matrix[5][5] != 0 ? -control[2][5] / matrix[5][5] : 0);

        // D. Fixed rudder for 60 s, flown as aircraft_test does: from level flight at the launch speed.
        // 1 and 5 degrees with the test's step; the search for the smallest angle that ends in a spiral
        // dive uses a step of 4 ms.
        const RudderRun r1 = rudder_run(&config, launch_speed, 1, 60, DT);
        const RudderRun r5 = rudder_run(&config, launch_speed, 5, 60, DT);
        put("r1_bank60", r1.bank60), put("r1_speed60", r1.speed60), put("r1_sink_mean", r1.height_lost / 60);
        put("r5_bank60", r5.bank60), put("r5_speed60", r5.speed60), put("r5_speed_max", r5.speed_max);
        put("r5_bank_max", r5.bank_max), put("r5_sink_mean", r5.height_lost / 60);
        double critical = 99;
        for (int degrees = 1; degrees <= 8 && critical == 99; ++degrees) {
            const RudderRun r = degrees == 1 ? r1 : degrees == 5 ? r5 : rudder_run(&config, launch_speed, degrees, 60, 2 * DT);
            // A spiral dive: the speed has run away, or the bank has passed 60 degrees.
            if (r.speed_max > 1.5 * trim.speed || r.bank_max > 60) critical = degrees;
        }
        put("critical_rudder_deg", critical);
        {
            // Full rudder: seconds until 45 degrees of bank (pilot guidance, D12).
            Aircraft a = from_trim(&config, &trim);
            const Controls c = {.rudder = deg_to_rad(25)};
            double seconds = 99;
            for (long i = 0; i < 10000; ++i) {
                aircraft_step(&a, &c, CALM, DT);
                if (fabs(bank_deg(&a)) >= 45) {
                    seconds = (double)(i + 1) * DT;
                    break;
                }
            }
            put("full_rudder_s_to_45deg", seconds);
        }

        // E. Full throttle. The wings-level climb is found by following the equilibrium from the glide
        // in steps of throttle, because a simulated hands-off climb leaves it (see probe_climb3.c).
        {
            Trim climb = trim;
            Controls c = NEUTRAL;
            int ok = trim.ok;
            for (int step = 1; step <= 20 && ok; ++step) {
                c.throttle = step / 20.0;
                Context context = {.aircraft = &aircraft, .controls = c};
                double x[3] = {climb.speed, climb.descent, climb.pitch};
                const double h[3] = {1e-5, 1e-6, 1e-6}, cap[3] = {0.5, 0.05, 0.05};
                ok = newton3(glide_evaluate, &context, x, h, cap);
                climb.speed = x[0], climb.descent = x[1], climb.pitch = x[2];
            }
            climb.ok = ok;
            put("climb_ok", ok);
            put("climb_rate", ok ? -climb.speed * sin(climb.descent) : NAN);
            put("climb_speed", ok ? climb.speed : NAN);
            put("climb_pitch_deg", ok ? rad_to_deg(climb.pitch) : NAN);
            put("climb_power", ok ? aircraft_power(&config, 1, climb.speed) : NAN);
            put("static_power", aircraft_power(&config, 1, 0));
            double m[STATES][STATES], b[4][STATES];
            if (ok) linearise(&aircraft, &c, &climb, m, b);
            else memset(m, 0, sizeof m);
            put_matrix("C", m);

            // The same throttle hands-off, from level flight with one degree of bank: mean over 30 to 40 s.
            Aircraft a = launch_as(&config, launch_speed, 1);
            for (int i = 0; i < 7500; ++i) aircraft_step(&a, &c, CALM, 2 * DT);
            const double z0 = a.state.position.z;
            for (int i = 0; i < 2500; ++i) aircraft_step(&a, &c, CALM, 2 * DT);
            put("handsoff_climb_rate", (z0 - a.state.position.z) / 10);
            put("handsoff_climb_bank_deg", bank_deg(&a));
            put("handsoff_climb_speed", airspeed(&a));
        }

        // F. Level flight at the controller's cruise speed.
        {
            Context context = {.aircraft = &aircraft, .controls = NEUTRAL, .speed = cruise_speed};
            double x[3] = {alpha * (trim.speed * trim.speed) / (cruise_speed * cruise_speed), 0, 0.3};
            const double h[3] = {1e-6, 1e-6, 1e-6}, cap[3] = {0.05, 0.05, 0.2};
            const int ok = newton3(level_evaluate, &context, x, h, cap) && x[2] > 0 && x[2] <= 1 &&
                           fabs(x[1]) <= config.max_deflection;
            const double power = aircraft_power(&config, x[2], cruise_speed);
            put("level_ok", ok);
            put("level_throttle", ok ? x[2] : NAN);
            put("level_elevator_deg", ok ? rad_to_deg(x[1]) : NAN);
            put("level_power", ok ? power : NAN);
            put("endurance_min", ok ? row->v[COL_BATTERY_WH] * 60 / power : NAN);
            put("level_thrust", ok ? config.static_thrust * x[2] * (1 - cruise_speed / config.zero_thrust_speed) : NAN);
            double m[STATES][STATES], b[4][STATES];
            if (ok) {
                const Controls c = {.elevator = x[1], .throttle = x[2]};
                const Trim level = {cruise_speed, 0, x[0], 1};
                linearise(&aircraft, &c, &level, m, b);
            } else {
                memset(m, 0, sizeof m);
            }
            put_matrix("L", m);
        }

        // G. Trim speed against elevator (D3, D12): 2 degrees and 2.5 degrees (10% of travel) nose down.
        {
            const Controls two = {.elevator = deg_to_rad(-2)}, tenth = {.elevator = -0.1 * config.max_deflection};
            Trim t = glide_trim(&config, &two, launch_speed, &trim);
            if (!t.ok) t = glide_trim(&config, &two, launch_speed, NULL);
            put("speed_2deg_down", t.speed);
            t = glide_trim(&config, &tenth, launch_speed, &trim);
            if (!t.ok) t = glide_trim(&config, &tenth, launch_speed, NULL);
            put("speed_10pct_down", t.speed);
        }

        // H. The checks of sim/tests/aircraft_test.c, flown exactly as the test flies them.
        put("t_trim_airspeed", t_trim_airspeed);
        put("t_glide_ratio", t_glide_ratio);
        put("t_rudder1_bank", r1.bank60);
        put("t_rudder1_airspeed", r1.speed60);
        put("t_rudder5_airspeed", r5.speed60);
        {
            const Controls full = {.throttle = 1};
            Aircraft a = launch_as(&config, launch_speed, 0);
            simulate(&a, &full, 40);
            put("t_climb_rate", -a.state.velocity.z);
            put("t_climb_power", aircraft_power(&config, 1, airspeed(&a)));
            put("t_static_power", aircraft_power(&config, 1, 0));
        }
        if (!easystar) {
            Aircraft a = launch_as(&config, 6, 45);
            simulate(&a, &NEUTRAL, 30);
            put("t_bank_after_upset", fabs(bank_deg(&a)));
            const Controls r2 = {.rudder = deg_to_rad(2)}, down = {.elevator = deg_to_rad(-2)};
            a = launch_as(&config, 6, 0);
            simulate(&a, &r2, 5);
            put("t_rudder2_bank5s", bank_deg(&a));
            a = launch_as(&config, 6, 0);
            simulate(&a, &down, 60);
            put("t_elevator2_airspeed", airspeed(&a));
            put("t_aileron5_bank1s", NAN);
        } else {
            const Controls right = {.aileron = deg_to_rad(5)};
            put("t_bank_after_upset", t_glide_bank);
            put("t_rudder2_bank5s", NAN);
            put("t_elevator2_airspeed", NAN);
            Aircraft a = launch_as(&config, 8, 0);
            simulate(&a, &right, 1);
            put("t_aileron5_bank1s", bank_deg(&a));
        }

        if (first_row) fprintf(out, "label%s\n", header);
        first_row = 0;
        fprintf(out, "%s%s\n", row->label, values);
    }
    fclose(out);
    if (samples_out) fclose(samples_out);
    return 0;
}
