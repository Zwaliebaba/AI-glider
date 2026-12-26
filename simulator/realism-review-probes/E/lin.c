// Probe E2: linearises the flight model (patched copy aircraft_x.c, see make_aircraft_x.sh) and
// prints Jacobians for eig.py. Also measures the growth rate of a 1e-9 disturbance through a stall
// and counts how often panels cross the kinks of coefficients().
// Build (from the repository root):
//   gcc -std=c17 -O2 -Isim/include -I$WORK/E $WORK/E/lin.c $WORK/E/aircraft_x.c -lm -o $WORK/E/lin
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "aircraft_x.h"

enum { NX = 10 };
static const Vec3 calm = {0, 0, 0};

static void pack(const AircraftState *s, double x[NX]) {
    x[0] = s->velocity.x, x[1] = s->velocity.y, x[2] = s->velocity.z;
    x[3] = s->attitude.w, x[4] = s->attitude.x, x[5] = s->attitude.y, x[6] = s->attitude.z;
    x[7] = s->rates.x, x[8] = s->rates.y, x[9] = s->rates.z;
}
static void unpack(const double x[NX], AircraftState *s) {
    s->velocity = vec3(x[0], x[1], x[2]);
    s->attitude.w = x[3], s->attitude.x = x[4], s->attitude.y = x[5], s->attitude.z = x[6];
    s->rates = vec3(x[7], x[8], x[9]);
}
static void rhs(const Aircraft *a, const Controls *c, const double x[NX], double f[NX]) {
    AircraftState s = a->state;
    unpack(x, &s);
    const Derivative d = derivative(a, &s, c, calm);
    f[0] = d.acceleration.x, f[1] = d.acceleration.y, f[2] = d.acceleration.z;
    f[3] = d.attitude_rate.w, f[4] = d.attitude_rate.x, f[5] = d.attitude_rate.y, f[6] = d.attitude_rate.z;
    f[7] = d.angular_acceleration.x, f[8] = d.angular_acceleration.y, f[9] = d.angular_acceleration.z;
}
static void jacobian(const Aircraft *a, const Controls *c, const char *label) {
    double x[NX], fp[NX], fm[NX], f0[NX];
    pack(&a->state, x);
    rhs(a, c, x, f0);
    double res = 0;
    for (int i = 0; i < NX; ++i) res += f0[i] * f0[i];
    printf("CASE %s speed %.4f sink %.4f bank_deg %.3f pitch_deg %.3f residual %.3e\n", label,
           vec3_norm(a->state.velocity), a->state.velocity.z, rad_to_deg(quat_roll(a->state.attitude)),
           rad_to_deg(quat_pitch(a->state.attitude)), sqrt(res));
    double J[NX][NX];
    for (int j = 0; j < NX; ++j) {
        const double h = 1e-6, keep = x[j];
        x[j] = keep + h; rhs(a, c, x, fp);
        x[j] = keep - h; rhs(a, c, x, fm);
        x[j] = keep;
        for (int i = 0; i < NX; ++i) J[i][j] = (fp[i] - fm[i]) / (2 * h);
    }
    for (int i = 0; i < NX; ++i) {
        for (int j = 0; j < NX; ++j) printf("%.12e ", J[i][j]);
        printf("\n");
    }
}

// Regime of each panel at the last hooked call: 0 attached, 1 blending (3 deg past the stall), 2 flat plate.
static int regime[PANEL_COUNT], plate_clamped[PANEL_COUNT], re_clamped[PANEL_COUNT];
static double alpha_of[PANEL_COUNT];
static void hook(int i, double alpha, double reynolds, const Section *s) {
    const double linear = s->lift_slope * (alpha - s->zero_lift_angle);
    const double excess = (fabs(linear) - s->max_lift) / (s->lift_slope * deg_to_rad(3));
    regime[i] = excess <= 0 ? 0 : excess < 1 ? 1 : 2;
    plate_clamped[i] = fabs(1.1 * sin(2 * alpha)) > 0.8;
    re_clamped[i] = reynolds < 10e3;
    alpha_of[i] = alpha;
}
static void sample_regimes(const Aircraft *a, const Controls *c) {
    probe_hook = hook;
    derivative(a, &a->state, c, calm);
    probe_hook = 0;
}

static Aircraft start(AircraftConfig cfg, double speed, double bank_deg, double pitch_deg) {
    Aircraft a;
    aircraft_init(&a, &cfg);
    a.state.attitude = quat_from_euler(deg_to_rad(bank_deg), deg_to_rad(pitch_deg), 0);
    a.state.velocity = pitch_deg == 0 ? vec3(speed, 0, 0) : quat_rotate(a.state.attitude, vec3(speed, 0, 0));
    return a;
}

// Flies and counts regime changes of the panels between successive steps.
static void kinks(const char *label, Aircraft a, Controls c, double T, double dt) {
    int last[PANEL_COUNT], lastp[PANEL_COUNT], crossings = 0, plate = 0, steps_blending = 0;
    sample_regimes(&a, &c);
    memcpy(last, regime, sizeof last), memcpy(lastp, plate_clamped, sizeof lastp);
    const long n = lround(T / dt);
    double amax = -1e9;
    for (long i = 0; i < n; ++i) {
        aircraft_step(&a, &c, calm, dt);
        sample_regimes(&a, &c);
        int blending = 0;
        for (int p = 0; p < PANEL_COUNT; ++p) {
            if (regime[p] != last[p]) ++crossings;
            if (plate_clamped[p] != lastp[p]) ++plate;
            if (regime[p] == 1) blending = 1;
            if (p < 12 && alpha_of[p] > amax) amax = alpha_of[p];
        }
        steps_blending += blending;
        memcpy(last, regime, sizeof last), memcpy(lastp, plate_clamped, sizeof lastp);
    }
    printf("KINKS %-22s T=%4.0fs: stall-kink crossings %5d, plate-clamp crossings %4d, time with a panel in the 3-deg blend %.3f s, largest wing alpha %.2f deg\n",
           label, T, crossings, plate, steps_blending * dt, rad_to_deg(amax));
}

// Two flights that differ by 1e-9 rad/s of roll rate at the start: prints the bank difference.
static void twins(const char *label, AircraftConfig cfg, double speed, Controls c, double T, double bank0) {
    Aircraft a = start(cfg, speed, bank0, 0), b = a;
    b.state.rates.x += 1e-9;
    const double dt = 0.001;
    printf("TWINS %s (start bank %.1f deg)\n   t_s   speed   bank_a_deg  wing_alpha_max_deg  |d bank|_deg   |d rates|\n", label, bank0);
    for (long i = 1; i <= lround(T / dt); ++i) {
        aircraft_step(&a, &c, calm, dt);
        aircraft_step(&b, &c, calm, dt);
        if (i % 100 == 0) {
            sample_regimes(&a, &c);
            double amax = -1e9;
            for (int p = 0; p < 12; ++p) if (alpha_of[p] > amax) amax = alpha_of[p];
            printf("  %5.2f  %6.3f  %9.4f  %8.3f   %10.3e  %10.3e\n", i * dt, vec3_norm(a.state.velocity),
                   rad_to_deg(quat_roll(a.state.attitude)), rad_to_deg(amax),
                   fabs(rad_to_deg(quat_roll(a.state.attitude) - quat_roll(b.state.attitude))),
                   vec3_norm(vec3_sub(a.state.rates, b.state.rates)));
        }
    }
}

int main(void) {
    const struct { const char *name; AircraftConfig cfg; double trim; } frames[] = {
        {"50cm", aircraft_50cm_config(), 6.0}, {"EasyStar", aircraft_easystar_config(), 8.0}};
    for (int f = 0; f < 2; ++f) {
        char label[80];
        // Steady glides at several elevator angles, to see how the fastest mode grows with speed.
        const double elevators[] = {0, -2, -4, -6};
        for (int k = 0; k < 4; ++k) {
            Aircraft a = start(frames[f].cfg, frames[f].trim, 0, 0);
            const Controls c = {.elevator = deg_to_rad(elevators[k])};
            for (long i = 0; i < 300000; ++i) aircraft_step(&a, &c, calm, 0.001);
            snprintf(label, sizeof label, "%s_glide_elev%+.0f", frames[f].name, elevators[k]);
            jacobian(&a, &c, label);
        }
        // Frozen points through the stall: Jacobian every 50 ms of the stall scenario (2 deg of bank at the start).
        {
            Aircraft a = start(frames[f].cfg, frames[f].trim, 2, 0);
            const Controls c = {.elevator = deg_to_rad(12)};
            for (long i = 1; i <= 3000; ++i) {
                aircraft_step(&a, &c, calm, 0.001);
                if (i % 50 == 0) {
                    snprintf(label, sizeof label, "%s_stall_t%.2f", frames[f].name, i * 0.001);
                    jacobian(&a, &c, label);
                }
            }
        }
        const Controls none = {0}, rud5 = {.rudder = deg_to_rad(5)}, up12 = {.elevator = deg_to_rad(12)};
        snprintf(label, sizeof label, "%s glide", frames[f].name);
        kinks(label, start(frames[f].cfg, frames[f].trim, 15, 0), none, 20, 0.001);
        snprintf(label, sizeof label, "%s spiral rudder 5", frames[f].name);
        kinks(label, start(frames[f].cfg, frames[f].trim, 0, 0), rud5, 20, 0.001);
        snprintf(label, sizeof label, "%s stall elev +12", frames[f].name);
        kinks(label, start(frames[f].cfg, frames[f].trim, 0, 0), up12, 10, 0.001);
        snprintf(label, sizeof label, "%s throw 7.5 m/s", frames[f].name);
        kinks(label, start(frames[f].cfg, 7.5, 0, 3), none, 5, 0.001);
        snprintf(label, sizeof label, "%s stall elev +12", frames[f].name);
        twins(label, frames[f].cfg, frames[f].trim, up12, 3.0, 0);
        snprintf(label, sizeof label, "%s glide neutral", frames[f].name);
        twins(label, frames[f].cfg, frames[f].trim, none, 3.0, 0);
    }
    return 0;
}
