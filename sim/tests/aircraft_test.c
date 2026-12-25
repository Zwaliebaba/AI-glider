// Checks the flight model against physics and against sizing/sizing.py.
#include <math.h>
#include <stdio.h>

#include "sim/aircraft.h"

static int failures = 0;

static const Controls neutral = {0, 0, 0};
static const Vec3 calm = {0, 0, 0};

static void between(const char *what, double value, double low, double high) {
    const int ok = value >= low && value <= high;
    if (!ok) ++failures;
    printf("  %-4s %-46s %8.3f  [%g, %g]\n", ok ? "ok" : "FAIL", what, value, low, high);
}

static Aircraft launch_as(AircraftConfig config, double speed, double bank_deg) {
    Aircraft a;
    aircraft_init(&a, &config);
    a.state.velocity = vec3(speed, 0, 0);
    a.state.attitude = quat_from_euler(deg_to_rad(bank_deg), 0, 0);
    return a;
}

static Aircraft launch(double speed, double bank_deg) {
    return launch_as(aircraft_default_config(), speed, bank_deg);
}

static void fly(Aircraft *a, Controls controls, double seconds, Vec3 wind, double dt) {
    const long steps = lround(seconds / dt);
    for (long i = 0; i < steps; ++i) aircraft_step(a, &controls, wind, dt);
}

static Controls rudder(double degrees) {
    const Controls c = {.rudder = deg_to_rad(degrees)};
    return c;
}

static double airspeed(const Aircraft *a) { return vec3_norm(a->state.velocity); }
static double bank_deg(const Aircraft *a) { return rad_to_deg(quat_roll(a->state.attitude)); }

static void glide_matches_sizing(void) {
    Aircraft a = launch(7, 0);
    fly(&a, neutral, 60, calm, 0.002);
    const Vec3 v = a.state.velocity;
    between("trim airspeed, m/s", airspeed(&a), 6.6, 7.2);
    between("glide ratio (sizing: 8.2 to 11.4)", hypot(v.x, v.y) / v.z, 8.2, 11.4);
    between("roll stays zero by symmetry, deg", fabs(bank_deg(&a)), 0, 0.01);
}

static void levels_itself(void) {
    Aircraft a = launch(7, 45);
    fly(&a, neutral, 30, calm, 0.002);
    between("bank 30 s after a 45 deg upset, deg", fabs(bank_deg(&a)), 0, 1);
}

static void rudder_turns(void) {
    Aircraft right = launch(7, 0), left = launch(7, 0);
    fly(&right, rudder(2), 5, calm, 0.002);
    fly(&left, rudder(-2), 5, calm, 0.002);
    between("right rudder banks right, deg", bank_deg(&right), 5, 60);
    between("left turn mirrors right turn, m",
            fabs(left.state.position.y + right.state.position.y), 0, 1e-6);
}

// The supervisor will hold a small fixed rudder angle if the flight computer stops.
static void fixed_rudder_failsafe(void) {
    Aircraft gentle = launch(7, 0), steep = launch(7, 0);
    fly(&gentle, rudder(1), 60, calm, 0.002);
    fly(&steep, rudder(5), 60, calm, 0.002);
    between("1 deg rudder: bank, deg", bank_deg(&gentle), 3, 15);
    between("1 deg rudder: airspeed, m/s", airspeed(&gentle), 6, 9);
    between("5 deg rudder: spiral dive airspeed, m/s", airspeed(&steep), 12, 30);
}

static void full_throttle_climbs(void) {
    const Controls full = {.throttle = 1};
    Aircraft a = launch(7, 0);
    fly(&a, full, 40, calm, 0.002);
    between("full-throttle climb rate, m/s", -a.state.velocity.z, 2.0, 4.0);
    between("full-throttle power (sizing: 11 to 18), W", aircraft_power(&a.config, 1, airspeed(&a)),
            11, 18);
}

static double energy(const Aircraft *a) {
    const AircraftState *s = &a->state;
    const Vec3 inertia = a->config.inertia, w = s->rates;
    return a->config.mass *
               (-SIM_GRAVITY * s->position.z + 0.5 * vec3_dot(s->velocity, s->velocity)) +
           0.5 * (inertia.x * w.x * w.x + inertia.y * w.y * w.y + inertia.z * w.z * w.z);
}

static void gliding_never_gains_energy(void) {
    Aircraft a = launch(9, 30);
    double worst = -1e9, previous = energy(&a);
    for (int i = 0; i < 15000; ++i) {
        const Controls c = {.elevator = deg_to_rad(8 * sin(i * 0.004)),
                            .rudder = deg_to_rad(4 * cos(i * 0.003))};
        aircraft_step(&a, &c, calm, 0.002);
        const double now = energy(&a);
        worst = fmax(worst, now - previous);
        previous = now;
    }
    between("largest energy gain per step, uJ", worst * 1e6, -1e9, 0);
}

static void wind_only_shifts_the_track(void) {
    const Vec3 wind = vec3(-3, 2, 0);
    const Controls c = {.rudder = deg_to_rad(1), .throttle = 0.3};
    Aircraft still = launch(7, 0), windy = launch(7, 0);
    windy.state.velocity = vec3_add(windy.state.velocity, wind);
    fly(&still, c, 20, calm, 0.002);
    fly(&windy, c, 20, wind, 0.002);
    const Vec3 difference = vec3_sub(windy.state.position, still.state.position);
    between("track error after removing wind drift, m",
            vec3_norm(vec3_sub(difference, vec3_scale(wind, 20))), 0, 1e-6);
}

static void step_size_is_small_enough(void) {
    Aircraft coarse = launch(7, 15), fine = launch(7, 15);
    fly(&coarse, neutral, 20, calm, 0.002);
    fly(&fine, neutral, 20, calm, 0.0005);
    between("2 ms against 0.5 ms step after 20 s, m",
            vec3_norm(vec3_sub(coarse.state.position, fine.state.position)), 0, 0.01);
}

static void small_version_flies(void) {
    const Controls full = {.throttle = 1}, nose_down = {.elevator = deg_to_rad(-2)};
    Aircraft glide = launch_as(aircraft_50cm_config(), 6.5, 45);
    Aircraft climb = launch_as(aircraft_50cm_config(), 6.5, 0), turn = climb, fast = climb;
    fly(&glide, neutral, 60, calm, 0.002);
    fly(&climb, full, 40, calm, 0.002);
    fly(&turn, rudder(1), 60, calm, 0.002);
    fly(&fast, nose_down, 60, calm, 0.002);
    const Vec3 v = glide.state.velocity;
    between("trim airspeed (sizing: 6.2), m/s", airspeed(&glide), 5.8, 6.5);
    between("glide ratio (sizing: 7.0 to 9.3)", hypot(v.x, v.y) / v.z, 6.5, 9.3);
    between("bank 60 s after a 45 deg upset, deg", fabs(bank_deg(&glide)), 0, 1);
    between("1 deg rudder: bank, deg", bank_deg(&turn), 3, 15);
    between("2 deg down elevator: airspeed, m/s", airspeed(&fast), 6.5, 9);
    between("full-throttle climb rate, m/s", -climb.state.velocity.z, 2.0, 4.0);
    between("full-throttle power (sizing: 7 to 10), W",
            aircraft_power(&climb.config, 1, airspeed(&climb)), 6.8, 10.2);
}

int main(void) {
    static const struct {
        const char *name;
        void (*run)(void);
    } tests[] = {
        {"glide matches sizing", glide_matches_sizing},
        {"levels itself", levels_itself},
        {"rudder turns", rudder_turns},
        {"fixed rudder failsafe", fixed_rudder_failsafe},
        {"full throttle climbs", full_throttle_climbs},
        {"gliding never gains energy", gliding_never_gains_energy},
        {"wind only shifts the track", wind_only_shifts_the_track},
        {"step size is small enough", step_size_is_small_enough},
        {"50 cm version flies", small_version_flies},
    };
    for (size_t i = 0; i < sizeof tests / sizeof tests[0]; ++i) {
        printf("%s\n", tests[i].name);
        tests[i].run();
    }
    printf("%d failure(s)\n", failures);
    return failures == 0 ? 0 : 1;
}
