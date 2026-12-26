// Checks the flight model against physics and against sizing/sizing.py.
#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "sim/aircraft.h"

static int failures = 0;

static const Controls neutral = {0};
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
    return launch_as(aircraft_50cm_config(), speed, bank_deg);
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
    Aircraft a = launch(6, 0);
    fly(&a, neutral, 60, calm, 0.002);
    const Vec3 v = a.state.velocity;
    between("trim airspeed (sizing: 6.2), m/s", airspeed(&a), 5.8, 6.5);
    between("glide ratio (sizing: 7.0 to 9.3)", hypot(v.x, v.y) / v.z, 6.5, 9.3);
    between("roll stays zero by symmetry, deg", fabs(bank_deg(&a)), 0, 0.01);
}

static void levels_itself(void) {
    Aircraft a = launch(6, 45);
    fly(&a, neutral, 30, calm, 0.002);
    between("bank 30 s after a 45 deg upset, deg", fabs(bank_deg(&a)), 0, 1);
}

static void rudder_turns(void) {
    Aircraft right = launch(6, 0), left = launch(6, 0);
    fly(&right, rudder(2), 5, calm, 0.002);
    fly(&left, rudder(-2), 5, calm, 0.002);
    between("right rudder banks right, deg", bank_deg(&right), 5, 60);
    between("left turn mirrors right turn, m",
            fabs(left.state.position.y + right.state.position.y), 0, 1e-6);
}

// The supervisor will hold a small fixed rudder angle if the flight computer stops.
static void fixed_rudder_failsafe(void) {
    Aircraft gentle = launch(6, 0), steep = launch(6, 0);
    fly(&gentle, rudder(1), 60, calm, 0.002);
    fly(&steep, rudder(5), 60, calm, 0.002);
    between("1 deg rudder: bank, deg", bank_deg(&gentle), 3, 15);
    between("1 deg rudder: airspeed, m/s", airspeed(&gentle), 5.5, 8);
    between("5 deg rudder: spiral dive airspeed, m/s", airspeed(&steep), 12, 30);
}

static void small_elevator_is_no_dive(void) {
    const Controls nose_down = {.elevator = deg_to_rad(-2)};
    Aircraft a = launch(6, 0);
    fly(&a, nose_down, 60, calm, 0.002);
    between("2 deg down elevator: airspeed, m/s", airspeed(&a), 6.5, 9);
}

// Climbs like a pilot who keeps the wings level and the speed constant. Hands off, the torque of the
// propeller banks the glider. Returns the climb rate.
static double climb_at_full_throttle(Aircraft *a, double speed) {
    double lasting_speed = 0, lasting_pitch = 0, lasting_bank = 0, climb = 0;
    for (int i = 0; i < 20000; ++i) {
        const AircraftState *s = &a->state;
        const double too_fast = airspeed(a) - speed, bank = quat_roll(s->attitude);
        lasting_speed += 0.03 * too_fast * 0.002;
        const double pitch = clamp(0.07 * too_fast + lasting_speed, -0.5, 0.6) - quat_pitch(s->attitude);
        lasting_pitch = clamp(lasting_pitch + pitch * 0.002, -0.4, 0.4);
        lasting_bank -= 0.3 * bank * 0.002;
        const double steer = clamp(lasting_bank - 0.5 * bank, -0.4, 0.4);
        const bool ailerons = a->config.aileron_effectiveness > 0;
        const Controls c = {.elevator = clamp(pitch + lasting_pitch - 0.1 * s->rates.y, -0.4, 0.4),
                            .aileron = ailerons ? steer : 0,
                            .rudder = ailerons ? 0 : steer,
                            .throttle = 1};
        aircraft_step(a, &c, calm, 0.002);
        if (i >= 15000) climb -= s->velocity.z / 5000;
    }
    return climb;
}

static void full_throttle_climbs(void) {
    Aircraft a = launch(6, 0), tired = a;
    between("full-throttle climb rate, m/s", climb_at_full_throttle(&a, 6.4), 1.8, 3.0);
    between("full-throttle power (sizing: 7 to 12), W", aircraft_power(&a.config, 1, airspeed(&a)), 7, 12);
    tired.state.energy_used = 0.9 * tired.config.battery_energy;
    between("the same with 10% battery left, m/s", climb_at_full_throttle(&tired, 6.4), 0.4, 1.2);
}

static void thrust_follows_the_propeller(void) {
    const AircraftConfig c = aircraft_easystar_config();
    between("half speed gives a quarter of the thrust", aircraft_thrust(&c, 0.5, 0) / aircraft_thrust(&c, 1, 0), 0.249, 0.251);
    between("too slow for the airspeed it brakes, N", aircraft_thrust(&c, 0.2, 10), -1, -0.01);
    between("stopped it folds, N", aircraft_thrust(&c, 0, 10), 0, 0);
    between("an empty battery stops it", aircraft_propeller_speed(1, 0), 0, 0);
}

static void motor_moves_the_nose(void) {
    const Controls full = {.throttle = 1};
    Aircraft high = launch_as(aircraft_easystar_config(), 8, 0);
    fly(&high, full, 0.3, calm, 0.001);
    between("EasyStar, 0.3 s of full throttle: pitch, deg", rad_to_deg(quat_pitch(high.state.attitude)), -20, -1);
    between("  and bank from the torque, deg", bank_deg(&high), -10, -0.1);
}

static double energy(const Aircraft *a) {
    const AircraftState *s = &a->state;
    const Vec3 inertia = a->config.inertia, w = s->rates;
    return a->config.mass *
               (-SIM_GRAVITY * s->position.z + 0.5 * vec3_dot(s->velocity, s->velocity)) +
           0.5 * (inertia.x * w.x * w.x + inertia.y * w.y * w.y + inertia.z * w.z * w.z);
}

static void gliding_never_gains_energy(void) {
    Aircraft a = launch(8, 30);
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
    Aircraft still = launch(6, 0), windy = launch(6, 0);
    windy.state.velocity = vec3_add(windy.state.velocity, wind);
    fly(&still, c, 20, calm, 0.002);
    fly(&windy, c, 20, wind, 0.002);
    const Vec3 difference = vec3_sub(windy.state.position, still.state.position);
    between("track error after removing wind drift, m",
            vec3_norm(vec3_sub(difference, vec3_scale(wind, 20))), 0, 1e-6);
}

static void step_size_is_small_enough(void) {
    Aircraft coarse = launch(6, 15), fine = launch(6, 15);
    fly(&coarse, neutral, 20, calm, 0.002);
    fly(&fine, neutral, 20, calm, 0.0005);
    between("2 ms against 0.5 ms step after 20 s, m",
            vec3_norm(vec3_sub(coarse.state.position, fine.state.position)), 0, 0.01);
}

static void easystar_flies(void) {
    const Controls right = {.aileron = deg_to_rad(5)};
    const AircraftConfig config = aircraft_easystar_config();
    Aircraft glide = launch_as(config, 8, 45);
    Aircraft climb = launch_as(config, 8, 0), roll = climb, turn = climb;
    fly(&glide, neutral, 60, calm, 0.002);
    fly(&roll, right, 1, calm, 0.002);
    fly(&turn, rudder(1), 60, calm, 0.002);
    const Vec3 v = glide.state.velocity;
    between("trim airspeed, m/s", airspeed(&glide), 7.5, 9);
    between("glide ratio", hypot(v.x, v.y) / v.z, 8, 12);
    between("bank 60 s after a 45 deg upset, deg", fabs(bank_deg(&glide)), 0, 3);
    between("1 deg rudder: bank, deg", bank_deg(&turn), 3, 20);
    between("5 deg right aileron: bank after 1 s, deg", bank_deg(&roll), 5, 30);
    between("full-throttle climb rate, m/s", climb_at_full_throttle(&climb, 8.4), 2.5, 6);
    between("power at rest (maker: 14 A from 11 V), W", aircraft_power(&config, 1, 0), 130, 175);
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
        {"small elevator is no dive", small_elevator_is_no_dive},
        {"full throttle climbs", full_throttle_climbs},
        {"thrust follows the propeller", thrust_follows_the_propeller},
        {"motor moves the nose", motor_moves_the_nose},
        {"gliding never gains energy", gliding_never_gains_energy},
        {"wind only shifts the track", wind_only_shifts_the_track},
        {"step size is small enough", step_size_is_small_enough},
        {"EasyStar 3 flies", easystar_flies},
    };
    for (size_t i = 0; i < sizeof tests / sizeof tests[0]; ++i) {
        printf("%s\n", tests[i].name);
        tests[i].run();
    }
    printf("%d failure(s)\n", failures);
    return failures == 0 ? 0 : 1;
}
