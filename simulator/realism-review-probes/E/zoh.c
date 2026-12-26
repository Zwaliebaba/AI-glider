// Probe E10: what holding the controls (and wind) constant over one step costs.
// The elevator and rudder move as sines near the short-period and Dutch-roll frequencies; a sinusoidal
// head-wind gust is added. Each step uses the values at its start, as aircraft_step does.
// Reference: the same with dt = 1/64 ms.  Also: the simulator's servo filter (explicit Euler, 40 ms) against its exact response.
// Build: gcc -std=c17 -O2 -Isim/include $WORK/E/zoh.c $WORK/build/sim/libglider_sim.a -lm -o $WORK/E/zoh
#include <math.h>
#include <stdio.h>
#include "sim/aircraft.h"

static Aircraft run(AircraftConfig cfg, double speed, double dt, double T, double shift) {
    Aircraft a;
    aircraft_init(&a, &cfg);
    a.state.velocity = vec3(speed, 0, 0);
    const long n = lround(T / dt);
    for (long i = 0; i < n; ++i) {
        const double t = i * dt + shift;  // shift: sample the inputs this much later than the start of the step
        const Controls c = {.elevator = deg_to_rad(4 * sin(2 * SIM_PI * 1.5 * t)), .rudder = deg_to_rad(3 * sin(2 * SIM_PI * 1.6 * t))};
        const Vec3 wind = vec3(-0.8 * sin(2 * SIM_PI * 0.5 * t), 0, 0.3 * sin(2 * SIM_PI * 0.8 * t));
        aircraft_step(&a, &c, wind, dt);
    }
    return a;
}

int main(void) {
    const struct { const char *name; AircraftConfig cfg; double trim; } frames[] = {
        {"50cm", aircraft_50cm_config(), 6.0}, {"EasyStar", aircraft_easystar_config(), 8.0}};
    for (int f = 0; f < 2; ++f) {
        const double T = 10;
        const Aircraft ref = run(frames[f].cfg, frames[f].trim, 1.0 / 64000, T, 0);
        printf("%s, 10 s of sinusoidal elevator, rudder and gust; reference at dt = 1/64 ms: bank %.3f deg, speed %.4f m/s\n", frames[f].name,
               rad_to_deg(quat_roll(ref.state.attitude)), vec3_norm(ref.state.velocity));
        printf("   dt_ms   inputs sampled at    position error m   bank error deg   speed error m/s\n");
        const double steps[] = {4, 2, 1, 0.5, 0.25};
        for (int k = 0; k < 5; ++k) {
            for (int mid = 0; mid < 2; ++mid) {
                const double dt = steps[k] / 1000;
                const Aircraft a = run(frames[f].cfg, frames[f].trim, dt, T, mid ? dt / 2 : 0);
                printf("  %6.2f   %-18s  %10.3e        %10.3e      %10.3e\n", steps[k], mid ? "middle of the step" : "start of the step",
                       vec3_norm(vec3_sub(a.state.position, ref.state.position)),
                       fabs(rad_to_deg(quat_roll(a.state.attitude) - quat_roll(ref.state.attitude))),
                       fabs(vec3_norm(a.state.velocity) - vec3_norm(ref.state.velocity)));
            }
        }
    }
    // The servo filter of Flight::step_servos: x += (u - x) * dt / tau, with dt 1 ms, tau 40 ms.
    double x = 0;
    int t63 = 0;
    for (int i = 1; i <= 400; ++i) {
        x += (1 - x) * 0.001 / 0.04;
        if (!t63 && x >= 1 - exp(-1.0)) t63 = i;
    }
    printf("servo filter: reaches 63.2%% after %d ms (continuous first-order lag: 40 ms); effective time constant %.2f ms\n", t63, -1.0 / log(1 - 0.001 / 0.04));
    return 0;
}
