// p03: time history of the EasyStar and the 50 cm glider at full throttle, hands off,
// started level at 8 (6) m/s as in aircraft_test. Shows whether the 40 s sample of the
// test is a steady state.
#include "trimlib.h"
static void run(const char *name, const AircraftConfig *cfg, double V0, double dt) {
    Aircraft a;
    aircraft_init(&a, cfg);
    a.state.velocity = vec3(V0, 0, 0);
    const Controls full = {.throttle = 1};
    printf("%s, dt = %g\n  t      V    climb   pitch   bank    yaw\n", name, dt);
    const long per = lround(5.0 / dt);
    for (long i = 0; i <= lround(90 / dt); ++i) {
        if (i % per == 0)
            printf("%5.1f %6.2f %6.2f %7.2f %7.2f %8.2f\n", i * dt, vec3_norm(a.state.velocity), -a.state.velocity.z,
                   deg(quat_pitch(a.state.attitude)), deg(quat_roll(a.state.attitude)), deg(quat_yaw(a.state.attitude)));
        aircraft_step(&a, &full, vec3(0, 0, 0), dt);
    }
}
int main(void) {
    const AircraftConfig ces = aircraft_easystar_config(), c50 = aircraft_50cm_config();
    run("EasyStar 3", &ces, 8, 0.002);
    run("EasyStar 3", &ces, 8, 0.001);
    run("50 cm", &c50, 6, 0.002);
    return 0;
}
