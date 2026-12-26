// Claim 11: what the estimator believes after the simulator's touchdown. Unpatched library.
// Scenario: motor_failure of autopilot_test (disarmed under the autopilot, glides down straight), wind 0/2, seeds 1..N.
#include <cstdlib>
#include "v2_harness.h"
int main(int argc, char **argv) {
    const int seeds = argc > 1 ? atoi(argv[1]) : 5;
    for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) for (double wind : {0.0, 2.0}) for (unsigned seed = 1; seed <= (unsigned)seeds; ++seed) {
        Flight f(seed); f.set_airframe(af); f.set_wind(wind);
        Channels c = sticks_after_climb(f); f.set_channels(c); f.advance(10);
        c[ARM] = -1; f.set_channels(c);
        Vec3 v = f.aircraft().state.velocity; double felt_dv = 0;
        while (f.phase() == Phase::Flying && f.seconds_flown() < 300) { v = f.aircraft().state.velocity; f.advance(0.001); }
        if (f.phase() == Phase::Flying) { std::printf("still flying\n"); continue; }
        const Estimator &e = f.autopilot().estimator;
        const double v_before = std::hypot((double)e.state.velocity.x, (double)e.state.velocity.y);
        f.advance(0.02);
        const double v_after = std::hypot((double)e.state.velocity.x, (double)e.state.velocity.y);
        felt_dv = v_before - v_after;
        double t = 0.02, tube_t = -1, fault_t = -1, landed_t = -1, v1 = -1, gnss_notok_t = -1;
        while (t < 30) {
            f.advance(0.02); t += 0.02;
            if (v1 < 0 && t >= 1.0) v1 = std::hypot((double)e.state.velocity.x, (double)e.state.velocity.y);
            if (tube_t < 0 && e.sensor[SENSOR_AIRSPEED].failed) tube_t = t;
            if (gnss_notok_t < 0 && !estimator_sensor_ok(&e, SENSOR_GNSS)) gnss_notok_t = t;
            if (fault_t < 0 && f.autopilot().status == AUTOPILOT_SENSOR_FAULT) fault_t = t;
            if (landed_t < 0 && f.autopilot().status == AUTOPILOT_LANDED) landed_t = t;
        }
        std::printf("%s W%.0f seed %u: %s, true ground speed at touch %.1f m/s; estimator ground speed just before %.1f, change over the stop %.2f, 1 s later %.1f m/s; tube failed for good after %.1f s; GNSS unused after %.1f s; 'sensor fault' after %.1f s; 'landed' after %.1f s; mode at 30 s %d\n",
            af == Airframe::Span50 ? "50cm" : "ES  ", wind, seed, f.phase() == Phase::Landed ? "landed" : "crashed", std::hypot(v.x, v.y), v_before, felt_dv, v1, tube_t, gnss_notok_t, fault_t, landed_t, (int)f.supervisor().mode);
    }
}
