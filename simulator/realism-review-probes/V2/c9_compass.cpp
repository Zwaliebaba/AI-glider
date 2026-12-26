// Claim 9: a constant compass offset (share of the field) on body x and y, from power-up.
#include <cstdlib>
#include "v2_harness.h"
#include "hooks.h"
static double wrap(double a) { while (a > SIM_PI) a -= 2 * SIM_PI; while (a < -SIM_PI) a += 2 * SIM_PI; return a; }
int main() {
    for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) for (double off : {0.0, 0.05, 0.1, 0.2, 0.3}) {
        g_h = Hooks{}; g_h.compass_offset[0] = g_h.compass_offset[1] = off;
        char label[64]; std::snprintf(label, sizeof label, "compass offset %.2f on x and y", off);
        holds15(label, af, [](Flight &) {}, false);
        // heading and wind errors in the level part and the circle (wind 2 m/s, 5 seeds)
        double worst_heading = 0, worst_wind = 0; int flagged = 0, not_ready = 0;
        for (unsigned seed = 1; seed <= 5; ++seed) {
            Flight f(seed); f.set_airframe(af); f.set_wind(2);
            Channels c = sticks_after_climb(f); f.set_channels(c); f.advance(15);
            bool flag = false, nr = false;
            auto look = [&](double seconds) {
                for (int i = 0; i < seconds * 50 && f.phase() == Phase::Flying; ++i) {
                    f.advance(0.02);
                    const Estimator &e = f.autopilot().estimator; const AircraftState &s = f.aircraft().state;
                    worst_heading = std::max(worst_heading, std::fabs(rad_to_deg(wrap((double)e.yaw - quat_yaw(s.attitude)))));
                    const Vec3 w = f.wind();
                    worst_wind = std::max(worst_wind, std::hypot((double)e.state.wind_north - w.x, (double)e.state.wind_east - w.y));
                    for (int q = 0; q < SENSOR_COUNT; ++q) if (e.sensor[q].failed || !estimator_sensor_ok(&e, (Sensor)q)) flag = true;
                    if (f.autopilot().status != AUTOPILOT_READY) nr = true;
                }
            };
            look(60);
            c[ROLL] = c[YAW] = 0.35; f.set_channels(c);
            int guard = 0; while (f.autopilot().target.bank < radians(20) && guard++ < 500) f.advance(0.02);
            c[ROLL] = c[YAW] = 0; f.set_channels(c);
            look(68);
            flagged += flag; not_ready += nr;
        }
        std::printf("      wind 2 m/s, 5 seeds: heading error up to %.0f deg, wind estimate off by up to %.1f m/s, estimator flags a sensor in %d/5, status not READY in %d/5\n", worst_heading, worst_wind, flagged, not_ready);
    }
}
