// Review D: what the inertial sensor feels at the touchdown. The simulator sets the velocity to
// zero within one millisecond and clips the reading at 16 g, so the estimator sees only a small
// part of the stop. Flight: the test's radio_loss (the autopilot circles down, motor off).
#include "harness.h"

int main() {
    for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
        for (const unsigned seed : {5u, 6u, 7u}) {
            g_inject = Inject{};
            Flight f(seed);
            f.set_airframe(a);
            f.set_wind(2);
            const Channels c = sticks_after_climb(f);
            f.set_channels(c);
            f.advance(10);
            f.set_radio(false);
            Vec3 before = f.aircraft().state.velocity;
            Vec3f believed_before = f.autopilot().estimator.state.velocity;
            while (f.phase() == Phase::Flying && f.seconds_flown() < 300) {
                before = f.aircraft().state.velocity;
                believed_before = f.autopilot().estimator.state.velocity;
                f.advance(0.001);
            }
            std::printf("%s seed %u: %s after %.1f s; true speed over the ground at touchdown %.2f m/s, believed %.2f m/s\n", name_of(a), seed,
                        f.phase() == Phase::Landed ? "landed" : "crashed", f.seconds_flown(), vec3_norm(before),
                        static_cast<double>(vec3f_norm(believed_before)));
            double landed_at = -1, slow_at = -1;
            const double marks[] = {0.02, 0.1, 0.5, 1, 2, 5, 10, 20, 40, 80, 160};
            double t = 0;
            for (const double mark : marks) {
                while (t < mark - 1e-9) {
                    f.advance(0.005);
                    t += 0.005;
                    const Estimator &e = f.autopilot().estimator;
                    if (landed_at < 0 && f.autopilot().status == AUTOPILOT_LANDED) landed_at = t;
                    if (slow_at < 0 && vec3f_norm(e.state.velocity) < 1) slow_at = t;
                }
                const Estimator &e = f.autopilot().estimator;
                std::printf("   %6.2f s after: believed speed %5.2f m/s, believed airspeed %5.2f, wind estimate %5.2f m/s, height error %5.2f m, tilt error %5.1f deg, status %d, GNSS ok %d, airspeed ok %d\n",
                            mark, static_cast<double>(vec3f_norm(e.state.velocity)), static_cast<double>(estimator_airspeed_now(&e)),
                            std::hypot(static_cast<double>(e.state.wind_north), static_cast<double>(e.state.wind_east)),
                            static_cast<double>(estimator_height(&e)) - rel_height(f),
                            rad_to_deg(std::hypot(static_cast<double>(e.roll) - quat_roll(f.aircraft().state.attitude),
                                                  static_cast<double>(e.pitch) - quat_pitch(f.aircraft().state.attitude))),
                            static_cast<int>(f.autopilot().status), estimator_sensor_ok(&e, SENSOR_GNSS), estimator_sensor_ok(&e, SENSOR_AIRSPEED));
            }
            std::printf("   believed speed below 1 m/s after %.2f s; status 'landed' (4) after %.2f s (-1 = not within 160 s)\n", slow_at, landed_at);
        }
    }
}
