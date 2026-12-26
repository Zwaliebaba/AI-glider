// Verifier 3, claim 5: lowest true airspeed in the level phase of holds() over many seeds, stock library.
// Also the largest wing angle of attack margin is not available from Flight, so the lowest height and
// the largest bank are printed beside it to see whether a dip below the stall speed shows elsewhere.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include "flight.h"
int main(int argc, char **argv) {
    const unsigned last = argc > 1 ? static_cast<unsigned>(std::atoi(argv[1])) : 40;
    for (Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
        const double stall = a == Airframe::Span50 ? 5.098 : 6.606;
        for (double wind : {2.0, 4.0}) {
            int below = 0, n = 0, band_fail = 0; double lowest = 9, worst_time = 0;
            for (unsigned seed = 1; seed <= last; ++seed) {
                Flight f(seed);
                f.set_airframe(a);
                f.set_wind(wind);
                Channels c{};
                c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
                f.set_channels(c); f.advance(3);
                c[ARM] = 1; f.set_channels(c); f.advance(0.1);
                f.launch();
                while (f.height() < 30 && f.seconds_flown() < 60 && f.phase() == Phase::Flying) {
                    const AircraftState &s = f.aircraft().state;
                    c[THROTTLE] = 0.5;
                    c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
                    c[PITCH] = clamp(quat_pitch(s.attitude) - 0.15 + 0.1 * s.rates.y, -0.5, 0.5);
                    f.set_channels(c); f.advance(0.02);
                }
                c[YAW] = c[PITCH] = 0; c[THROTTLE] = -0.2; c[AUTOPILOT] = 1;
                f.set_channels(c); f.advance(0.1); f.advance(15);
                const double cruise = f.autopilot().controller.config.cruise_speed;
                double low = 9; int ticks = 0;
                for (int i = 0; i < 3000 && f.phase() == Phase::Flying; ++i) {
                    f.advance(0.02);
                    low = std::min(low, f.airspeed());
                    if (f.airspeed() < stall) ++ticks;
                }
                ++n;
                if (low < stall) ++below;
                if (low / cruise < 0.85 - 0.06 * wind) ++band_fail;
                lowest = std::min(lowest, low / cruise);
                worst_time = std::max(worst_time, ticks * 0.02);
            }
            std::printf("%s wind %.0f: %d seeds; lowest airspeed below the 1-g stall speed (%.2f m/s = %.3f of cruise) in %d flights; lowest of all %.3f of cruise; longest time below in one flight %.2f s; below the test floor %.2f: %d\n",
                        a == Airframe::Span50 ? "50cm" : "EasyStar", wind, n, stall, stall / (a == Airframe::Span50 ? 6.4 : 8.4), below, lowest, worst_time, 0.85 - 0.06 * wind, band_fail);
        }
    }
}
