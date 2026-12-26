// Probe C9: the wind from another direction than north. The scenario is sticks_after_climb() and the
// level part of holds() in autopilot_test.cpp; only the direction the wind comes from is changed.
// Reports what the estimator believes about the wind and whether it has written the airspeed tube off.
// Links against the PATCHED copies (the repository cannot turn the wind).
//   tailwind from_deg wind seeds [tail_seconds nose_seconds]
// With the two optional numbers the glider is first held tail to the wind for tail_seconds (the pilot
// carries it out, arms it), then nose into the wind for nose_seconds, and is then thrown into the wind.
// The simulator cannot turn the glider in the hand, so the wind is turned by 180 degrees instead.
#include <algorithm>
#include <cstdio>
#include <cstdlib>

#include "flight.h"

namespace {

struct Snapshot {
    double wind_north_est, wind_north_true, airspeed_est, airspeed_true;
    bool tube_failed, tube_ok;
};

Snapshot look(const Flight &f) {
    const Estimator &e = f.autopilot().estimator;
    const Vec3 w = f.wind();
    return {static_cast<double>(e.state.wind_north), w.x, static_cast<double>(estimator_airspeed_now(&e)), f.airspeed(),
            e.sensor[SENSOR_AIRSPEED].failed, estimator_sensor_ok(&e, SENSOR_AIRSPEED)};
}

}  // namespace

int main(int count, char **arguments) {
    if (count < 4) return 2;
    const double from = std::atof(arguments[1]), wind = std::atof(arguments[2]);
    const int seeds = std::atoi(arguments[3]);
    const double tail_seconds = count > 5 ? std::atof(arguments[4]) : -1, nose_seconds = count > 5 ? std::atof(arguments[5]) : 0;
    std::printf("airframe,from,wind,seed,wind_est_in_hand,wind_true_in_hand,wind_est_1s,tube_failed_3s,tube_failed_at_30m,"
                "engaged,airspeed_est_end,airspeed_true_end,lowest_true_airspeed_share,largest_bank,lowest_height_error,end,tube_failed_in_hand\n");
    for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar}) {
        for (int seed = 1; seed <= seeds; ++seed) {
            Flight f(static_cast<unsigned>(seed));
            f.patch.wind_from_deg = from;
            f.set_airframe(airframe);
            f.set_wind(wind);
            Channels c{};
            c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
            f.set_channels(c);
            if (tail_seconds >= 0) {
                f.patch.tail_to_wind_until = tail_seconds;
                f.advance(tail_seconds + nose_seconds);
            } else {
                f.advance(3);
            }
            c[ARM] = 1;
            f.set_channels(c);
            f.advance(0.1);
            const Snapshot hand = look(f);
            f.launch();
            Snapshot one{}, three{};
            while (f.height() < 30 && f.seconds_flown() < 60 && f.phase() == Phase::Flying) {
                const AircraftState &s = f.aircraft().state;
                c[THROTTLE] = 0.5;
                c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
                c[PITCH] = clamp(quat_pitch(s.attitude) - 0.15 + 0.1 * s.rates.y, -0.5, 0.5);
                f.set_channels(c);
                f.advance(0.02);
                if (f.seconds_flown() <= 1.0) one = look(f);
                if (f.seconds_flown() <= 3.0) three = look(f);
            }
            const Snapshot top = look(f);
            c[YAW] = c[PITCH] = 0;
            c[THROTTLE] = -0.2;
            c[AUTOPILOT] = 1;
            f.set_channels(c);
            f.advance(0.1);
            const bool engaged = f.supervisor().mode == MODE_AUTOPILOT;
            f.advance(15);
            const double target = static_cast<double>(f.autopilot().target.height);
            const double cruise = static_cast<double>(f.autopilot().controller.config.cruise_speed);
            double slowest = 1e9, bank = 0, lowest = 1e9;
            for (int i = 0; i < 60 * 50 && f.phase() == Phase::Flying; ++i) {
                f.advance(0.02);
                slowest = std::min(slowest, f.airspeed());
                bank = std::max(bank, std::fabs(rad_to_deg(quat_roll(f.aircraft().state.attitude))));
                lowest = std::min(lowest, f.height() - Flight::kLaunchHeight - target);
            }
            const Snapshot end = look(f);
            std::printf("%s,%.0f,%.0f,%d,%.2f,%.2f,%.2f,%d,%d,%d,%.2f,%.2f,%.3f,%.1f,%.2f,%s", airframe == Airframe::Span50 ? "50cm" : "EasyStar",
                        from, wind, seed, hand.wind_north_est, hand.wind_north_true, one.wind_north_est, three.tube_failed ? 1 : 0,
                        top.tube_failed ? 1 : 0, engaged ? 1 : 0, end.airspeed_est, end.airspeed_true, slowest / cruise, bank, lowest,
                        f.phase() == Phase::Flying ? "flying" : f.phase() == Phase::Landed ? "landed" : "crashed");
            std::printf(",%d\n", hand.tube_failed ? 1 : 0);
        }
    }
    return 0;
}
