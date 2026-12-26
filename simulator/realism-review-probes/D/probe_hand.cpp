// Review D: the two seconds of "lying still" before the throw. In the simulator the glider in the
// hand does not move at all. A hand sways and trembles; the estimator takes the mean gyro reading
// of those two seconds as the gyro's offset and accepts anything below 6 deg/s as still.
// Part 1: the estimate after the throw, during the test's hand-flown climb. Part 2: the test's 15
// "holds" flights.
#include "harness.h"

namespace {
const double deg = SIM_PI / 180;

void trace(Airframe a, const char *name, double hold_seconds) {
    Flight flight(3);
    flight.set_airframe(a);
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    flight.set_channels(c);
    flight.advance(hold_seconds);
    c[ARM] = 1;
    flight.set_channels(c);
    flight.advance(0.1);
    const Estimator &e = flight.autopilot().estimator;
    const Vec3 offset = flight.sensors().gyro_offset();
    const auto bias_error = [&] {
        return rad_to_deg(std::sqrt(std::pow(static_cast<double>(e.state.gyro_bias.x) - offset.x, 2) + std::pow(static_cast<double>(e.state.gyro_bias.y) - offset.y, 2) +
                                    std::pow(static_cast<double>(e.state.gyro_bias.z) - offset.z, 2)));
    };
    const auto tilt = [&] {
        const AircraftState &s = flight.aircraft().state;
        return rad_to_deg(std::hypot(static_cast<double>(e.roll) - quat_roll(s.attitude), static_cast<double>(e.pitch) - quat_pitch(s.attitude)));
    };
    std::printf("%-34s %-8s held %4.1f s | aligned %d | at the throw: tilt error %5.2f deg, gyro offset error %5.2f deg/s |", name, name_of(a), hold_seconds,
                e.aligned, tilt(), bias_error());
    flight.launch();
    double worst = 0, next = 2;
    int ready_at = -1;
    for (int i = 0; i < 40 * 50 && flight.phase() == Phase::Flying; ++i) {
        const AircraftState &s = flight.aircraft().state;
        c[THROTTLE] = flight.height() < 30 ? 0.5 : -0.2;
        c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
        c[PITCH] = clamp(quat_pitch(s.attitude) - 0.15 + 0.1 * s.rates.y, -0.5, 0.5);
        flight.set_channels(c);
        flight.advance(0.02);
        worst = std::max(worst, tilt());
        if (ready_at < 0 && flight.autopilot().status == AUTOPILOT_READY) ready_at = i;
        if ((i + 1) * 0.02 >= next - 1e-9) {
            std::printf(" %2.0f s: %5.2f deg, %4.2f deg/s |", next, worst, bias_error());
            worst = 0;
            next = next < 5 ? 5 : next < 10 ? 10 : next * 2;
        }
    }
    std::printf(" autopilot ready %.1f s after the throw at %.0f m\n", ready_at * 0.02, flight.height());
    std::fflush(stdout);
}
}  // namespace

int main(int count, char **arguments) {
    const int part = count > 1 ? std::atoi(arguments[1]) : 0;
    struct Case { const char *name; double sway, tremor; };
    const Case cases[] = {{"still, as the simulator", 0, 0}, {"sway 1 deg/s", 1, 0}, {"sway 2 deg/s", 2, 0}, {"sway 4 deg/s", 4, 0},
                          {"tremor 2 deg/s", 0, 2}, {"sway 2 deg/s and tremor 2 deg/s", 2, 2}};
    if (part == 1) {
        std::printf("After the throw: largest tilt error since the previous mark, and the gyro offset error at the mark.\n");
        for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
            for (const Case &k : cases) {
                g_inject = Inject{};
                g_inject.hand_sway_rate = k.sway * deg, g_inject.hand_tremor_rate = k.tremor * deg;
                trace(a, k.name, 3);
                if (k.sway == 2 && k.tremor == 0) trace(a, k.name, 5), trace(a, k.name, 9);
            }
        }
    }
    if (part == 2) {
        header();
        for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
            for (const Case &k : cases) {
                if (k.sway == 1 || (k.sway == 0 && k.tremor == 0)) continue;
                g_inject = Inject{};
                g_inject.hand_sway_rate = k.sway * deg, g_inject.hand_tremor_rate = k.tremor * deg;
                line(k.name, a, sweep(a, {0.0, 2.0, 4.0}, 5));
            }
        }
    }
    g_inject = Inject{};
}
