// Probe E7: the order of work inside one millisecond, traced from the instrumented copy x/flight.cpp
// (make_flight_x.py). Build: see run_x.sh.
#include <cstdio>
#include "flight.h"

namespace {
Channels sticks_after_climb(Flight &flight) {  // copied from simulator/tests/autopilot_test.cpp
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    flight.set_channels(c);
    flight.advance(3);
    c[ARM] = 1;
    flight.set_channels(c);
    flight.advance(0.1);
    flight.launch();
    while (flight.height() < 30 && flight.seconds_flown() < 60 && flight.phase() == Phase::Flying) {
        const AircraftState &s = flight.aircraft().state;
        c[THROTTLE] = 0.5;
        c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
        c[PITCH] = clamp(quat_pitch(s.attitude) - 0.15 + 0.1 * s.rates.y, -0.5, 0.5);
        flight.set_channels(c);
        flight.advance(0.02);
    }
    c[YAW] = c[PITCH] = 0;
    c[THROTTLE] = -0.2;
    c[AUTOPILOT] = 1;
    return c;
}
}  // namespace

int main() {
    {
        std::printf("Autopilot path (50 cm glider, seed 1, wind 2 m/s, autopilot engaged): one line per millisecond, printed after the sensors ran\n");
        Flight f(1);
        f.set_wind(2);
        const Channels c = sticks_after_climb(f);
        f.set_channels(c);
        f.advance(5.003);
        Flight::x_trace = true;
        f.advance(0.032);
        Flight::x_trace = false;
    }
    {
        // Which control result does a frame carry? Compare the elevator value inside every frame the
        // supervisor received with the autopilot's output of the same millisecond and of 5 ms earlier.
        Flight f(1);
        f.set_wind(4);
        const Channels c = sticks_after_climb(f);
        f.set_channels(c);
        f.advance(5);
        const auto raw_of = [](float elevator) { return crsf_us_to_raw(static_cast<std::uint16_t>(1500.5f + 500 * -elevator)); };
        std::uint32_t last_imu = f.autopilot().estimator.now_ms, last_counter = f.supervisor().autopilot_raw[15];
        float previous = f.autopilot().output.elevator, current = previous;
        int frames = 0, same_ms = 0, five_ms_earlier = 0, both = 0, neither = 0;
        for (int i = 0; i < 60000; ++i) {
            const float before = f.autopilot().output.elevator;
            f.advance(0.001);
            const std::uint32_t imu = f.autopilot().estimator.now_ms;
            if (imu != last_imu) previous = before, current = f.autopilot().output.elevator, last_imu = imu;
            const std::uint32_t counter = f.supervisor().autopilot_raw[15];
            if (counter == last_counter) continue;
            last_counter = counter;
            ++frames;
            const std::uint16_t in_frame = f.supervisor().autopilot_raw[2];
            const bool a = in_frame == raw_of(current), b = in_frame == raw_of(previous);
            if (a && b) ++both;
            else if (a) ++same_ms;
            else if (b) ++five_ms_earlier;
            else ++neither;
        }
        std::printf("\n%d frames in 60 s (%.0f per second). Elevator value in the frame equals the control result of: the same millisecond only %d, "
                    "5 ms earlier only %d, both (unchanged) %d, neither %d\n", frames, frames / 60.0, same_ms, five_ms_earlier, both, neither);
    }
    {
        std::printf("\nPilot path (glider in the hand): the pitch stick jumps to +0.5 between ms 1003 and 1004\n");
        Flight f(1);
        Channels c{};
        c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
        f.set_channels(c);
        f.advance(1.003);
        c[PITCH] = 0.5;
        f.set_channels(c);
        Flight::x_trace = true;
        f.advance(0.025);
        Flight::x_trace = false;
    }
    return 0;
}
