// Probe E5: does one seed give one flight on every compiler, standard library and floating-point setting?
// Flies three scenarios and prints the state at fixed times with full precision. run_repro.sh builds
// the whole stack from the repository's sources under several configurations and compares the outputs.
//   A  autopilot, 50 cm glider, seed 1, wind 4 m/s  (scenario "holds" of autopilot_test, first 60 s after the climb)
//   B  no wind, hands-off throw, 50 cm glider       (flight_test: hands_off_throw_lands)
//   C  autopilot, EasyStar, seed 1, wind 4 m/s
#include <cstdio>
#include "flight.h"

namespace {

// Copied from simulator/tests/autopilot_test.cpp.
Channels sticks_after_climb(Flight &flight) {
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

void line(const char *tag, const Flight &f) {
    const AircraftState &s = f.aircraft().state;
    const Vec3 w = f.wind();
    std::printf("%s t=%7.2f pos %.9f %.9f %.9f bank %.6f speed %.6f wind %.6f %.6f %.6f est_roll %.6f phase %d\n", tag, f.seconds_flown(),
                s.position.x, s.position.y, s.position.z, rad_to_deg(quat_roll(s.attitude)), f.airspeed(), w.x, w.y, w.z,
                rad_to_deg(static_cast<double>(f.autopilot().estimator.roll)), static_cast<int>(f.phase()));
}

void autopilot_flight(const char *tag, Airframe airframe) {
    Flight f(1);
    f.set_airframe(airframe);
    f.set_wind(4);
    line(tag, f);
    const Channels c = sticks_after_climb(f);
    f.set_channels(c);
    line(tag, f);
    for (int i = 0; i < 6; ++i) {
        f.advance(10);
        line(tag, f);
    }
}

}  // namespace

int main() {
    autopilot_flight("A", Airframe::Span50);
    {
        Flight f;
        Channels c{};
        c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
        f.set_channels(c);
        f.advance(1);
        f.launch();
        for (int i = 0; i < 4; ++i) {
            f.advance(1);
            line("B", f);
        }
        f.advance(20);
        line("B", f);
        std::printf("B touchdown distance %.9f sink %.9f\n", f.touchdown().distance, f.touchdown().sink);
    }
    autopilot_flight("C", Airframe::EasyStar);
    return 0;
}
