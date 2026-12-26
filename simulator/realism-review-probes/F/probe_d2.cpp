// D2: radio loss with a working flight computer (20 degree circle, motor off) in 0, 2, 4 and 6 m/s of wind,
// seeds 1..30. autopilot_test flies it once: seed 5, wind 2 m/s. Repository library, unchanged.
//   probe_d2 <a50|es>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <vector>
#include "flight.h"

static Channels sticks_after_climb(Flight &flight) {  // copied from autopilot_test.cpp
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

int main(int, char **arguments) {
    const Airframe airframe = std::strcmp(arguments[1], "es") == 0 ? Airframe::EasyStar : Airframe::Span50;
    std::printf("%s: radio loss with the autopilot flying, 30 seeds per wind\n wind m/s | landed softly | still autopilot 1 s after the loss | median and worst touchdown sink m/s | lowest airspeed over all flights, share of cruise\n", arguments[1]);
    for (const double wind : {0.0, 2.0, 4.0, 6.0}) {
        int landed = 0, kept = 0;
        std::vector<double> sink;
        double slowest = 1e9;
        for (unsigned seed = 1; seed <= 30; ++seed) {
            Flight f(seed);
            f.set_airframe(airframe);
            f.set_wind(wind);
            const Channels c = sticks_after_climb(f);
            f.set_channels(c);
            f.advance(10);
            f.set_radio(false);
            f.advance(1);
            kept += f.supervisor().mode == MODE_AUTOPILOT;
            for (int i = 0; i < 6000 && f.phase() == Phase::Flying; ++i) {
                f.advance(0.02);
                if (f.phase() == Phase::Flying) slowest = std::min(slowest, f.airspeed() / f.autopilot().controller.config.cruise_speed);
            }
            landed += f.phase() == Phase::Landed;
            sink.push_back(f.touchdown().sink);
        }
        std::sort(sink.begin(), sink.end());
        std::printf(" %7.0f | %2d of 30 | %2d of 30 | %5.2f %5.2f | %5.2f\n", wind, landed, kept, sink[15], sink[29], slowest);
    }
    return 0;
}
