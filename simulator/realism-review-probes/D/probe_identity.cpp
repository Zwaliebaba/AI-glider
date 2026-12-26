// Review D: shows that the patched copies of flight.cpp and sensors.cpp, with no error injected,
// compute exactly what the library computes. Build once against the library and once against the
// copies, and compare the output.
#include <cstdio>

#include "flight.h"

static Channels sticks_after_climb(Flight &flight) {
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

int main() {
    for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar}) {
        for (unsigned seed = 1; seed <= 3; ++seed) {
            Flight f(seed);
            f.set_airframe(airframe);
            f.set_wind(seed == 1 ? 0 : 2.0 * seed - 2);
            Channels c = sticks_after_climb(f);
            f.set_channels(c);
            for (int i = 0; i < 90 * 5; ++i) {
                f.advance(0.2);
                if (i == 200) { c[ROLL] = c[YAW] = 0.35; f.set_channels(c); }
                if (i == 210) { c[ROLL] = c[YAW] = 0; f.set_channels(c); }
                if (i == 300) f.set_fault(Fault::Gnss);
                if (i == 350) f.set_radio(false);
                const AircraftState &s = f.aircraft().state;
                const Estimator &e = f.autopilot().estimator;
                std::printf("%d %u %d %.17g %.17g %.17g %.17g %.17g %.17g %.9g %.9g %.9g %.9g %.9g %.17g %.17g %d\n",
                            static_cast<int>(airframe), seed, i, s.position.x, s.position.y, s.position.z, s.attitude.w,
                            s.rates.x, s.energy_used, static_cast<double>(e.roll), static_cast<double>(e.pitch),
                            static_cast<double>(e.yaw), static_cast<double>(e.state.wind_north),
                            static_cast<double>(e.state.position.z), f.controls().elevator, f.controls().throttle,
                            static_cast<int>(f.supervisor().mode));
            }
        }
    }
}
