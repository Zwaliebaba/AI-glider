// Verifier 3, claim 2: one whole flight (50 cm, seed 1, wind 4 m/s, autopilot) per compiler.
// Scenario copied from autopilot_test.cpp holds(): climb by hand to 30 m, then auto switch on.
#include <cstdio>
#include <cstdlib>
#include "flight.h"
int main(int argc, char **argv) {
    const unsigned seed = argc > 1 ? static_cast<unsigned>(std::atoi(argv[1])) : 1;
    const double wind = argc > 2 ? std::atof(argv[2]) : 4;
    Flight flight(seed);
    flight.set_airframe(Airframe::Span50);
    flight.set_wind(wind);
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    flight.set_channels(c);
    flight.advance(3);
    c[ARM] = 1;
    flight.set_channels(c);
    flight.advance(0.1);
    flight.launch();
    bool autopilot = false;
    for (int i = 1; i <= 80 * 50 && flight.phase() == Phase::Flying; ++i) {
        if (!autopilot && (flight.height() >= 30 || flight.seconds_flown() >= 60)) {
            c[YAW] = c[PITCH] = 0; c[THROTTLE] = -0.2; c[AUTOPILOT] = 1; autopilot = true;
            std::printf("# autopilot switched on at %.2f s\n", flight.seconds_flown());
        }
        if (!autopilot) {
            const AircraftState &s = flight.aircraft().state;
            c[THROTTLE] = 0.5;
            c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
            c[PITCH] = clamp(quat_pitch(s.attitude) - 0.15 + 0.1 * s.rates.y, -0.5, 0.5);
        }
        flight.set_channels(c);
        flight.advance(0.02);
        if (i % 50 == 0) {
            const AircraftState &s = flight.aircraft().state;
            std::printf("%5.1f %.6f %.6f %.6f %.4f\n", flight.seconds_flown(), s.position.x, s.position.y, s.position.z, flight.airspeed());
        }
    }
}
