// Probe C6: decision D8 ("a hands-off throw lands softly") outside calm air.
// The scenario is hands_off_throw_lands() of simulator/tests/flight_test.cpp with set_wind() added.
// Links against the UNPATCHED library: this is the repository's own model.
//   hands_off_wind seeds wait
// wait: seconds in the hand before the throw. flight_test.cpp waits 1 s; the gusts start at zero when
// the Flight object is made and need about 6 s (three time constants) to reach their steady size.
#include <cstdio>
#include <cstdlib>

#include "flight.h"

int main(int count, char **arguments) {
    const int seeds = count > 1 ? std::atoi(arguments[1]) : 50;
    const double wait = count > 2 ? std::atof(arguments[2]) : 1;
    std::printf("airframe,wind,seed,end,time,distance,sink\n");
    for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar}) {
        for (const double wind : {0.0, 1.0, 2.0, 3.0, 4.0, 6.0}) {
            for (int seed = 1; seed <= seeds; ++seed) {
                Flight flight(static_cast<unsigned>(seed));
                flight.set_airframe(airframe);
                flight.set_wind(wind);
                Channels c{};
                c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
                flight.set_channels(c);
                flight.advance(wait);
                flight.launch();
                flight.advance(20);
                std::printf("%s,%.0f,%d,%s,%.2f,%.2f,%.3f\n", airframe == Airframe::Span50 ? "50cm" : "EasyStar", wind, seed,
                            flight.phase() == Phase::Landed ? "landed" : flight.phase() == Phase::Crashed ? "crashed" : "flying",
                            flight.seconds_flown(), flight.touchdown().distance, flight.touchdown().sink);
            }
        }
    }
    return 0;
}
