// Probe C12: is the result of probe C6 (the hands-off throw fails in wind) a property of the repository's
// gust model? The same scenario under three atmospheres, patched build:
//   repo    = the repository's gusts (model 0, identical code path and random numbers)
//   steady  = the mean wind profile alone, no gusts at all (model 1 with intensity zero)
//   MIL     = MIL-F-8785C low-altitude Dryden gusts with the roll gust and the tail delay (model 3)
//   hands_off_models seeds wait
#include <cstdio>
#include <cstdlib>
#include <cmath>

#include "flight.h"

int main(int count, char **arguments) {
    const int seeds = count > 1 ? std::atoi(arguments[1]) : 50;
    const double wait = count > 2 ? std::atof(arguments[2]) : 1;
    std::printf("atmosphere,airframe,wind,seed,end,time,distance,sink,airspeed,roll,pitch,point\n");
    const char *names[] = {"repo", "steady", "MIL"};
    for (int atmosphere = 0; atmosphere < 3; ++atmosphere) {
        for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar}) {
            for (const double wind : {0.0, 1.0, 2.0, 3.0, 4.0}) {
                for (int seed = 1; seed <= (atmosphere == 1 ? 1 : seeds); ++seed) {
                    Flight flight(static_cast<unsigned>(seed));
                    if (atmosphere == 1) flight.patch.wind_model = 1, flight.patch.sigma_scale = 0;
                    if (atmosphere == 2) flight.patch.wind_model = 3;
                    flight.set_airframe(airframe);
                    flight.set_wind(wind);
                    Channels c{};
                    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
                    flight.set_channels(c);
                    flight.advance(wait);
                    flight.launch();
                    flight.advance(20);
                    const Touchdown t = flight.touchdown();
                    std::printf("%s,%s,%.0f,%d,%s,%.2f,%.2f,%.3f,%.2f,%.1f,%.1f,%d\n", names[atmosphere],
                                airframe == Airframe::Span50 ? "50cm" : "EasyStar", wind, seed,
                                flight.phase() == Phase::Landed ? "landed" : flight.phase() == Phase::Crashed ? "crashed" : "flying",
                                flight.seconds_flown(), t.distance, t.sink, t.airspeed, t.roll_deg, t.pitch_deg, t.point);
                }
            }
        }
    }
    return 0;
}
