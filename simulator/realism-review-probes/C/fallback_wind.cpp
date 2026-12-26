// Probe C11: decision D1 (1 degree of rudder after radio loss, motor off) outside calm air.
// The scenario is radio_loss_glides_down_in_a_turn() of simulator/tests/flight_test.cpp with set_wind()
// and the seed added. Links against the UNPATCHED library: this is the repository's own model.
//   fallback_wind seeds
#include <algorithm>
#include <cstdio>
#include <cstdlib>

#include "flight.h"

namespace {

Channels neutral() {
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    return c;
}

Channels pilot(const Flight &flight, double throttle) {
    const AircraftState &s = flight.aircraft().state;
    Channels c = neutral();
    c[ARM] = 1;
    c[THROTTLE] = throttle;
    c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
    c[PITCH] = clamp(1.0 * (quat_pitch(s.attitude) - 0.15) + 0.1 * s.rates.y, -0.5, 0.5);
    return c;
}

}  // namespace

int main(int count, char **arguments) {
    const int seeds = count > 1 ? std::atoi(arguments[1]) : 20;
    std::printf("airframe,wind,seed,fallback,end,start_height,seconds,mean_sink,touch_sink,fastest_airspeed,worst_bank\n");
    for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar}) {
        for (const double wind : {0.0, 1.0, 2.0, 3.0, 4.0}) {
            for (int seed = 1; seed <= seeds; ++seed) {
                Flight flight(static_cast<unsigned>(seed));
                flight.set_airframe(airframe);
                flight.set_wind(wind);
                flight.set_channels(neutral());
                flight.advance(0.5);
                Channels c = neutral();
                c[ARM] = 1;
                flight.set_channels(c);
                flight.advance(0.1);
                flight.launch();
                while (flight.seconds_flown() < 20 && flight.phase() == Phase::Flying) {
                    flight.set_channels(pilot(flight, 0.6));
                    flight.advance(0.02);
                }
                const double start = flight.height();
                flight.set_fault(Fault::Inertial);
                flight.set_radio(false);
                flight.advance(1);
                const bool fallback = flight.supervisor().mode == MODE_FALLBACK;
                double fastest = 0, bank = 0;
                for (int i = 0; i < 300 * 50 && flight.phase() == Phase::Flying; ++i) {
                    flight.advance(0.02);
                    fastest = std::max(fastest, flight.airspeed());
                    bank = std::max(bank, std::fabs(rad_to_deg(quat_roll(flight.aircraft().state.attitude))));
                }
                std::printf("%s,%.0f,%d,%d,%s,%.1f,%.1f,%.2f,%.2f,%.1f,%.1f\n", airframe == Airframe::Span50 ? "50cm" : "EasyStar", wind, seed,
                            fallback ? 1 : 0, flight.phase() == Phase::Landed ? "landed" : flight.phase() == Phase::Crashed ? "crashed" : "flying",
                            start, flight.seconds_flown() - 21, start / (flight.seconds_flown() - 21), flight.touchdown().sink, fastest, bank);
            }
        }
    }
    return 0;
}
