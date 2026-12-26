// Probe E14: the hands-off throw of flight_test (hands_off_throw_lands), unmodified simulator libraries,
// (a) with a small bank at release in calm air, (b) with the simulator's own wind and gusts, 40 seeds.
// The simulator's rule for a soft landing: sink < 2 m/s, airspeed < 10 m/s, bank < 35 deg, pitch > -25 deg.
// Build (from the repository root): g++ -std=c++20 -O2 -Isimulator/src -Isim/include -Isupervisor/include -Iflight/include
//    $WORK/E/throw_flight.cpp <the four libraries> -lm -o $WORK/E/throw_flight
#include <cmath>
#include <cstdio>
#include "flight.h"

namespace {
Channels neutral() {
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    return c;
}
struct Result { bool landed; double sink, distance, bank, largest; };
Result throw_it(Airframe airframe, unsigned seed, double wind, double bank_deg) {
    Flight f(seed);
    f.set_airframe(airframe);
    f.set_wind(wind);
    f.set_channels(neutral());
    f.advance(1);
    if (bank_deg != 0) const_cast<Aircraft &>(f.aircraft()).state.attitude = quat_from_euler(deg_to_rad(bank_deg), deg_to_rad(3), 0);
    f.launch();
    double largest = 0;
    for (int i = 0; i < 20000 && f.phase() == Phase::Flying; ++i) {
        f.advance(0.001);
        if (f.phase() == Phase::Flying) largest = std::max(largest, std::fabs(rad_to_deg(quat_roll(f.aircraft().state.attitude))));
    }
    return {f.phase() == Phase::Landed, f.touchdown().sink, f.touchdown().distance, rad_to_deg(quat_roll(f.aircraft().state.attitude)), largest};
}
}  // namespace

int main() {
    for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar}) {
        const char *name = airframe == Airframe::Span50 ? "50 cm" : "EasyStar 3";
        std::printf("%s, calm air, bank at release:\n   bank deg   result    sink m/s   distance m   largest bank deg   bank at ground deg\n", name);
        for (const double bank : {0.0, 0.01, 0.1, 1.0, 2.0, 5.0}) {
            const Result r = throw_it(airframe, 1, 0, bank);
            std::printf("   %6.2f    %-8s  %6.2f     %6.2f        %6.1f             %6.1f\n", bank, r.landed ? "landed" : "CRASHED", r.sink, r.distance, r.largest, r.bank);
        }
        for (const double wind : {2.0, 4.0}) {
            int crashed = 0;
            double sink_sum = 0, sink_max = 0, largest_max = 0, dmin = 1e9, dmax = 0;
            const int seeds = 40;
            for (unsigned seed = 1; seed <= seeds; ++seed) {
                const Result r = throw_it(airframe, seed, wind, 0);
                crashed += !r.landed;
                sink_sum += r.sink, sink_max = std::max(sink_max, r.sink), largest_max = std::max(largest_max, r.largest);
                dmin = std::min(dmin, r.distance), dmax = std::max(dmax, r.distance);
            }
            std::printf("%s, thrown level into %.0f m/s of wind with the simulator's gusts, seeds 1..%d: crashed %d of %d; sink mean %.2f, largest %.2f m/s; "
                        "distance %.1f .. %.1f m; largest bank %.1f deg\n", name, wind, seeds, crashed, seeds, sink_sum / seeds, sink_max, dmin, dmax, largest_max);
        }
    }
    return 0;
}
