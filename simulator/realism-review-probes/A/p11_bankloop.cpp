// p11: the autopilot's bank loop on the whole simulated flight (wind, sensors, supervisor, real
// flight software), with the flight model taken from aircraft_var.c and its KN_* switches.
// Same procedure as holds() in simulator/tests/autopilot_test.cpp, reduced to the bank numbers:
// climb by hand to 30 m, autopilot on, 15 s, watch 60 s level; then a 20 deg circle, 8 s, watch 60 s.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include "flight.h"

static double roll(const Flight &f) { return rad_to_deg(quat_roll(f.aircraft().state.attitude)); }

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

struct Range {
    double low = 1e9, high = -1e9;
    void add(double v) { low = std::min(low, v), high = std::max(high, v); }
};

static void run(Airframe airframe, double wind, unsigned seed) {
    Flight f(seed);
    f.set_airframe(airframe);
    f.set_wind(wind);
    Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(0.1);
    const bool engaged = f.supervisor().mode == MODE_AUTOPILOT;
    f.advance(15);
    Range level, circle, rate;
    for (int i = 0; i < 60 * 50 && f.phase() == Phase::Flying; ++i) {
        f.advance(0.02);
        level.add(roll(f));
        rate.add(rad_to_deg(f.aircraft().state.rates.x));
    }
    c[ROLL] = c[YAW] = 0.35;
    f.set_channels(c);
    int guard = 0;
    while (f.autopilot().target.bank < 20 * 3.14159265f / 180 && ++guard < 2000) f.advance(0.02);
    c[ROLL] = c[YAW] = 0;
    f.set_channels(c);
    f.advance(8);
    const double bank = f.autopilot().target.bank * 180 / 3.14159265;
    for (int i = 0; i < 60 * 50 && f.phase() == Phase::Flying; ++i) {
        f.advance(0.02);
        circle.add(roll(f) - bank);
    }
    std::printf("  %-8s wind %.0f seed %u: engaged %d | level bank %+7.2f..%+7.2f deg (band -%g..+%g), roll rate %+6.1f..%+6.1f deg/s | circle bank error %+7.2f..%+7.2f deg (band +-%g) | %s\n",
                airframe == Airframe::Span50 ? "50 cm" : "EasyStar", wind, seed, engaged, level.low, level.high, 5 + 2 * wind, 5 + 2 * wind, rate.low,
                rate.high, circle.low, circle.high, 5 + 2.5 * wind,
                f.phase() == Phase::Flying ? "flying" : f.phase() == Phase::Landed ? "landed" : "CRASHED");
}

int main(int argc, char **argv) {
    const bool both = argc > 1;
    for (double wind : {0.0, 2.0, 4.0}) {
        run(Airframe::Span50, wind, 1);
        if (both) run(Airframe::EasyStar, wind, 1);
    }
    return 0;
}
