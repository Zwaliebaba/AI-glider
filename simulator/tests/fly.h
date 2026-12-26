// What the tests of the flight software share.
#pragma once

#include <cstdio>

#include "flight.h"

inline int failures = 0;
inline bool verbose = false;

inline void between(const char *what, double value, double low, double high) {
    const bool ok = value >= low && value <= high;
    if (!ok) ++failures;
    if (!ok || verbose) std::printf("  %-4s %-46s %8.3f  [%g, %g]\n", ok ? "ok" : "FAIL", what, value, low, high);
}

inline void check(const char *what, bool ok) { between(what, ok ? 1 : 0, 1, 1); }

inline double roll(const Flight &f) { return rad_to_deg(quat_roll(f.aircraft().state.attitude)); }
// The flight computer counts height from the pilot's hand.
inline double height(const Flight &f) { return f.height() - Flight::kLaunchHeight; }
inline bool landed_softly(const Flight &f) { return f.phase() == Phase::Landed && f.touchdown().sink < 2; }
inline double cruise(const Flight &f) { return f.autopilot().controller.config.cruise_speed; }

// Throws the glider and climbs by hand to 30 m, then turns the auto switch on.
inline Channels sticks_after_climb(Flight &flight, double seconds_in_hand = 3) {
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    flight.set_channels(c);
    flight.advance(seconds_in_hand);
    const double power = flight.airframe() == Airframe::Span50 ? 1 : 0.7;
    const double heading = quat_yaw(flight.aircraft().state.attitude);
    c[ARM] = 1;
    flight.set_channels(c);
    flight.advance(0.1);
    flight.launch();
    while (flight.height() < 30 && flight.seconds_flown() < 60 && flight.phase() == Phase::Flying) {
        const AircraftState &s = flight.aircraft().state;
        c[THROTTLE] = power;
        c[YAW] = clamp(-0.4 * std::remainder(quat_yaw(s.attitude) - heading, 2 * SIM_PI) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
        c[PITCH] = clamp(quat_pitch(s.attitude) - 0.15 + 0.1 * s.rates.y, -0.5, 0.5);
        flight.set_channels(c);
        flight.advance(0.02);
    }
    c[YAW] = c[PITCH] = 0;
    c[THROTTLE] = 0.2;
    c[AUTOPILOT] = 1;
    return c;
}
