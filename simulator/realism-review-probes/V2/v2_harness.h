// Verifier 2: the flight of holds() in simulator/tests/autopilot_test.cpp, with the same bands,
// returning which checks fail instead of printing them. Written from the repository's test.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
#include "flight.h"

inline double roll_deg(const Flight &f) { return rad_to_deg(quat_roll(f.aircraft().state.attitude)); }
inline double height_h(const Flight &f) { return f.height() - Flight::kLaunchHeight; }
inline double cruise(const Flight &f) { return f.autopilot().controller.config.cruise_speed; }

inline Channels sticks_after_climb(Flight &flight, double climb_to = 30) {
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    flight.set_channels(c);
    flight.advance(3);
    c[ARM] = 1;
    flight.set_channels(c);
    flight.advance(0.1);
    flight.launch();
    while (flight.height() < climb_to && flight.seconds_flown() < 60 && flight.phase() == Phase::Flying) {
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
struct Stat {
    double n = 0, s = 0, ss = 0;
    void add(double v) { ++n; s += v; ss += v * v; }
    double mean() const { return n ? s / n : 0; }
    double sd() const { return n > 1 ? std::sqrt(std::max(0.0, ss / n - mean() * mean())) : 0; }
    double rms() const { return n ? std::sqrt(ss / n) : 0; }
};
struct Watch {
    Range height, speed, bank;
    Stat bank_s, speed_s, height_s, throttle_s;
    double attitude_error = 0, height_error = 0, speed_error = 0, position_error = 0;
};
inline Watch watch(Flight &flight, double seconds) {
    Watch w;
    for (int i = 0; i < seconds * 50 && flight.phase() == Phase::Flying; ++i) {
        flight.advance(0.02);
        const AircraftState &s = flight.aircraft().state;
        const Estimator &e = flight.autopilot().estimator;
        w.height.add(height_h(flight));
        w.speed.add(flight.airspeed());
        w.bank.add(roll_deg(flight));
        w.bank_s.add(roll_deg(flight)); w.speed_s.add(flight.airspeed()); w.height_s.add(height_h(flight)); w.throttle_s.add(flight.controls().throttle);
        const double tilt = std::hypot(static_cast<double>(e.roll) - quat_roll(s.attitude), static_cast<double>(e.pitch) - quat_pitch(s.attitude));
        w.attitude_error = std::max(w.attitude_error, rad_to_deg(tilt));
        w.height_error = std::max(w.height_error, std::fabs(static_cast<double>(estimator_height(&e)) - height_h(flight)));
        w.speed_error = std::max(w.speed_error, std::fabs(static_cast<double>(estimator_airspeed_now(&e)) - flight.airspeed()));
        w.position_error = std::max(w.position_error, std::hypot(static_cast<double>(e.state.position.x) - s.position.x,
                                                                static_cast<double>(e.state.position.y) - s.position.y));
    }
    return w;
}

struct HoldsResult {
    std::vector<std::string> failed;
    Watch level, circle;
    double target = 0;
    bool lost = false;  // not flying under the autopilot at the end of the level or circle part
    int fails() const { return static_cast<int>(failed.size()); }
};

// The flight is prepared by the caller (seed, airframe, wind, hooks). `before_engage` may be null.
inline HoldsResult holds_run(Flight &f, double wind) {
    HoldsResult r;
    auto between = [&](const char *what, double v, double lo, double hi) { if (!(v >= lo && v <= hi)) r.failed.push_back(what); };
    auto check = [&](const char *what, bool ok) { if (!ok) r.failed.push_back(what); };
    Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(0.1);
    check("autopilot flies", f.supervisor().mode == MODE_AUTOPILOT);
    f.advance(15);
    const double target = static_cast<double>(f.autopilot().target.height);
    r.target = target;
    Watch w = watch(f, 60);
    r.level = w;
    const bool flying1 = f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT;
    check("still flying", flying1);
    if (!flying1) r.lost = true;
    const double gust = wind;
    between("level: lowest height", w.height.low - target, -2.5 - 0.5 * gust, 2.5);
    between("level: highest height", w.height.high - target, -2.5, 2.5 + 0.5 * gust);
    between("level: lowest speed", w.speed.low / cruise(f), 0.85 - 0.06 * gust, 1.1);
    between("level: highest speed", w.speed.high / cruise(f), 0.9, 1.15 + 0.08 * gust);
    between("level: bank left", w.bank.low, -5 - 2 * gust, 5);
    between("level: bank right", w.bank.high, -5, 5 + 2 * gust);
    between("estimate: attitude", w.attitude_error, 0, 4 + 0.5 * gust);
    between("estimate: speed", w.speed_error, 0, 0.9 + 0.35 * gust);
    between("estimate: height", w.height_error, 0, 2.5);
    between("estimate: position", w.position_error, 0, 7);

    c[ROLL] = c[YAW] = 0.35;
    f.set_channels(c);
    int guard = 0;
    while (f.autopilot().target.bank < radians(20) && guard++ < 500) f.advance(0.02);
    c[ROLL] = c[YAW] = 0;
    f.set_channels(c);
    f.advance(8);
    w = watch(f, 60);
    r.circle = w;
    check("circles", f.phase() == Phase::Flying);
    if (f.phase() != Phase::Flying) r.lost = true;
    const double bank = degrees(f.autopilot().target.bank);
    between("circle: least bank", w.bank.low - bank, -5 - 2.5 * gust, 5);
    between("circle: most bank", w.bank.high - bank, -5, 5 + 2.5 * gust);
    between("circle: lowest height", w.height.low - target, -3 - 0.5 * gust, 3);
    between("circle: highest height", w.height.high - target, -3, 3 + 0.5 * gust);
    between("circle: attitude error", w.attitude_error, 0, 4 + 0.7 * gust);

    c[PITCH] = -0.35;
    f.set_channels(c);
    f.advance(5);
    c[PITCH] = 0;
    f.set_channels(c);
    f.advance(15);
    check("stick back climbs", height_h(f) > target + 2);
    c[AUTOPILOT] = -1;
    f.set_channels(c);
    f.advance(0.1);
    check("pilot takes over", f.supervisor().mode == MODE_PILOT);
    return r;
}

// The 15 flights of holds() for one airframe: prints one line and returns the number of flights with a failed check.
template <class Setup>
int holds15(const char *label, Airframe af, Setup setup, bool list = true) {
    int flights_failed = 0, checks_failed = 0, lost = 0;
    std::string names;
    Stat bank_w4, speed_w4;
    for (double wind : {0.0, 2.0, 4.0}) {
        for (unsigned seed = 1; seed <= 5; ++seed) {
            Flight f(seed);
            f.set_airframe(af);
            f.set_wind(wind);
            setup(f);
            HoldsResult r = holds_run(f, wind);
            if (r.fails()) ++flights_failed;
            checks_failed += r.fails();
            if (r.lost) ++lost;
            if (wind == 4) { bank_w4.add(r.level.bank_s.sd()); speed_w4.add(r.level.speed_s.sd()); }
            if (list) for (auto &n : r.failed) { char b[96]; std::snprintf(b, sizeof b, " [w%.0f s%u %s]", wind, seed, n.c_str()); names += b; }
        }
    }
    std::printf("%-44s %s: flights failing %2d/15, checks failing %3d, lost %d | level W4: bank sd %.2f deg, speed sd %.2f m/s%s\n", label,
                af == Airframe::Span50 ? "50cm" : "ES  ", flights_failed, checks_failed, lost, bank_w4.mean(), speed_w4.mean(), names.size() > 400 ? (names.substr(0, 400) + " ...").c_str() : names.c_str());
    std::fflush(stdout);
    return flights_failed;
}
