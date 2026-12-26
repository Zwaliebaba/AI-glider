// Review D: flies the scenarios of simulator/tests/autopilot_test.cpp on the patched copies and
// measures more than the test does. The sequence of calls in holds() is that of the test, so with
// no error injected the numbers are those of `autopilot_test -v`.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

#include "flight.h"
#include "inject.h"

inline double true_roll(const Flight &f) { return rad_to_deg(quat_roll(f.aircraft().state.attitude)); }
inline double rel_height(const Flight &f) { return f.height() - Flight::kLaunchHeight; }
inline double cruise_of(const Flight &f) { return f.autopilot().controller.config.cruise_speed; }
inline double wrap_deg(double a) {
    while (a > 180) a -= 360;
    while (a < -180) a += 360;
    return a;
}

// Throws the glider and climbs by hand to 30 m, then turns the auto switch on. As in the test.
inline Channels sticks_after_climb(Flight &flight) {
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

struct Stat {
    double low = 1e9, high = -1e9, sum = 0, squares = 0;
    int count = 0;
    void add(double v) {
        low = std::min(low, v), high = std::max(high, v);
        sum += v, squares += v * v, ++count;
    }
    double mean() const { return count ? sum / count : 0; }
    double rms() const { return count ? std::sqrt(squares / count) : 0; }
    double sd() const { const double m = mean(); return count ? std::sqrt(std::max(0.0, squares / count - m * m)) : 0; }
    double peak() const { return std::max(std::fabs(low), std::fabs(high)); }
};

// What one stretch of flight looked like, sampled at 50 Hz as in the test.
struct Watch {
    Stat height, speed, bank;                 // true values; height above the hand
    Stat tilt_error;                          // deg, roll and pitch estimate together (as the test)
    Stat roll_error, pitch_error, yaw_error;  // deg, estimate minus truth
    Stat height_error;                        // m, estimate minus truth
    Stat speed_error;                         // m/s, estimated airspeed minus true airspeed
    Stat position_error;                      // m, horizontal
    Stat wind_error;                          // m/s, horizontal, against the true wind at the glider
    Stat wind_north_error, wind_east_error;
    Stat climb_error;                         // m/s, estimated climb minus true climb
    Stat roll_rate, pitch_rate, yaw_rate;     // deg/s, true
    Stat elevator, aileron, rudder, throttle; // deg of surface, throttle 0..1, true positions
    Stat est_speed;                           // m/s as the flight software sees it
    bool flew_to_the_end = true;
};

inline void sample(Flight &flight, Watch &w) {
    const AircraftState &s = flight.aircraft().state;
    const Estimator &e = flight.autopilot().estimator;
    w.height.add(rel_height(flight));
    w.speed.add(flight.airspeed());
    w.bank.add(true_roll(flight));
    const double dr = rad_to_deg(static_cast<double>(e.roll) - quat_roll(s.attitude));
    const double dp = rad_to_deg(static_cast<double>(e.pitch) - quat_pitch(s.attitude));
    w.tilt_error.add(std::hypot(dr, dp));
    w.roll_error.add(dr);
    w.pitch_error.add(dp);
    w.yaw_error.add(wrap_deg(rad_to_deg(static_cast<double>(e.yaw) - quat_yaw(s.attitude))));
    w.height_error.add(static_cast<double>(estimator_height(&e)) - rel_height(flight));
    w.speed_error.add(static_cast<double>(estimator_airspeed_now(&e)) - flight.airspeed());
    w.est_speed.add(static_cast<double>(estimator_airspeed_now(&e)));
    w.position_error.add(std::hypot(static_cast<double>(e.state.position.x) - s.position.x,
                                    static_cast<double>(e.state.position.y) - s.position.y));
    const Vec3 wind = flight.wind();
    w.wind_north_error.add(static_cast<double>(e.state.wind_north) - wind.x);
    w.wind_east_error.add(static_cast<double>(e.state.wind_east) - wind.y);
    w.wind_error.add(std::hypot(static_cast<double>(e.state.wind_north) - wind.x, static_cast<double>(e.state.wind_east) - wind.y));
    w.climb_error.add(-static_cast<double>(e.state.velocity.z) + s.velocity.z);
    w.roll_rate.add(rad_to_deg(s.rates.x));
    w.pitch_rate.add(rad_to_deg(s.rates.y));
    w.yaw_rate.add(rad_to_deg(s.rates.z));
    w.elevator.add(rad_to_deg(flight.controls().elevator));
    w.aileron.add(rad_to_deg(flight.controls().aileron));
    w.rudder.add(rad_to_deg(flight.controls().rudder));
    w.throttle.add(flight.controls().throttle);
}

inline Watch watch(Flight &flight, double seconds) {
    Watch w;
    for (int i = 0; i < seconds * 50; ++i) {
        if (flight.phase() != Phase::Flying) {
            w.flew_to_the_end = false;
            break;
        }
        flight.advance(0.02);
        sample(flight, w);
    }
    return w;
}

// The result of the test's "holds" flight: level for 60 s, then a circle for 60 s.
struct Holds {
    bool flies = false, still_flying = false, circles = false, climbs = false, takes_over = false;
    Watch level, circle;
    double target = 0, bank_target = 0, cruise = 0, wind = 0;
    int failed = 0;            // bands of the test that this flight misses
    std::string failed_names;
    SupervisorMode mode_after_level = MODE_WAITING, mode_after_circle = MODE_WAITING;
    bool airspeed_failed = false;
    Phase phase_end = Phase::Flying;
};

inline void band(Holds &h, const char *name, double value, double low, double high) {
    if (value >= low && value <= high) return;
    ++h.failed;
    char text[96];
    std::snprintf(text, sizeof text, "%s=%.2f[%g,%g] ", name, value, low, high);
    h.failed_names += text;
}

using Hook = std::function<void(Flight &)>;

// `at_level` runs when the 60 s of level flight begin, `at_circle` when the 60 s of circling begin.
inline Holds holds(Airframe airframe, double wind, unsigned seed, const Hook &at_level = nullptr,
                   const Hook &at_circle = nullptr, const Hook &at_engage = nullptr) {
    Holds h;
    Flight f(seed);
    f.set_airframe(airframe);
    f.set_wind(wind);
    Channels c = sticks_after_climb(f);
    f.set_channels(c);
    if (at_engage) at_engage(f);
    f.advance(0.1);
    h.flies = f.supervisor().mode == MODE_AUTOPILOT;
    f.advance(15);
    h.target = static_cast<double>(f.autopilot().target.height);
    h.cruise = cruise_of(f);
    h.wind = wind;
    if (at_level) at_level(f);
    h.level = watch(f, 60);
    h.still_flying = f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT;
    h.mode_after_level = f.supervisor().mode;

    const double gust = wind;
    const Watch &w = h.level;
    if (!h.flies) band(h, "autopilot-flies", 0, 1, 1);
    if (!h.still_flying) band(h, "still-flying", 0, 1, 1);
    band(h, "level-h-low", w.height.low - h.target, -2.5 - 0.5 * gust, 2.5);
    band(h, "level-h-high", w.height.high - h.target, -2.5, 2.5 + 0.5 * gust);
    band(h, "level-v-low", w.speed.low / h.cruise, 0.85 - 0.06 * gust, 1.1);
    band(h, "level-v-high", w.speed.high / h.cruise, 0.9, 1.15 + 0.08 * gust);
    band(h, "level-bank-left", w.bank.low, -5 - 2 * gust, 5);
    band(h, "level-bank-right", w.bank.high, -5, 5 + 2 * gust);
    band(h, "est-attitude", w.tilt_error.high, 0, 4 + 0.5 * gust);
    band(h, "est-speed", w.speed_error.peak(), 0, 0.9 + 0.35 * gust);
    band(h, "est-height", w.height_error.peak(), 0, 2.5);
    band(h, "est-position", w.position_error.high, 0, 7);

    // Right stick for a moment, then a circle without hands.
    c[ROLL] = c[YAW] = 0.35;
    f.set_channels(c);
    int guard = 0;
    while (f.autopilot().target.bank < radians(20) && ++guard < 1000) f.advance(0.02);
    c[ROLL] = c[YAW] = 0;
    f.set_channels(c);
    f.advance(8);
    if (at_circle) at_circle(f);
    h.circle = watch(f, 60);
    h.circles = f.phase() == Phase::Flying;
    h.mode_after_circle = f.supervisor().mode;
    h.bank_target = static_cast<double>(degrees(f.autopilot().target.bank));
    const Watch &k = h.circle;
    if (!h.circles) band(h, "circles", 0, 1, 1);
    band(h, "circle-bank-least", k.bank.low - h.bank_target, -5 - 2.5 * gust, 5);
    band(h, "circle-bank-most", k.bank.high - h.bank_target, -5, 5 + 2.5 * gust);
    band(h, "circle-h-low", k.height.low - h.target, -3 - 0.5 * gust, 3);
    band(h, "circle-h-high", k.height.high - h.target, -3, 3 + 0.5 * gust);
    band(h, "circle-attitude", k.tilt_error.high, 0, 4 + 0.7 * gust);

    // Stick back: climb.
    c[PITCH] = -0.35;
    f.set_channels(c);
    f.advance(5);
    c[PITCH] = 0;
    f.set_channels(c);
    f.advance(15);
    h.climbs = rel_height(f) > h.target + 2;
    if (!h.climbs) band(h, "stick-back-climbs", 0, 1, 1);

    c[AUTOPILOT] = -1;
    f.set_channels(c);
    f.advance(0.1);
    h.takes_over = f.supervisor().mode == MODE_PILOT;
    if (!h.takes_over) band(h, "pilot-takes-over", 0, 1, 1);
    h.airspeed_failed = f.autopilot().estimator.sensor[SENSOR_AIRSPEED].failed;
    h.phase_end = f.phase();
    return h;
}

// Worst values over a set of "holds" flights.
struct Worst {
    int flights = 0, failed_flights = 0, failed_bands = 0;
    std::string names;
    Stat level_tilt, circle_tilt, level_tilt_rms, circle_tilt_rms, level_yaw, circle_yaw;
    Stat level_height_error, circle_height_error, level_speed_error, circle_speed_error;
    Stat level_wind_error, circle_wind_error, level_wind_rms, circle_wind_rms;
    Stat level_speed_low, level_speed_high, level_speed_mean, circle_speed_low, circle_speed_mean;
    Stat level_h_low, level_h_high, circle_h_low, circle_h_high;
    Stat level_bank_low, level_bank_high, level_bank_mean, circle_bank_low, circle_bank_high;
    Stat level_pitch_rate_sd, level_roll_rate_sd, level_elevator_sd, level_rudder_sd, level_aileron_sd, level_position;
    Stat level_throttle_mean, circle_throttle_mean;
    void add(const Holds &h) {
        ++flights;
        if (h.failed) ++failed_flights;
        failed_bands += h.failed;
        if (h.failed && names.size() < 600) names += h.failed_names;
        level_tilt.add(h.level.tilt_error.high), circle_tilt.add(h.circle.tilt_error.high);
        level_tilt_rms.add(h.level.tilt_error.rms()), circle_tilt_rms.add(h.circle.tilt_error.rms());
        level_yaw.add(h.level.yaw_error.peak()), circle_yaw.add(h.circle.yaw_error.peak());
        level_height_error.add(h.level.height_error.peak()), circle_height_error.add(h.circle.height_error.peak());
        level_speed_error.add(h.level.speed_error.peak()), circle_speed_error.add(h.circle.speed_error.peak());
        level_wind_error.add(h.level.wind_error.high), circle_wind_error.add(h.circle.wind_error.high);
        level_wind_rms.add(h.level.wind_error.rms()), circle_wind_rms.add(h.circle.wind_error.rms());
        level_speed_low.add(h.level.speed.low / h.cruise), level_speed_high.add(h.level.speed.high / h.cruise);
        level_speed_mean.add(h.level.speed.mean() / h.cruise);
        circle_speed_low.add(h.circle.speed.low / h.cruise), circle_speed_mean.add(h.circle.speed.mean() / h.cruise);
        level_h_low.add(h.level.height.low - h.target), level_h_high.add(h.level.height.high - h.target);
        circle_h_low.add(h.circle.height.low - h.target), circle_h_high.add(h.circle.height.high - h.target);
        level_bank_low.add(h.level.bank.low), level_bank_high.add(h.level.bank.high), level_bank_mean.add(h.level.bank.mean());
        circle_bank_low.add(h.circle.bank.low - h.bank_target), circle_bank_high.add(h.circle.bank.high - h.bank_target);
        level_pitch_rate_sd.add(h.level.pitch_rate.sd()), level_roll_rate_sd.add(h.level.roll_rate.sd());
        level_elevator_sd.add(h.level.elevator.sd()), level_rudder_sd.add(h.level.rudder.sd()), level_aileron_sd.add(h.level.aileron.sd());
        level_position.add(h.level.position_error.high);
        level_throttle_mean.add(h.level.throttle.mean()), circle_throttle_mean.add(h.circle.throttle.mean());
    }
};

inline const char *name_of(Airframe a) { return a == Airframe::Span50 ? "50cm" : "EasyStar"; }

// Flies seeds 1..seeds at each wind, as the test does, and returns the worst of all.
inline Worst sweep(Airframe airframe, const std::vector<double> &winds, unsigned seeds, const Hook &at_level = nullptr,
                   const Hook &at_circle = nullptr, const Hook &at_engage = nullptr) {
    Worst worst;
    for (const double wind : winds) {
        for (unsigned seed = 1; seed <= seeds; ++seed) worst.add(holds(airframe, wind, seed, at_level, at_circle, at_engage));
    }
    return worst;
}

inline void header() {
    std::printf("%-34s %-8s %5s | %6s %6s | %6s %6s | %5s %5s | %5s %5s | %5s %5s | %6s %6s %6s | %6s %6s | %s\n", "case", "airframe",
                "fail", "tiltL", "tiltC", "yawL", "yawC", "hErr", "vErr", "windL", "windC", "vLow", "vMean", "hLow", "hHigh",
                "bankL", "qSD", "elevSD", "bands missed (flights failed/flown)");
}

// One line: worst over the flights. tilt = largest attitude error (deg), yaw = largest heading
// error (deg), hErr = largest height error (m), vErr = largest airspeed error (m/s), wind = largest
// wind error (m/s), vLow and vMean = true airspeed as a share of cruise in level flight, hLow and
// hHigh = true height against the target (m), bankL = largest bank in level flight (deg), qSD and
// elevSD = standard deviation of pitch rate (deg/s) and elevator (deg) in level flight.
inline void line(const char *name, Airframe airframe, const Worst &w) {
    std::printf("%-34s %-8s %2d/%2d | %6.2f %6.2f | %6.1f %6.1f | %5.2f %5.2f | %5.2f %5.2f | %5.3f %5.3f | %6.2f %6.2f %6.2f | %6.2f %6.2f | %d: %s\n",
                name, name_of(airframe), w.failed_flights, w.flights, w.level_tilt.high, w.circle_tilt.high, w.level_yaw.high,
                w.circle_yaw.high, std::max(w.level_height_error.high, w.circle_height_error.high),
                std::max(w.level_speed_error.high, w.circle_speed_error.high), w.level_wind_error.high, w.circle_wind_error.high,
                w.level_speed_low.low, w.level_speed_mean.mean(), std::min(w.level_h_low.low, w.circle_h_low.low),
                std::max(w.level_h_high.high, w.circle_h_high.high), std::max(-w.level_bank_low.low, w.level_bank_high.high),
                w.level_pitch_rate_sd.high, w.level_elevator_sd.high, w.failed_bands, w.names.substr(0, 330).c_str());
    std::fflush(stdout);
}

// The test's "broken_sensor" flight (seed 11, wind 2 m/s there): level with the autopilot for 20 s,
// then `break_it` runs and the next 60 s are watched.
struct Broken {
    Watch watch;
    bool flying = false, autopilot = false;
    bool ok[SENSOR_COUNT] = {}, failed[SENSOR_COUNT] = {};
    AutopilotStatus status = AUTOPILOT_READY;
    SupervisorMode mode = MODE_WAITING;
    Phase phase = Phase::Flying;
    double seconds_to_fallback = -1;  // from the fault to the supervisor's fallback, -1 = never
    double seconds_flagged[SENSOR_COUNT] = {-1, -1, -1, -1};  // from the fault until the estimator stops using it
    double target = 0, cruise = 0;
    int missed = 0;
    std::string missed_names;
};

// With `circle` the glider first enters the test's 20 degree circle, and the fault comes 8 s later.
inline Broken broken(Airframe airframe, unsigned seed, double wind, const Hook &break_it, double seconds = 60, bool circle = false) {
    Broken b;
    Flight f(seed);
    f.set_airframe(airframe);
    f.set_wind(wind);
    Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(20);
    b.target = static_cast<double>(f.autopilot().target.height);
    b.cruise = cruise_of(f);
    if (circle) {
        c[ROLL] = c[YAW] = 0.35;
        f.set_channels(c);
        int guard = 0;
        while (f.autopilot().target.bank < radians(20) && ++guard < 1000) f.advance(0.02);
        c[ROLL] = c[YAW] = 0;
        f.set_channels(c);
        f.advance(8);
    }
    if (break_it) break_it(f);
    for (int i = 0; i < seconds * 50; ++i) {
        if (f.phase() != Phase::Flying) {
            b.watch.flew_to_the_end = false;
            break;
        }
        f.advance(0.02);
        sample(f, b.watch);
        const Estimator &e = f.autopilot().estimator;
        for (int k = 0; k < SENSOR_COUNT; ++k) {
            if (b.seconds_flagged[k] < 0 && !estimator_sensor_ok(&e, static_cast<Sensor>(k))) b.seconds_flagged[k] = (i + 1) * 0.02;
        }
        if (b.seconds_to_fallback < 0 && f.supervisor().mode == MODE_FALLBACK) b.seconds_to_fallback = (i + 1) * 0.02;
    }
    const Estimator &e = f.autopilot().estimator;
    for (int k = 0; k < SENSOR_COUNT; ++k) {
        b.ok[k] = estimator_sensor_ok(&e, static_cast<Sensor>(k));
        b.failed[k] = e.sensor[k].failed;
    }
    b.status = f.autopilot().status;
    b.mode = f.supervisor().mode;
    b.phase = f.phase();
    b.flying = f.phase() == Phase::Flying;
    b.autopilot = b.flying && f.supervisor().mode == MODE_AUTOPILOT;
    const auto miss = [&b](const char *name, double value, double low, double high) {
        if (value >= low && value <= high) return;
        ++b.missed;
        char text[96];
        std::snprintf(text, sizeof text, "%s=%.2f[%g,%g] ", name, value, low, high);
        b.missed_names += text;
    };
    // The bands of the test for a flight that should go on.
    if (!b.autopilot) miss("keeps-flying", 0, 1, 1);
    miss("v-low", b.watch.speed.low / b.cruise, 0.7, 1.1);
    miss("v-high", b.watch.speed.high / b.cruise, 0.9, 1.35);
    miss("h-range", b.watch.height.high - b.watch.height.low, 0, 9);
    miss("bank", std::max(-b.watch.bank.low, b.watch.bank.high), 0, 15);
    miss("attitude", b.watch.tilt_error.high, 0, 8);
    return b;
}

inline void broken_header() {
    std::printf("%-40s %-8s | %-9s %-5s | %5s %5s %5s | %6s %6s | %5s %5s %5s | %5s %5s | %-22s | %s\n", "case", "airframe", "mode", "phase",
                "vLow", "vHigh", "vEst", "hLow", "hHigh", "tilt", "bank", "wind", "hErr", "fallb", "flagged after s G/B/A/C", "bands of the test missed");
}

// vLow, vHigh: true airspeed as a share of cruise. vEst: mean airspeed the software believes, same
// share. hLow, hHigh: true height against the target, m. tilt: largest attitude error, deg. bank:
// largest true bank, deg. wind: largest wind error, m/s. hErr: largest height error, m. fallb:
// seconds from the fault to the supervisor's fallback (-1 = never). flagged: seconds from the fault
// until the estimator stops trusting GNSS / barometer / airspeed / compass (-1 = never).
inline void broken_line(const char *name, Airframe a, const Broken &b) {
    const char *phase = b.phase == Phase::Flying ? "fly" : b.phase == Phase::Landed ? "land" : "CRASH";
    char flagged[64];
    std::snprintf(flagged, sizeof flagged, "%.1f/%.1f/%.1f/%.1f%s", b.seconds_flagged[0], b.seconds_flagged[1], b.seconds_flagged[2],
                  b.seconds_flagged[3], b.failed[SENSOR_AIRSPEED] ? " A-latched" : "");
    std::printf("%-40s %-8s | %-9s %-5s | %5.2f %5.2f %5.2f | %6.1f %6.1f | %5.1f %5.1f %5.2f | %5.1f %5.1f | %-22s | %d: %s\n", name, name_of(a),
                supervisor_mode_name(b.mode), phase, b.watch.speed.low / b.cruise, b.watch.speed.high / b.cruise,
                b.watch.est_speed.mean() / b.cruise, b.watch.height.low - b.target, b.watch.height.high - b.target, b.watch.tilt_error.high,
                std::max(-b.watch.bank.low, b.watch.bank.high), b.watch.wind_error.high, b.watch.height_error.peak(), b.seconds_to_fallback,
                flagged, b.missed, b.missed_names.c_str());
    std::fflush(stdout);
}

// The test's "rescues" flight: the pilot holds rudder until the bank passes 50 degrees, then
// switches the autopilot on. Seed 13 and wind 2 m/s there.
struct Rescue {
    bool recovered = false;
    double bank_at_switch = 0, largest_bank_after_4s = 0, height_lost = 0;
    double peak_rate = 0;       // deg/s, largest true body rate on any axis during entry and rescue
    double peak_g = 0;          // largest true specific force on any axis, in g
    double lowest_speed = 0, highest_speed = 0;  // m/s true
    double tilt_error = 0;      // deg, largest during the rescue
    int missed = 0;
};

inline Rescue rescue(Airframe airframe, double yaw_stick, unsigned seed = 13, double wind = 2) {
    Rescue r;
    Flight f(seed);
    f.set_airframe(airframe);
    f.set_wind(wind);
    Channels c = sticks_after_climb(f);
    c[AUTOPILOT] = -1;
    c[YAW] = c[ROLL] = yaw_stick;
    f.set_channels(c);
    Vec3 last_velocity = f.aircraft().state.velocity;
    Stat speed;
    const auto peaks = [&](double seconds) {
        for (int i = 0; i < seconds * 1000 && f.phase() == Phase::Flying; ++i) {
            f.advance(0.001);
            const AircraftState &s = f.aircraft().state;
            const Vec3 felt = quat_unrotate(s.attitude, vec3_sub(vec3_scale(vec3_sub(s.velocity, last_velocity), 1000), vec3(0, 0, SIM_GRAVITY)));
            last_velocity = s.velocity;
            r.peak_g = std::max({r.peak_g, std::fabs(felt.x) / SIM_GRAVITY, std::fabs(felt.y) / SIM_GRAVITY, std::fabs(felt.z) / SIM_GRAVITY});
            r.peak_rate = std::max({r.peak_rate, std::fabs(rad_to_deg(s.rates.x)), std::fabs(rad_to_deg(s.rates.y)), std::fabs(rad_to_deg(s.rates.z))});
            speed.add(f.airspeed());
        }
    };
    int guard = 0;
    while (std::fabs(true_roll(f)) < 50 && f.phase() == Phase::Flying && ++guard < 3000) peaks(0.02);
    r.bank_at_switch = true_roll(f);
    const double start = f.height();
    c[AUTOPILOT] = 1;
    c[YAW] = c[ROLL] = 0;
    f.set_channels(c);
    Stat height, tilt;
    for (int i = 0; i < 4 * 50; ++i) {
        peaks(0.02);
        height.add(f.height());
        const AircraftState &s = f.aircraft().state;
        const Estimator &e = f.autopilot().estimator;
        tilt.add(rad_to_deg(std::hypot(static_cast<double>(e.roll) - quat_roll(s.attitude), static_cast<double>(e.pitch) - quat_pitch(s.attitude))));
    }
    const Watch w = watch(f, 20);
    r.recovered = f.supervisor().mode == MODE_AUTOPILOT && f.phase() == Phase::Flying;
    r.largest_bank_after_4s = std::max(-w.bank.low, w.bank.high);
    // The test measures the height lost from the 20 s after the first 4 s; here the first 4 s count too.
    r.height_lost = start - std::min(height.low, w.height.low + Flight::kLaunchHeight);
    r.lowest_speed = std::min(speed.low, w.speed.low), r.highest_speed = std::max(speed.high, w.speed.high);
    r.tilt_error = std::max(tilt.high, w.tilt_error.high);
    const double test_height_lost = start - (w.height.low + Flight::kLaunchHeight);
    if (!r.recovered) ++r.missed;
    if (r.largest_bank_after_4s < 20 || r.largest_bank_after_4s > 40) ++r.missed;
    if (test_height_lost < -5 || test_height_lost > 15) ++r.missed;
    return r;
}

inline void rescue_line(const char *name, Airframe a, const Rescue &r) {
    std::printf("%-40s %-8s | %s from %6.1f deg | bank after 4 s %5.1f | height lost %5.1f m | speed %4.1f..%4.1f m/s | peak rate %5.0f deg/s, %4.1f g | attitude error %5.1f deg | bands missed %d\n",
                name, name_of(a), r.recovered ? "recovered" : "NOT RECOV", r.bank_at_switch, r.largest_bank_after_4s, r.height_lost, r.lowest_speed,
                r.highest_speed, r.peak_rate, r.peak_g, r.tilt_error, r.missed);
    std::fflush(stdout);
}
