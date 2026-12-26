// Flies the real autopilot software on simulated sensors, in wind and with broken sensors.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>

#include "flight.h"

namespace {

int failures = 0;
unsigned g_seed = 0;
const char *g_tag = "";
bool verbose = false;

void between(const char *what, double value, double low, double high) {
    const bool ok = value >= low && value <= high;
    if (!ok) ++failures;
    std::printf("R\t%s\t%u\t%s\t%.6f\t%g\t%g\t%d\n", g_tag, g_seed, what, value, low, high, ok ? 1 : 0);
}

void check(const char *what, bool ok) { between(what, ok ? 1 : 0, 1, 1); }

double roll(const Flight &f) { return rad_to_deg(quat_roll(f.aircraft().state.attitude)); }
// The flight computer counts height from the pilot's hand.
double height(const Flight &f) { return f.height() - Flight::kLaunchHeight; }
double cruise(const Flight &f) { return f.autopilot().controller.config.cruise_speed; }

// Throws the glider and climbs by hand to 30 m, then turns the auto switch on.
Channels sticks_after_climb(Flight &flight) {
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

struct Watch {
    Range height, speed, bank;
    double attitude_error = 0, height_error = 0, speed_error = 0, position_error = 0;
};

Watch watch(Flight &flight, double seconds) {
    Watch w;
    for (int i = 0; i < seconds * 50 && flight.phase() == Phase::Flying; ++i) {
        flight.advance(0.02);
        const AircraftState &s = flight.aircraft().state;
        const Estimator &e = flight.autopilot().estimator;
        w.height.add(height(flight));
        w.speed.add(flight.airspeed());
        w.bank.add(roll(flight));
        const double tilt = std::hypot(static_cast<double>(e.roll) - quat_roll(s.attitude), static_cast<double>(e.pitch) - quat_pitch(s.attitude));
        w.attitude_error = std::max(w.attitude_error, rad_to_deg(tilt));
        w.height_error = std::max(w.height_error, std::fabs(static_cast<double>(estimator_height(&e)) - height(flight)));
        w.speed_error = std::max(w.speed_error, std::fabs(static_cast<double>(estimator_airspeed_now(&e)) - flight.airspeed()));
        w.position_error = std::max(w.position_error, std::hypot(static_cast<double>(e.state.position.x) - s.position.x,
                                                                static_cast<double>(e.state.position.y) - s.position.y));
    }
    return w;
}

void holds(Airframe airframe, double wind, unsigned seed) {
    Flight f(seed);
    f.set_airframe(airframe);
    f.set_wind(wind);
    Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(0.1);
    if (verbose) std::printf("%s, wind %.0f m/s, seed %u\n", airframe == Airframe::Span50 ? "50 cm" : "EasyStar 3", wind, seed);
    check("autopilot flies", f.supervisor().mode == MODE_AUTOPILOT);
    f.advance(15);
    const double target = static_cast<double>(f.autopilot().target.height);
    Watch w = watch(f, 60);
    check("still flying", f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT);
    const double gust = wind;
    between("level: lowest height, m", w.height.low - target, -2.5 - 0.5 * gust, 2.5);
    between("level: highest height, m", w.height.high - target, -2.5, 2.5 + 0.5 * gust);
    between("level: lowest speed, share of cruise", w.speed.low / cruise(f), 0.85 - 0.06 * gust, 1.1);
    between("level: highest speed, share of cruise", w.speed.high / cruise(f), 0.9, 1.15 + 0.08 * gust);
    between("level: bank to the left, deg", w.bank.low, -5 - 2 * gust, 5);
    between("level: bank to the right, deg", w.bank.high, -5, 5 + 2 * gust);
    between("estimate: attitude error, deg", w.attitude_error, 0, 4 + 0.5 * gust);
    between("estimate: speed error, m/s", w.speed_error, 0, 0.9 + 0.35 * gust);
    between("estimate: height error, m", w.height_error, 0, 2.5);
    between("estimate: position error, m", w.position_error, 0, 7);

    // Right stick for a moment, then a circle without hands.
    c[ROLL] = c[YAW] = 0.35;
    f.set_channels(c);
    while (f.autopilot().target.bank < radians(20)) f.advance(0.02);
    c[ROLL] = c[YAW] = 0;
    f.set_channels(c);
    f.advance(8);
    w = watch(f, 60);
    check("circles", f.phase() == Phase::Flying);
    const double bank = degrees(f.autopilot().target.bank);
    between("circle: least bank, deg", w.bank.low - bank, -5 - 2.5 * gust, 5);
    between("circle: most bank, deg", w.bank.high - bank, -5, 5 + 2.5 * gust);
    between("circle: lowest height, m", w.height.low - target, -3 - 0.5 * gust, 3);
    between("circle: highest height, m", w.height.high - target, -3, 3 + 0.5 * gust);
    between("circle: attitude error, deg", w.attitude_error, 0, 4 + 0.7 * gust);

    // Stick back: climb.
    c[PITCH] = -0.35;
    f.set_channels(c);
    f.advance(5);
    c[PITCH] = 0;
    f.set_channels(c);
    f.advance(15);
    check("stick back climbs", height(f) > target + 2);

    // The pilot takes over at once.
    c[AUTOPILOT] = -1;
    f.set_channels(c);
    f.advance(0.1);
    check("pilot takes over", f.supervisor().mode == MODE_PILOT);
}

// A beginner switches it on because the glider is already in trouble.
void rescues(Airframe airframe, double yaw_stick) {
    Flight f(g_seed ? g_seed : 13);
    f.set_airframe(airframe);
    f.set_wind(2);
    Channels c = sticks_after_climb(f);
    c[AUTOPILOT] = -1;
    c[YAW] = c[ROLL] = yaw_stick;
    f.set_channels(c);
    while (std::fabs(roll(f)) < 50 && f.phase() == Phase::Flying) f.advance(0.02);
    if (verbose) std::printf("rescue from %.0f deg of bank\n", roll(f));
    const double start = f.height();
    c[AUTOPILOT] = 1;
    c[YAW] = c[ROLL] = 0;
    f.set_channels(c);
    f.advance(4);
    const Watch w = watch(f, 20);
    check("takes over in a steep turn", f.supervisor().mode == MODE_AUTOPILOT && f.phase() == Phase::Flying);
    between("  largest bank after 4 s, deg", std::max(-w.bank.low, w.bank.high), 20, 40);
    between("  height lost, m", start - w.height.low, -5, 15);
}

void broken_sensor(Airframe airframe, Fault fault, bool keeps_flying) {
    Flight f(g_seed ? g_seed : 11);
    f.set_airframe(airframe);
    f.set_wind(2);
    Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(20);
    f.set_fault(fault);
    const Watch w = watch(f, 60);
    if (verbose) std::printf("fault %d, %s\n", static_cast<int>(fault), airframe == Airframe::Span50 ? "50 cm" : "EasyStar 3");
    if (!keeps_flying) {
        check("supervisor falls back", f.supervisor().mode == MODE_FALLBACK || f.phase() != Phase::Flying);
        check("motor off", f.controls().throttle == 0);
        return;
    }
    check("keeps flying", f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT);
    between("lowest speed, share of cruise", w.speed.low / cruise(f), 0.7, 1.1);
    between("highest speed, share of cruise", w.speed.high / cruise(f), 0.9, 1.35);
    between("height range, m", w.height.high - w.height.low, 0, 9);
    between("largest bank, deg", std::max(-w.bank.low, w.bank.high), 0, 15);
    between("attitude error, deg", w.attitude_error, 0, 8);
}

// Rounding errors build up slowly, so one flight must last long.
void long_flight() {
    Flight f(g_seed ? g_seed : 21);
    f.set_airframe(Airframe::EasyStar);
    f.set_wind(3);
    f.set_channels(sticks_after_climb(f));
    f.advance(10 * 60);
    const Watch w = watch(f, 60);
    if (verbose) std::printf("eleven minutes\n");
    check("still flying", f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT);
    between("attitude error, deg", w.attitude_error, 0, 5);
    between("height range, m", w.height.high - w.height.low, 0, 8);
}

void radio_loss(Airframe airframe) {
    if (verbose) std::printf("radio loss\n");
    Flight f(g_seed ? g_seed : 5);
    f.set_airframe(airframe);
    f.set_wind(2);
    const Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(10);
    f.set_radio(false);
    f.advance(1);
    check("autopilot keeps control", f.supervisor().mode == MODE_AUTOPILOT);
    check("motor off", f.controls().throttle == 0);
    f.advance(120);
    check("lands softly", f.phase() == Phase::Landed);
    f.set_radio(true);
    f.advance(3);
    check("motor stays off on the ground", f.controls().throttle == 0);
}

void refuses(Airframe airframe) {
    if (verbose) std::printf("refuses\n");
    Flight f(g_seed ? g_seed : 3);
    f.set_airframe(airframe);
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    f.set_channels(c);
    f.advance(1);
    check("aligns first", f.autopilot().status == AUTOPILOT_ALIGNING);
    f.advance(3);
    check("not in the hand", f.autopilot().status == AUTOPILOT_LANDED || f.autopilot().status == AUTOPILOT_TOO_LOW);
    c[AUTOPILOT] = 1;
    f.set_channels(c);
    f.advance(0.2);
    check("pilot keeps control", f.supervisor().mode == MODE_PILOT);
}

void two_broken_sensors(Airframe airframe) {
    // The simulator breaks one sensor at a time, but a blocked tube counts as failed for good.
    Flight f(g_seed ? g_seed : 17);
    f.set_airframe(airframe);
    Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(5);
    f.set_fault(Fault::Airspeed);
    f.advance(5);
    check("airspeed tube recognised as failed", f.autopilot().estimator.sensor[SENSOR_AIRSPEED].failed);
    f.set_fault(Fault::Gnss);
    f.advance(5);
    check("without speed it gives up", f.supervisor().mode == MODE_FALLBACK && f.controls().throttle == 0);
    c[ROLL] = c[YAW] = 0.3;
    f.set_channels(c);
    f.advance(0.2);
    check("a stick gives the pilot control", f.supervisor().mode == MODE_PILOT);
}

void motor_failure(Airframe airframe) {
    if (verbose) std::printf("disarmed in auto\n");
    Flight f(g_seed ? g_seed : 9);
    f.set_airframe(airframe);
    Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(10);
    c[ARM] = -1;
    f.set_channels(c);
    const Watch w = watch(f, 15);
    between("glides: lowest speed, share of cruise", w.speed.low / cruise(f), 0.8, 1.1);
    f.advance(120);
    check("  and lands", f.phase() == Phase::Landed);
}

}  // namespace

int main(int count, char **arguments) {
    if (count < 4) return 2;
    const std::string which = arguments[1];
    const unsigned first = static_cast<unsigned>(std::atoi(arguments[2])), last = static_cast<unsigned>(std::atoi(arguments[3]));
    static char tag[96];
    g_tag = tag;
#ifdef FLIGHT_X
    if (const char *v = std::getenv("X_DELAY")) Flight::x_delay_ms = std::atoi(v);
    if (const char *v = std::getenv("X_PWM")) Flight::x_pwm_period_ms = std::atoi(v);
    if (const char *v = std::getenv("X_LINK")) Flight::x_link_delay_ms = std::atoi(v);
    if (const char *v = std::getenv("X_SUBSTEPS")) Flight::x_substeps = std::atoi(v);
    if (const char *v = std::getenv("X_GNSS")) Sensors::x_gnss_delay_ms = static_cast<std::uint32_t>(std::atoi(v));
#endif
    for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar}) {
        const char *name = airframe == Airframe::Span50 ? "50cm" : "EasyStar";
        for (unsigned seed = first; seed <= last; ++seed) {
            g_seed = seed;
            if (which == "holds") {
                for (const double wind : {0.0, 2.0, 4.0}) {
                    std::snprintf(tag, sizeof tag, "holds_%s_wind%.0f", name, wind);
                    holds(airframe, wind, seed);
                }
            } else if (which == "rescues") {
                std::snprintf(tag, sizeof tag, "rescues_%s_right", name);
                rescues(airframe, 0.5);
                std::snprintf(tag, sizeof tag, "rescues_%s_left", name);
                rescues(airframe, -0.5);
            } else if (which == "broken") {
                const Fault faults[] = {Fault::Gnss, Fault::Airspeed, Fault::Barometer, Fault::Compass};
                for (const Fault fault : faults) {
                    std::snprintf(tag, sizeof tag, "broken_%s_fault%d", name, static_cast<int>(fault));
                    broken_sensor(airframe, fault, true);
                }
            } else if (which == "radio") {
                std::snprintf(tag, sizeof tag, "radio_loss_%s", name);
                radio_loss(airframe);
                std::snprintf(tag, sizeof tag, "motor_failure_%s", name);
                motor_failure(airframe);
            } else if (which == "two") {
                std::snprintf(tag, sizeof tag, "two_broken_%s", name);
                two_broken_sensors(airframe);
            }
        }
    }
    return 0;
}
