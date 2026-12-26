// Verifier 3, claim 10: broken_sensor() and rescues() of autopilot_test.cpp over many seeds, stock library.
// The scenario code is copied from simulator/tests/autopilot_test.cpp; only the seed is a parameter.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "flight.h"
namespace {
double roll(const Flight &f) { return rad_to_deg(quat_roll(f.aircraft().state.attitude)); }
double height(const Flight &f) { return f.height() - Flight::kLaunchHeight; }
double cruise(const Flight &f) { return f.autopilot().controller.config.cruise_speed; }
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
struct Range { double low = 1e9, high = -1e9; void add(double v) { low = std::min(low, v), high = std::max(high, v); } };
struct Watch { Range height, speed, bank; double attitude_error = 0; };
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
    }
    return w;
}
}  // namespace
int main(int argc, char **argv) {
    const char *mode = argc > 1 ? argv[1] : "broken";
    const unsigned first = argc > 2 ? static_cast<unsigned>(std::atoi(argv[2])) : 1, last = argc > 3 ? static_cast<unsigned>(std::atoi(argv[3])) : 100;
    if (!std::strcmp(mode, "broken")) {
        std::printf("airframe fault seed keeps lowest highest height_range bank att_err fail\n");
        for (Airframe a : {Airframe::Span50, Airframe::EasyStar})
            for (Fault fault : {Fault::Gnss, Fault::Airspeed, Fault::Barometer, Fault::Compass})
                for (unsigned seed = first; seed <= last; ++seed) {
                    Flight f(seed);
                    f.set_airframe(a);
                    f.set_wind(2);
                    Channels c = sticks_after_climb(f);
                    f.set_channels(c);
                    f.advance(20);
                    f.set_fault(fault);
                    const Watch w = watch(f, 60);
                    const bool keeps = f.phase() == Phase::Flying && f.supervisor().mode == MODE_AUTOPILOT;
                    const double lo = w.speed.low / cruise(f), hi = w.speed.high / cruise(f), hr = w.height.high - w.height.low, bk = std::max(-w.bank.low, w.bank.high);
                    int fail = 0;
                    if (!keeps) fail |= 1;
                    if (lo < 0.7 || lo > 1.1) fail |= 2;
                    if (hi < 0.9 || hi > 1.35) fail |= 4;
                    if (hr > 9) fail |= 8;
                    if (bk > 15) fail |= 16;
                    if (w.attitude_error > 8) fail |= 32;
                    std::printf("%s %d %u %d %.4f %.4f %.3f %.3f %.3f %d\n", a == Airframe::Span50 ? "a50" : "es", static_cast<int>(fault), seed, keeps, lo, hi, hr, bk, w.attitude_error, fail);
                }
    } else {
        std::printf("airframe stick seed ok bank height_lost fail\n");
        for (Airframe a : {Airframe::Span50, Airframe::EasyStar})
            for (double yaw_stick : {0.5, -0.5})
                for (unsigned seed = first; seed <= last; ++seed) {
                    Flight f(seed);
                    f.set_airframe(a);
                    f.set_wind(2);
                    Channels c = sticks_after_climb(f);
                    c[AUTOPILOT] = -1;
                    c[YAW] = c[ROLL] = yaw_stick;
                    f.set_channels(c);
                    while (std::fabs(roll(f)) < 50 && f.phase() == Phase::Flying) f.advance(0.02);
                    const double start = f.height();
                    c[AUTOPILOT] = 1;
                    c[YAW] = c[ROLL] = 0;
                    f.set_channels(c);
                    f.advance(4);
                    const Watch w = watch(f, 20);
                    const bool ok = f.supervisor().mode == MODE_AUTOPILOT && f.phase() == Phase::Flying;
                    const double bk = std::max(-w.bank.low, w.bank.high), lost = start - w.height.low;
                    int fail = 0;
                    if (!ok) fail |= 1;
                    if (bk < 20 || bk > 40) fail |= 2;
                    if (lost < -5 || lost > 15) fail |= 4;
                    std::printf("%s %+.1f %u %d %.3f %.3f %d\n", a == Airframe::Span50 ? "a50" : "es", yaw_stick, seed, ok, bk, lost, fail);
                }
    }
}
