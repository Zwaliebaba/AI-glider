// Review D: motor, speed controller and battery. The simulator's thrust follows the throttle at
// once and in proportion, does not know the battery voltage, and the battery is an energy count
// that may be used to the last joule. Part 1: the autopilot with a slower, weaker or curved drive
// (15 "holds" flights per line). Part 2: climb at full throttle and power in level flight.
#include "harness.h"

namespace {

// The test's hand-flown climb, at a given throttle stick. Returns the mean climb rate from 10 to
// 40 m, the mean airspeed there and the mean electrical power.
void climb(Airframe a, double stick, double gain) {
    g_inject = Inject{};
    g_inject.thrust_gain = gain;
    Flight flight(7);
    flight.set_airframe(a);
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    flight.set_channels(c);
    flight.advance(3);
    c[ARM] = 1;
    flight.set_channels(c);
    flight.advance(0.1);
    flight.launch();
    double t10 = -1, t40 = -1, e10 = 0, e40 = 0;
    Stat speed;
    while (flight.height() < 40 && flight.seconds_flown() < 120 && flight.phase() == Phase::Flying) {
        const AircraftState &s = flight.aircraft().state;
        c[THROTTLE] = stick;
        c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
        c[PITCH] = clamp(quat_pitch(s.attitude) - 0.15 + 0.1 * s.rates.y, -0.5, 0.5);
        flight.set_channels(c);
        flight.advance(0.02);
        if (t10 < 0 && flight.height() >= 10) t10 = flight.seconds_flown(), e10 = s.energy_used;
        if (t10 >= 0) speed.add(flight.airspeed());
    }
    t40 = flight.seconds_flown(), e40 = flight.aircraft().state.energy_used;
    if (flight.height() < 40 || t10 < 0) {
        std::printf("%-8s throttle %.2f, thrust x %.2f: does not reach 40 m in 120 s (height %.1f m, %s)\n", name_of(a), (stick + 1) / 2, gain,
                    flight.height(), flight.phase() == Phase::Flying ? "flying" : "down");
        return;
    }
    std::printf("%-8s throttle %.2f, thrust x %.2f: climbs %.2f m/s at %.1f m/s, drawing %.1f W\n", name_of(a), (stick + 1) / 2, gain,
                30 / (t40 - t10), speed.mean(), (e40 - e10) / (t40 - t10));
}

void cruise(Airframe a, double wind, double gain) {
    g_inject = Inject{};
    g_inject.thrust_gain = gain;
    Flight f(1);
    f.set_airframe(a);
    f.set_wind(wind);
    const Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(20);
    const double e0 = f.aircraft().state.energy_used;
    const Watch w = watch(f, 120);
    const double watts = (f.aircraft().state.energy_used - e0) / 120;
    const double wh = a == Airframe::Span50 ? 3.7 : 24.4;
    std::printf("%-8s level with the autopilot, wind %.0f, thrust x %.2f: %.2f W at throttle %.2f and %.2f m/s -> %.0f min on the simulator's %.1f Wh, %.0f min on 80 %% of it\n",
                name_of(a), wind, gain, watts, w.throttle.mean(), w.speed.mean(), wh / watts * 60, wh, 0.8 * wh / watts * 60);
}

}  // namespace

int main(int count, char **arguments) {
    const int part = count > 1 ? std::atoi(arguments[1]) : 0;
    if (part == 1) {
        header();
        for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
            for (const double tau : {0.15, 0.5}) {
                g_inject = Inject{};
                g_inject.motor_tau = tau;
                char name[64];
                std::snprintf(name, sizeof name, "thrust lags %.2f s", tau);
                const Worst w = sweep(a, {0.0, 2.0, 4.0}, 5);
                line(name, a, w);
            }
            g_inject = Inject{};
            g_inject.thrust_gain = 0.65;
            line("thrust x 0.65 (cell nearly empty)", a, sweep(a, {0.0, 2.0, 4.0}, 5));
            g_inject = Inject{};
            g_inject.throttle_power = 2;
            line("thrust follows throttle squared", a, sweep(a, {0.0, 2.0, 4.0}, 5));
            g_inject.thrust_gain = 0.65;
            line("  the same with thrust x 0.65", a, sweep(a, {0.0, 2.0, 4.0}, 5));
        }
    }
    if (part == 2) {
        for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
            for (const double gain : {1.0, 0.8, 0.65}) climb(a, 1.0, gain);
            for (const double gain : {1.0, 0.65}) climb(a, 0.0, gain);
            for (const double wind : {0.0, 4.0}) cruise(a, wind, 1.0);
        }
    }
    g_inject = Inject{};
}
