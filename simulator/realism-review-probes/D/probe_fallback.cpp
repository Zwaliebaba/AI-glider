// Review D: decision D1 against the accuracy of a servo. The supervisor's fallback holds 1 degree of
// rudder (1520 microseconds). A small servo with its linkage centres within about a degree, so the
// rudder that really stands there lies somewhere between 0 and 2 degrees. The flight is the one of
// flight_test.cpp (radio_loss_glides_down_in_a_turn), over winds and seeds.
#include "harness.h"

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

struct Outcome {
    int landed = 0, crashed = 0, still_flying = 0;
    int landed_by_wind[3] = {0, 0, 0};
    Stat bank, sink, speed, touchdown_sink, minutes, turn_radius;
};

void fly(Airframe airframe, double wind, unsigned seed, Outcome &o) {
    Flight flight(seed);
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
    const double start = flight.height(), start_time = flight.seconds_flown();
    flight.set_fault(Fault::Inertial);  // so the autopilot cannot take over
    flight.set_radio(false);
    double worst_bank = 0, worst_speed = 0, late_bank = 0, yaw_start = 0, yaw_travel = 0, last_yaw = 0;
    bool counting = false;
    for (int i = 0; i < 300 * 50 && flight.phase() == Phase::Flying; ++i) {
        flight.advance(0.02);
        const AircraftState &s = flight.aircraft().state;
        worst_bank = std::max(worst_bank, std::fabs(rad_to_deg(quat_roll(s.attitude))));
        worst_speed = std::max(worst_speed, flight.airspeed());
        if (i > 20 * 50) late_bank = std::max(late_bank, std::fabs(rad_to_deg(quat_roll(s.attitude))));
        const double yaw = quat_yaw(s.attitude);
        if (!counting) yaw_start = last_yaw = yaw, counting = true;
        double step = yaw - last_yaw;
        if (step > SIM_PI) step -= 2 * SIM_PI;
        if (step < -SIM_PI) step += 2 * SIM_PI;
        yaw_travel += step;
        last_yaw = yaw;
    }
    (void)yaw_start;
    const double seconds = flight.seconds_flown() - start_time;
    if (flight.phase() == Phase::Landed) ++o.landed, ++o.landed_by_wind[static_cast<int>(wind / 2)];
    else if (flight.phase() == Phase::Crashed) ++o.crashed;
    else ++o.still_flying;
    o.bank.add(worst_bank);
    o.speed.add(worst_speed);
    o.sink.add(start / seconds);
    o.touchdown_sink.add(flight.touchdown().sink);
    o.minutes.add(std::fabs(yaw_travel) / (2 * SIM_PI));  // number of full circles flown
}

}  // namespace

int main() {
    std::printf("Fallback after radio loss without a flight computer. 15 flights per line: wind 0, 2, 4 m/s; seeds 1-5. 20 microseconds are 1 degree.\n");
    std::printf("%-44s %-8s | %6s %7s | %10s %10s %11s %11s %9s\n", "what really stands at the tail", "airframe", "landed", "crashed", "worst bank",
                "top speed", "mean sink", "touch sink", "circles");
    for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
        for (const double rudder : {-1.0, 0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0}) {
            g_inject = Inject{};
            g_inject.fallback_rudder_us = static_cast<std::uint16_t>(1500 + std::lround(20 * rudder));
            Outcome o;
            for (const double wind : {0.0, 2.0, 4.0}) for (unsigned seed = 1; seed <= 5; ++seed) fly(a, wind, seed, o);
            char name[64];
            std::snprintf(name, sizeof name, "rudder %+.1f deg", rudder);
            std::printf("%-44s %-8s | %3d/15 %4d/15 | %6.0f deg %6.1f m/s %7.2f m/s %7.2f m/s %5.1f..%4.1f | landed of 5 at wind 0, 2, 4: %d %d %d\n", name, name_of(a), o.landed, o.crashed,
                        o.bank.high, o.speed.high, o.sink.mean(), o.touchdown_sink.high, o.minutes.low, o.minutes.high, o.landed_by_wind[0], o.landed_by_wind[1], o.landed_by_wind[2]);
            std::fflush(stdout);
        }
        for (const double elevator : {-2.0, -1.0, 1.0, 2.0}) {
            g_inject = Inject{};
            g_inject.servo = true;
            g_inject.servo_offset[0] = elevator * SIM_PI / 180;
            Outcome o;
            for (const double wind : {0.0, 2.0, 4.0}) for (unsigned seed = 1; seed <= 5; ++seed) fly(a, wind, seed, o);
            char name[64];
            std::snprintf(name, sizeof name, "rudder +1.0 deg, elevator off by %+.0f deg", elevator);
            std::printf("%-44s %-8s | %3d/15 %4d/15 | %6.0f deg %6.1f m/s %7.2f m/s %7.2f m/s %5.1f..%4.1f | landed of 5 at wind 0, 2, 4: %d %d %d\n", name, name_of(a), o.landed, o.crashed,
                        o.bank.high, o.speed.high, o.sink.mean(), o.touchdown_sink.high, o.minutes.low, o.minutes.high, o.landed_by_wind[0], o.landed_by_wind[1], o.landed_by_wind[2]);
            std::fflush(stdout);
        }
    }
    g_inject = Inject{};
}
