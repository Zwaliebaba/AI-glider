// Flies the simulator without a window and checks that it behaves like the real glider should.
#include <algorithm>
#include <cstdio>

#include "fly.h"

namespace {

Channels neutral() {
    Channels c{};
    c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
    return c;
}

// Holds heading and climb angle, as a pilot with quick eyes would.
Channels pilot(const Flight &flight, double throttle) {
    const AircraftState &s = flight.aircraft().state;
    Channels c = neutral();
    c[ARM] = 1;
    c[THROTTLE] = throttle;
    c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
    c[PITCH] = clamp(1.0 * (quat_pitch(s.attitude) - 0.15) + 0.1 * s.rates.y, -0.5, 0.5);
    return c;
}

void arm(Flight &flight) {
    flight.set_channels(neutral());
    flight.advance(0.5);
    Channels c = neutral();
    c[ARM] = 1;
    flight.set_channels(c);
    flight.advance(0.1);
}

void hands_off_throw_lands(Airframe airframe) {
    Flight flight;
    flight.set_airframe(airframe);
    flight.set_channels(neutral());
    flight.advance(1);
    check("waits in the hand", flight.phase() == Phase::Ready);
    flight.launch();
    flight.advance(20);
    check("hands-off throw lands softly", landed_softly(flight));
    between("  distance, m", flight.touchdown().distance, 8, 30);
}

void motor_needs_arming(Airframe airframe) {
    Flight flight;
    flight.set_airframe(airframe);
    Channels c = neutral();
    c[THROTTLE] = 1;
    flight.set_channels(c);
    flight.advance(1);
    between("throttle without arming", flight.controls().throttle, 0, 0);
    arm(flight);
    c[ARM] = 1;
    flight.set_channels(c);
    flight.advance(0.1);
    between("throttle after arming", flight.controls().throttle, 0.99, 1);
}

// The propeller must not run straight away because the previous flight was armed.
void reset_disarms(Airframe airframe) {
    Flight flight;
    flight.set_airframe(airframe);
    flight.set_fallback(2, 1530);
    arm(flight);
    Channels c = neutral();
    c[ARM] = 1;
    c[THROTTLE] = -0.4;
    flight.set_channels(c);
    flight.advance(0.5);
    check("motor runs", flight.controls().throttle > 0.2);
    flight.reset();
    check("reset stops the motor at once", flight.controls().throttle == 0);
    flight.advance(1);
    check("  and it stays off", flight.controls().throttle == 0 && !flight.supervisor().armed);
    c[THROTTLE] = -1;
    flight.set_channels(c);
    flight.advance(1);
    check("  also with the throttle at zero", !flight.supervisor().armed);
    arm(flight);
    check("  until the switch moves", flight.supervisor().armed);
    check("  and the trimmed fallback is kept", flight.supervisor().config.fallback_us[2] == 1530);
}

void sticks_have_the_right_sign(Airframe airframe) {
    Flight flight;
    flight.set_airframe(airframe);
    Channels c = neutral();
    flight.advance(0.5);
    c[PITCH] = 0.5;
    c[YAW] = 0.5;
    flight.set_channels(c);
    flight.advance(0.1);
    check("stick forward lowers the nose", flight.controls().elevator < -0.1);
    check("stick right steers right", flight.controls().rudder > 0.1);
}

void climbs_with(Airframe airframe, double wind) {
    Flight flight(7);
    flight.set_airframe(airframe);
    flight.set_wind(wind);
    arm(flight);
    flight.launch();
    double worst_bank = 0;
    for (int i = 0; i < 20 * 50 && flight.phase() == Phase::Flying; ++i) {
        flight.set_channels(pilot(flight, 0.6));
        flight.advance(0.02);
        worst_bank = std::max(worst_bank, std::fabs(quat_roll(flight.aircraft().state.attitude)));
    }
    std::printf("wind %.0f m/s\n", wind);
    between("  height after 20 s of climb, m", flight.height(), 15, 80);
    between("  worst bank, deg", rad_to_deg(worst_bank), 0, 45);
}

// Also what board 1 does as long as board 2 does not exist.
void radio_loss_glides_down_in_a_turn(Airframe airframe) {
    Flight flight;
    flight.set_airframe(airframe);
    arm(flight);
    flight.launch();
    while (flight.seconds_flown() < 20 && flight.phase() == Phase::Flying) {
        flight.set_channels(pilot(flight, 0.6));
        flight.advance(0.02);
    }
    const double start = flight.height();
    flight.set_fault(Fault::Inertial);  // so the autopilot cannot take over
    flight.set_radio(false);
    flight.advance(1);
    check("supervisor falls back", flight.supervisor().mode == MODE_FALLBACK);
    between("motor off", flight.controls().throttle, 0, 0);
    between("rudder, deg", rad_to_deg(flight.controls().rudder), 0.9, 1.1);
    flight.advance(120);
    check("comes down", flight.phase() != Phase::Flying);
    between("  mean sink, m/s", start / (flight.seconds_flown() - 21), 0.5, 2.0);
    check("  and survives", flight.phase() == Phase::Landed);
}

// Trims a crooked glider as a pilot does, until it glides straight with centred sticks. Returns the
// pulse that the trimmed servo gets: the ailerons, or the rudder of a glider without them.
std::uint16_t trimmed_pulse(Airframe airframe, double twist, double fin) {
    Flight flight;
    flight.set_airframe(airframe);
    flight.set_crooked(twist, fin);
    arm(flight);
    flight.launch();
    const bool ailerons = airframe == Airframe::EasyStar;
    double trim = 0, sum = 0;
    int count = 0;
    while (flight.phase() == Phase::Flying && flight.seconds_flown() < 60) {
        const bool climbs = flight.seconds_flown() < 30;
        const double bank = quat_roll(flight.aircraft().state.attitude);
        trim = clamp(trim - (ailerons ? 0.003 : 0.006) * bank, -0.5, 0.5);
        Channels c = pilot(flight, climbs ? 0.5 : -1);
        if (!climbs) c[PITCH] = 0;
        c[YAW] = 0;
        c[ailerons ? ROLL : YAW] = clamp(trim - (ailerons ? 0.6 : 0.5) * bank, -0.5, 0.5);
        flight.set_channels(c);
        flight.advance(0.02);
        if (flight.seconds_flown() < 40) continue;
        sum += flight.output().servo_us[ailerons ? 0 : 2];
        ++count;
    }
    return static_cast<std::uint16_t>(std::lround(sum / std::max(count, 1)));
}

// No glider is built quite straight. With the trimmed pulses as fallback it still comes down gently.
void crooked_glider_falls_back(Airframe airframe, double twist, double fin) {
    const int servo = airframe == Airframe::EasyStar ? 0 : 2;
    const std::uint16_t pulse = trimmed_pulse(airframe, twist, fin);
    std::printf("wing twist %.1f deg, fin %.0f deg: trimmed at %d us\n", twist, fin, pulse);
    for (unsigned seed = 1; seed <= 3; ++seed) {
        Flight flight(seed);
        flight.set_airframe(airframe);
        flight.set_crooked(twist, fin);
        flight.set_wind(2);
        flight.set_fallback(servo, static_cast<std::uint16_t>(pulse + (servo == 2 ? 20 : 0)));
        flight.remove_mission();  // no borders
        Channels c = sticks_after_climb(flight);  // from here the autopilot brings it to steady flight
        flight.set_channels(c);
        flight.advance(20);
        check("steady before the radio is lost", flight.supervisor().mode == MODE_AUTOPILOT);
        flight.set_fault(Fault::Inertial);
        flight.set_radio(false);
        double bank = 0;
        while (flight.phase() == Phase::Flying && flight.seconds_flown() < 400) {
            bank = std::fabs(roll(flight));
            flight.advance(0.02);
        }
        between("  bank at the ground, deg", bank, 0, 30);
        between("  sink at the ground, m/s", flight.touchdown().sink, 0, 2.6);
    }
}

// The same seed must give the same flight with every compiler.
void random_numbers_do_not_depend_on_the_compiler() {
    Noise noise(1);
    between("first random number", noise(1), 1.322378678113 - 1e-9, 1.322378678113 + 1e-9);
    between("second random number", noise(1), -0.023393165037 - 1e-9, -0.023393165037 + 1e-9);
}

}  // namespace

int main() {
    verbose = true;
    random_numbers_do_not_depend_on_the_compiler();
    for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar}) {
        std::printf("%s\n", airframe == Airframe::Span50 ? "50 cm glider" : "EasyStar 3");
        hands_off_throw_lands(airframe);
        motor_needs_arming(airframe);
        reset_disarms(airframe);
        sticks_have_the_right_sign(airframe);
        climbs_with(airframe, 0);
        climbs_with(airframe, 4);
        radio_loss_glides_down_in_a_turn(airframe);
        for (const double twist : {-0.5, 0.0, 0.5}) {
            for (const double fin : {0.0, 1.0}) crooked_glider_falls_back(airframe, twist, fin);
        }
    }
    std::printf("%d failures\n", failures);
    return failures != 0;
}
