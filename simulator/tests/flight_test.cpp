// Flies the simulator without a window and checks that it behaves like the real glider should.
#include <algorithm>
#include <cstdio>

#include "flight.h"

namespace {

int failures = 0;

void between(const char *what, double value, double low, double high) {
    const bool ok = value >= low && value <= high;
    if (!ok) ++failures;
    std::printf("  %-4s %-46s %8.3f  [%g, %g]\n", ok ? "ok" : "FAIL", what, value, low, high);
}

void check(const char *what, bool ok) { between(what, ok ? 1 : 0, 1, 1); }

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

void hands_off_throw_lands() {
    Flight flight;
    flight.set_channels(neutral());
    flight.advance(1);
    check("waits in the hand", flight.phase() == Phase::Ready);
    flight.launch();
    flight.advance(20);
    check("hands-off throw lands softly", flight.phase() == Phase::Landed);
    between("  distance, m", flight.touchdown().distance, 8, 30);
}

void motor_needs_arming() {
    Flight flight;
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

void sticks_have_the_right_sign() {
    Flight flight;
    Channels c = neutral();
    flight.advance(0.5);
    c[PITCH] = 0.5;
    c[YAW] = 0.5;
    flight.set_channels(c);
    flight.advance(0.1);
    check("stick forward lowers the nose", flight.controls().elevator < -0.1);
    check("stick right steers right", flight.controls().rudder > 0.1);
}

void climbs_with(double wind) {
    Flight flight(7);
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

void radio_loss_glides_down_in_a_turn() {
    Flight flight;
    arm(flight);
    flight.launch();
    while (flight.seconds_flown() < 20 && flight.phase() == Phase::Flying) {
        flight.set_channels(pilot(flight, 0.6));
        flight.advance(0.02);
    }
    const double start = flight.height();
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

// The same pilot flies the 50 cm version.
void small_version_flies(double wind) {
    Flight flight;
    flight.set_airframe(Airframe::Span50);
    flight.set_wind(wind);
    arm(flight);
    flight.set_channels(pilot(flight, 0));
    flight.launch();
    for (int i = 0; i < 30 * 50; ++i) {
        flight.set_channels(pilot(flight, 0.8));
        flight.advance(0.02);
    }
    std::printf("50 cm version in %.0f m/s wind\n", wind);
    check("still flying after 30 s", flight.phase() == Phase::Flying);
    between("height, m", flight.height(), 20, 120);
    flight.set_radio(false);
    flight.advance(1);
    between("motor off after radio loss", flight.controls().throttle, 0, 0);
    flight.advance(180);
    check("comes down", flight.phase() != Phase::Flying);
}

}  // namespace

int main() {
    hands_off_throw_lands();
    motor_needs_arming();
    sticks_have_the_right_sign();
    climbs_with(0);
    climbs_with(4);
    radio_loss_glides_down_in_a_turn();
    small_version_flies(0);
    small_version_flies(4);
    std::printf("%d failures\n", failures);
    return failures != 0;
}
