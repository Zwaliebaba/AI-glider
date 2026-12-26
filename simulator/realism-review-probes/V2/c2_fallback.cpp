// Claim 2a: the fallback (radio loss, no flight computer) with the rudder really standing at X degrees,
// or the elevator standing off trim. Scenario of flight_test radio_loss_glides_down_in_a_turn, wind 0/2/4, seeds 1..N.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "flight.h"
#include "hooks.h"
static Channels neutral() { Channels c{}; c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1; return c; }
static Channels pilot(const Flight &flight, double throttle) {
    const AircraftState &s = flight.aircraft().state;
    Channels c = neutral();
    c[ARM] = 1; c[THROTTLE] = throttle;
    c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
    c[PITCH] = clamp(1.0 * (quat_pitch(s.attitude) - 0.15) + 0.1 * s.rates.y, -0.5, 0.5);
    return c;
}
struct Out { int landed = 0, crashed = 0, flying = 0, dives = 0; double rudder_seen = 0; };
static Out run(Airframe af, int seeds, char entry) {
    Out o;
    for (double wind : {0.0, 2.0, 4.0}) for (unsigned seed = 1; seed <= (unsigned)seeds; ++seed) {
        Flight f(seed); f.set_airframe(af); f.set_wind(wind);
        f.set_channels(neutral()); f.advance(0.5);
        Channels c = neutral(); c[ARM] = 1; f.set_channels(c); f.advance(0.1);
        f.launch();
        while (f.seconds_flown() < 20 && f.phase() == Phase::Flying) { f.set_channels(pilot(f, 0.6)); f.advance(0.02); }
        if (entry == 'B') for (int i = 0; i < 15 * 50 && f.phase() == Phase::Flying; ++i) {
            Channels g = pilot(f, -1); const AircraftState &s = f.aircraft().state;
            g[PITCH] = clamp(1.0 * (quat_pitch(s.attitude) + 0.10) + 0.1 * s.rates.y, -0.5, 0.5) * std::max(0.0, 1 - i / 500.0);
            f.set_channels(g); f.advance(0.02);
        }
        f.set_fault(Fault::Inertial); f.set_radio(false);
        f.advance(1);
        o.rudder_seen = rad_to_deg(f.controls().rudder);
        f.advance(600);
        if (f.phase() == Phase::Landed) ++o.landed; else if (f.phase() == Phase::Crashed) { ++o.crashed; if (f.touchdown().sink >= 2) ++o.dives; } else ++o.flying;
    }
    return o;
}
int main(int argc, char **argv) {
    const int seeds = argc > 1 ? atoi(argv[1]) : 5;
    const char entry = argc > 2 ? argv[2][0] : 'A';
    std::printf("entry %c, %d seeds x wind 0/2/4 = %d flights per cell; landed (crashed with sink>=2 m/s) 50cm | EasyStar\n", entry, seeds, 3 * seeds);
    for (double rudder : {0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0}) {
        g_h = Hooks{}; g_h.servo = true; g_h.servo_offset[2] = deg_to_rad(rudder - 1.0);
        const Out a = run(Airframe::Span50, seeds, entry), b = run(Airframe::EasyStar, seeds, entry);
        std::printf("rudder really at %.1f deg (seen %.2f): %2d (%2d) | %2d (%2d)   flying after 600 s: %d | %d\n", rudder, a.rudder_seen, a.landed, a.dives, b.landed, b.dives, a.flying, b.flying);
        std::fflush(stdout);
    }
    for (double elev : {-1.0, 1.0, 2.0}) {
        g_h = Hooks{}; g_h.servo = true; g_h.servo_offset[0] = deg_to_rad(elev);
        const Out a = run(Airframe::Span50, seeds, entry), b = run(Airframe::EasyStar, seeds, entry);
        std::printf("elevator %.0f deg nose-up of trim, rudder 1.0:   %2d (%2d) | %2d (%2d)   flying after 600 s: %d | %d\n", elev, a.landed, a.dives, b.landed, b.dives, a.flying, b.flying);
        std::fflush(stdout);
    }
}
