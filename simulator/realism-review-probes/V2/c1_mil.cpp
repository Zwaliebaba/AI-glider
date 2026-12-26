// Claim 1, attack: does the fallback fail in wind because of the wind, or because of the simulator's gust
// spectrum? Same scenario as c1_fallback (flight_test), with the gust model switched to the low-altitude
// Dryden model of MIL-F-8785C (own implementation, src/flight.cpp), with and without its roll gust.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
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
int main(int argc, char **argv) {
    const int seeds = argc > 1 ? atoi(argv[1]) : 20;
    const char *names[] = {"simulator gusts", "simulator + roll gust", "MIL Dryden", "MIL Dryden + roll gust"};
    for (int k : {0, 2, 3}) for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) {
        std::printf("%-24s %s landed of %d at W10 = 1/2/3/4 m/s:", names[k], af == Airframe::Span50 ? "50cm" : "ES  ", seeds);
        for (double wind : {1.0, 2.0, 3.0, 4.0}) {
            int landed = 0, dives = 0;
            for (unsigned seed = 1; seed <= (unsigned)seeds; ++seed) {
                g_h = Hooks{}; g_h.gust_model = k / 2; g_h.roll_gust = k % 2;
                Flight f(seed); f.set_airframe(af); f.set_wind(wind);
                f.set_channels(neutral()); f.advance(0.5);
                Channels c = neutral(); c[ARM] = 1; f.set_channels(c); f.advance(0.1);
                f.launch();
                while (f.seconds_flown() < 20 && f.phase() == Phase::Flying) { f.set_channels(pilot(f, 0.6)); f.advance(0.02); }
                f.set_fault(Fault::Inertial); f.set_radio(false);
                f.advance(600);
                if (f.phase() == Phase::Landed) ++landed; else if (f.touchdown().sink >= 2) ++dives;
            }
            std::printf("  %2d (sink>=2: %2d)", landed, dives);
        }
        std::printf("\n"); std::fflush(stdout);
    }
}
