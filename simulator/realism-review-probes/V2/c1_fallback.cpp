// Claim 1: the 1 degree rudder fallback (radio loss, no flight computer) in wind, unpatched library.
// Modelled on simulator/tests/flight_test.cpp radio_loss_glides_down_in_a_turn().
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include "flight.h"

static Channels neutral() { Channels c{}; c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1; return c; }
static Channels pilot(const Flight &flight, double throttle) {
    const AircraftState &s = flight.aircraft().state;
    Channels c = neutral();
    c[ARM] = 1; c[THROTTLE] = throttle;
    c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
    c[PITCH] = clamp(1.0 * (quat_pitch(s.attitude) - 0.15) + 0.1 * s.rates.y, -0.5, 0.5);
    return c;
}
static void arm(Flight &flight) {
    flight.set_channels(neutral()); flight.advance(0.5);
    Channels c = neutral(); c[ARM] = 1; flight.set_channels(c); flight.advance(0.1);
}

int main(int argc, char **argv) {
    const int seeds = argc > 1 ? atoi(argv[1]) : 20;
    const bool detail = argc > 2;
    for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) {
        for (double wind : {0.0, 1.0, 2.0, 3.0, 4.0}) {
            int landed = 0, crashed = 0, flying = 0;
            double worst_sink = 0, worst_speed = 0, worst_bank = 0, worst_touch_speed = 0;
            for (unsigned seed = 1; seed <= (unsigned)seeds; ++seed) {
                Flight f(seed);
                f.set_airframe(af);
                f.set_wind(wind);
                arm(f);
                f.launch();
                while (f.seconds_flown() < 20 && f.phase() == Phase::Flying) { f.set_channels(pilot(f, 0.6)); f.advance(0.02); }
                const double start = f.height();
                f.set_fault(Fault::Inertial);
                f.set_radio(false);
                f.advance(1);
                const bool fb = f.supervisor().mode == MODE_FALLBACK;
                double mb = 0, ms = 0, last_as = 0, last_bank = 0, last_sink = 0;
                // step up to 600 s so that "still flying" is real
                for (int i = 0; i < 600 * 50 && f.phase() == Phase::Flying; ++i) {
                    last_as = f.airspeed();
                    last_bank = rad_to_deg(quat_roll(f.aircraft().state.attitude));
                    last_sink = f.aircraft().state.velocity.z;
                    mb = std::max(mb, std::fabs(last_bank));
                    ms = std::max(ms, last_as);
                    f.advance(0.02);
                }
                const Phase p = f.phase();
                if (p == Phase::Landed) ++landed; else if (p == Phase::Crashed) ++crashed; else ++flying;
                if (p == Phase::Crashed) { worst_sink = std::max(worst_sink, f.touchdown().sink); worst_touch_speed = std::max(worst_touch_speed, last_as); }
                worst_speed = std::max(worst_speed, ms); worst_bank = std::max(worst_bank, mb);
                if (detail) std::printf("  %s W%.0f seed %2u start %.1f m fb %d -> %s t %.1f s sink %.2f as %.1f bank %.1f | max bank %.0f max as %.1f\n",
                    af == Airframe::Span50 ? "50cm" : "ES", wind, seed, start, fb, p == Phase::Landed ? "landed" : p == Phase::Crashed ? "CRASHED" : "flying",
                    f.seconds_flown(), f.touchdown().sink, last_as, last_bank, mb, ms);
            }
            std::printf("%s W10=%.0f: landed %d/%d crashed %d flying %d | worst crash sink %.1f m/s, worst touch airspeed %.1f, max airspeed en route %.1f, max bank en route %.0f\n",
                af == Airframe::Span50 ? "50cm" : "EasyStar", wind, landed, seeds, crashed, flying, worst_sink, worst_touch_speed, worst_speed, worst_bank);
        }
    }
}
