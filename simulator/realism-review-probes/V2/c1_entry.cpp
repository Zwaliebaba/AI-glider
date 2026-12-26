// Claim 1, attack: is the fallback's failure in wind caused by the wind, or by the way the test enters
// the fallback (out of a climb at 81% throttle with the elevator held nose-down)?
// Entry A: as flight_test (loss during the climb). Entry B: climb 20 s, then the pilot glides 15 s
// (motor off, wings level, pitch held near the glide attitude by releasing the elevator slowly), then loss.
// Entry C: loss at a given height during the climb (argv[3]).
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include "flight.h"
static Channels neutral() { Channels c{}; c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1; return c; }
static Channels pilot(const Flight &flight, double throttle, bool hold_pitch) {
    const AircraftState &s = flight.aircraft().state;
    Channels c = neutral();
    c[ARM] = 1; c[THROTTLE] = throttle;
    c[YAW] = clamp(-0.4 * quat_yaw(s.attitude) - 0.5 * quat_roll(s.attitude), -0.4, 0.4);
    if (hold_pitch) c[PITCH] = clamp(1.0 * (quat_pitch(s.attitude) - 0.15) + 0.1 * s.rates.y, -0.5, 0.5);
    return c;
}
int main(int argc, char **argv) {
    const int seeds = argc > 1 ? atoi(argv[1]) : 20;
    const char entry = argc > 2 ? argv[2][0] : 'A';
    const double cut_height = argc > 3 ? atof(argv[3]) : 0;
    for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) {
        for (double wind : {0.0, 1.0, 2.0, 3.0, 4.0}) {
            int landed = 0, crashed = 0, flying = 0, dives = 0, fast_only = 0;
            double worst_sink = 0, worst_speed = 0, worst_bank = 0, sum_start = 0, sum_t = 0;
            for (unsigned seed = 1; seed <= (unsigned)seeds; ++seed) {
                Flight f(seed);
                f.set_airframe(af); f.set_wind(wind);
                f.set_channels(neutral()); f.advance(0.5);
                Channels c = neutral(); c[ARM] = 1; f.set_channels(c); f.advance(0.1);
                f.launch();
                if (entry == 'C') {
                    while (f.height() < cut_height && f.seconds_flown() < 60 && f.phase() == Phase::Flying) { f.set_channels(pilot(f, 0.6, true)); f.advance(0.02); }
                } else {
                    while (f.seconds_flown() < 20 && f.phase() == Phase::Flying) { f.set_channels(pilot(f, 0.6, true)); f.advance(0.02); }
                }
                if (entry == 'B') {
                    // motor off, pitch damper only (stick proportional to pitch rate), wings level: a settled glide
                    for (int i = 0; i < 15 * 50 && f.phase() == Phase::Flying; ++i) {
                        Channels g = pilot(f, -1, false);
                        const AircraftState &s = f.aircraft().state;
                        g[PITCH] = clamp(1.0 * (quat_pitch(s.attitude) + 0.10) + 0.1 * s.rates.y, -0.5, 0.5) * std::max(0.0, 1 - i / 500.0);
                        f.set_channels(g); f.advance(0.02);
                    }
                }
                const double start = f.height(), t0 = f.seconds_flown();
                const double as0 = f.airspeed();
                f.set_fault(Fault::Inertial); f.set_radio(false);
                double mb = 0, ms = 0, last_as = 0;
                for (int i = 0; i < 600 * 50 && f.phase() == Phase::Flying; ++i) {
                    last_as = f.airspeed();
                    mb = std::max(mb, std::fabs(rad_to_deg(quat_roll(f.aircraft().state.attitude))));
                    ms = std::max(ms, last_as);
                    f.advance(0.02);
                }
                const Phase p = f.phase();
                if (p == Phase::Landed) ++landed; else if (p == Phase::Crashed) { ++crashed; if (f.touchdown().sink >= 2.0) ++dives; else ++fast_only; } else ++flying;
                worst_sink = std::max(worst_sink, f.touchdown().sink);
                worst_speed = std::max(worst_speed, ms); worst_bank = std::max(worst_bank, mb);
                sum_start += start; sum_t += f.seconds_flown() - t0;
                if (argc > 4) std::printf("   seed %u start %.1f m as0 %.1f -> %d t %.1f sink %.2f as %.1f maxbank %.0f maxas %.1f\n", seed, start, as0, (int)p, f.seconds_flown() - t0, f.touchdown().sink, last_as, mb, ms);
            }
            std::printf("entry %c %s W10=%.0f: landed %d/%d, crashed %d (sink>=2: %d, sink<2 but other rule: %d), flying %d | mean start %.0f m, mean time %.0f s, worst touch sink %.1f, max airspeed %.1f, max bank %.0f\n",
                entry, af == Airframe::Span50 ? "50cm" : "EasyStar", wind, landed, seeds, crashed, dives, fast_only, flying, sum_start / seeds, sum_t / seeds, worst_sink, worst_speed, worst_bank);
        }
    }
}
