// Verifier 3, claim 1: hands-off throw with the unmodified library.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "flight.h"

static Channels neutral() { Channels c{}; c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1; return c; }

struct Result { Phase phase; double dist, sink, hmax, vmin, bankmax, t, bank_td, pitch_td, v_td; };

static Result throw_once(Airframe a, double wind, unsigned seed, bool trace) {
    Flight f(seed);
    f.set_airframe(a);
    f.set_wind(wind);
    f.set_channels(neutral());
    f.advance(1);
    f.launch();
    Result r{}; r.vmin = 1e9;
    double last_bank = 0, last_pitch = 0, last_v = 0;
    for (int i = 0; i < 60000 && f.phase() == Phase::Flying; ++i) {
        f.advance(0.001);
        if (f.phase() != Phase::Flying) break;
        const AircraftState &s = f.aircraft().state;
        const double bank = rad_to_deg(quat_roll(s.attitude));
        last_bank = bank; last_pitch = rad_to_deg(quat_pitch(s.attitude)); last_v = f.airspeed();
        r.hmax = std::max(r.hmax, f.height());
        if (f.seconds_flown() > 0.3) r.vmin = std::min(r.vmin, f.airspeed());
        r.bankmax = std::max(r.bankmax, std::fabs(bank));
        if (trace && i % 250 == 0)
            std::printf("  t=%5.2f h=%5.2f V=%5.2f bank=%8.4f pitch=%6.2f rud=%8.5f ele=%8.5f ail=%8.5f\n", f.seconds_flown(), f.height(),
                        f.airspeed(), bank, last_pitch, rad_to_deg(f.controls().rudder), rad_to_deg(f.controls().elevator), rad_to_deg(f.controls().aileron));
    }
    r.phase = f.phase(); r.dist = f.touchdown().distance; r.sink = f.touchdown().sink; r.t = f.seconds_flown();
    r.bank_td = last_bank; r.pitch_td = last_pitch; r.v_td = last_v;
    return r;
}

int main(int argc, char **argv) {
    const char *mode = argc > 1 ? argv[1] : "calm";
    if (!std::strcmp(mode, "calm")) {
        for (Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
            Result r = throw_once(a, 0, 1, true);
            std::printf("%s calm: %s dist=%.2f sink=%.3f hmax=%.2f vmin=%.3f bankmax=%.4f t=%.2f bank_td=%.3f pitch_td=%.2f v_td=%.2f\n",
                        a == Airframe::Span50 ? "50cm" : "EasyStar", r.phase == Phase::Landed ? "LANDED" : r.phase == Phase::Crashed ? "CRASHED" : "FLYING",
                        r.dist, r.sink, r.hmax, r.vmin, r.bankmax, r.t, r.bank_td, r.pitch_td, r.v_td);
        }
        return 0;
    }
    // wind sweep: seeds 1..N
    const int n = argc > 2 ? std::atoi(argv[2]) : 50;
    for (Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
        for (double w : {0.0, 0.1, 0.3, 0.5, 1.0, 2.0, 3.0, 4.0}) {
            int landed = 0, crashed = 0, flying = 0, sinkfail = 0, bankfail = 0, pitchfail = 0, speedfail = 0;
            for (int seed = 1; seed <= n; ++seed) {
                Result r = throw_once(a, w, static_cast<unsigned>(seed), false);
                if (r.phase == Phase::Landed) ++landed; else if (r.phase == Phase::Crashed) {
                    ++crashed;
                    if (r.sink >= 2.0) ++sinkfail;
                    if (std::fabs(r.bank_td) >= 35) ++bankfail;
                    if (r.pitch_td <= -25) ++pitchfail;
                    if (r.v_td >= 10) ++speedfail;
                } else ++flying;
            }
            std::printf("%s wind %.1f: landed %d/%d crashed %d (sink>=2: %d, |bank|>=35: %d, pitch<=-25: %d, V>=10: %d) still flying %d\n",
                        a == Airframe::Span50 ? "50cm" : "EasyStar", w, landed, n, crashed, sinkfail, bankfail, pitchfail, speedfail, flying);
        }
    }
}
