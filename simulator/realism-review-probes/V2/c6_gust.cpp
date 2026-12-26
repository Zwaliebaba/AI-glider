// Claim 6: the simulator's gusts against the low-altitude Dryden model of MIL-F-8785C (own implementation in
// src/flight.cpp), with and without the roll gust. Level part of holds(): wind 4 m/s, seeds 1..N.
#include <cstdlib>
#include <cstring>
#include "v2_harness.h"
#include "hooks.h"
struct Row { Stat speed_sd, bank_sd, low, err, gu, gv, gw, gp, height_sd; double worst_low = 9, worst_err = 0; };
static Row level(Airframe af, double wind, int seeds, int model, bool roll) {
    Row r;
    for (unsigned seed = 1; seed <= (unsigned)seeds; ++seed) {
        g_h = Hooks{}; g_h.gust_model = model; g_h.roll_gust = roll;
        Flight f(seed); f.set_airframe(af); f.set_wind(wind);
        Channels c = sticks_after_climb(f); f.set_channels(c); f.advance(15.1);
        Stat v, b, gu, gv, gw, gp, hh; double lo = 9e9, err = 0;
        for (int i = 0; i < 60 * 50 && f.phase() == Phase::Flying; ++i) {
            f.advance(0.02);
            v.add(f.airspeed()); b.add(roll_deg(f)); lo = std::min(lo, f.airspeed()); hh.add(height_h(f));
            err = std::max(err, std::fabs((double)estimator_airspeed_now(&f.autopilot().estimator) - f.airspeed()));
            const Vec3 g = f.gust(); gu.add(g.x); gv.add(g.y); gw.add(g.z); gp.add(rad_to_deg(f.gust_roll()));
        }
        r.speed_sd.add(v.sd()); r.bank_sd.add(b.sd()); r.low.add(lo / cruise(f)); r.err.add(err); r.height_sd.add(hh.sd());
        r.gu.add(gu.rms()); r.gv.add(gv.rms()); r.gw.add(gw.rms()); r.gp.add(gp.rms());
        r.worst_low = std::min(r.worst_low, lo / cruise(f)); r.worst_err = std::max(r.worst_err, err);
    }
    return r;
}
int main(int argc, char **argv) {
    const int seeds = argc > 1 ? atoi(argv[1]) : 20;
    const double wind = argc > 2 ? atof(argv[2]) : 4;
    const char *names[] = {"simulator", "simulator + MIL roll gust", "MIL Dryden", "MIL Dryden + roll gust"};
    for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) for (int k = 0; k < 4; ++k) {
        const Row r = level(af, wind, seeds, k / 2, k % 2);
        std::printf("%s W10=%.0f %-26s: gust rms u %.2f v %.2f w %.2f m/s, p %.1f deg/s | airspeed sd %.2f m/s, lowest speed %.2f of cruise (mean of flights %.2f), estimator speed error worst %.2f (mean %.2f) m/s, bank sd %.2f deg, height sd %.2f m\n",
            af == Airframe::Span50 ? "50cm" : "ES  ", wind, names[k], r.gu.mean(), r.gv.mean(), r.gw.mean(), r.gp.mean(), r.speed_sd.mean(), r.worst_low, r.low.mean(), r.worst_err, r.err.mean(), r.bank_sd.mean(), r.height_sd.mean());
        std::fflush(stdout);
    }
    if (argc > 3) {
        for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) for (int k = 1; k < 4; ++k) {
            g_h = Hooks{}; const int model = k / 2; const bool roll = k % 2;
            // holds15 resets nothing, so the hooks are set through the setup call
            holds15(names[k], af, [model, roll](Flight &) { g_h = Hooks{}; g_h.gust_model = model; g_h.roll_gust = roll; });
        }
    }
}
