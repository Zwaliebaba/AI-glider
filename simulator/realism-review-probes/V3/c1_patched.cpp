// Verifier 3, claim 1: throw with launch speed / bank / pitch changed (patched copy of flight.cpp).
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "flight.h"
extern double v3_launch_speed, v3_launch_bank_deg, v3_launch_pitch_deg, v3_gust_scale;
static Channels neutral() { Channels c{}; c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1; return c; }
struct Result { Phase phase; double dist, sink, hmax, vmin, bankmax, t; };
static Result throw_once(Airframe a, double wind, unsigned seed) {
    Flight f(seed);
    f.set_airframe(a);
    f.set_wind(wind);
    f.set_channels(neutral());
    f.advance(1);
    f.launch();
    Result r{}; r.vmin = 1e9;
    while (f.phase() == Phase::Flying && f.seconds_flown() < 60) {
        f.advance(0.001);
        if (f.phase() != Phase::Flying) break;
        r.hmax = std::max(r.hmax, f.height());
        if (f.seconds_flown() > 0.3) r.vmin = std::min(r.vmin, f.airspeed());
        r.bankmax = std::max(r.bankmax, std::fabs(rad_to_deg(quat_roll(f.aircraft().state.attitude))));
    }
    r.phase = f.phase(); r.dist = f.touchdown().distance; r.sink = f.touchdown().sink; r.t = f.seconds_flown();
    return r;
}
static const char *name(Phase p) { return p == Phase::Landed ? "LANDED " : p == Phase::Crashed ? "CRASHED" : "FLYING "; }
static void line(const char *what, double x, const Result &r) {
    std::printf("  %s %-9g %s dist=%6.2f sink=%.3f t=%.2f hmax=%.2f vmin=%.3f bankmax=%7.3f\n", what, x, name(r.phase), r.dist, r.sink, r.t, r.hmax, r.vmin, r.bankmax);
}
int main() {
    std::printf("nominal (must equal the stock library: 18.15 m, 1.622 m/s)\n");
    line("50cm bank", 0, throw_once(Airframe::Span50, 0, 1));
    line("ES   bank", 0, throw_once(Airframe::EasyStar, 0, 1));
    std::printf("bank at release, calm, 50 cm\n");
    for (double b : {1e-9, 1e-6, 1e-4, 1e-3, 3e-3, 0.01, 0.03, 0.1, 0.3, 1.0, 3.0, 5.0, 10.0}) { v3_launch_bank_deg = b; line("bank deg", b, throw_once(Airframe::Span50, 0, 1)); }
    std::printf("bank at release, calm, EasyStar\n");
    for (double b : {0.01, 0.1, 1.0, 3.0, 5.0, 10.0, 20.0}) { v3_launch_bank_deg = b; line("bank deg", b, throw_once(Airframe::EasyStar, 0, 1)); }
    v3_launch_bank_deg = 0;
    std::printf("launch speed, calm, wings exactly level, 50 cm\n");
    for (double v = 5.0; v <= 9.01; v += 0.25) { v3_launch_speed = v; line("speed", v, throw_once(Airframe::Span50, 0, 1)); }
    std::printf("launch speed, calm, 0.5 deg of bank at release, 50 cm\n");
    v3_launch_bank_deg = 0.5;
    for (double v = 5.0; v <= 9.01; v += 0.25) { v3_launch_speed = v; line("speed", v, throw_once(Airframe::Span50, 0, 1)); }
    v3_launch_bank_deg = 0;
    std::printf("launch speed x wind, 50 cm, landed of 30 seeds (wings level at release)\n          wind:");
    const double winds[] = {0, 0.3, 1, 2, 3, 4};
    for (double w : winds) std::printf(" %5.1f", w);
    std::printf("\n");
    for (double v : {5.0, 5.5, 6.0, 6.5, 7.0, 7.25, 7.5, 7.75, 8.0, 8.5}) {
        v3_launch_speed = v;
        std::printf("  speed %5.2f:", v);
        for (double w : winds) { int n = 0; for (unsigned s = 1; s <= 30; ++s) n += throw_once(Airframe::Span50, w, s).phase == Phase::Landed; std::printf(" %5d", n); }
        std::printf("\n");
    }
    std::printf("launch speed x wind, EasyStar, landed of 30 seeds\n");
    for (double v : {7.0, 7.5, 8.0, 9.0, 10.0}) {
        v3_launch_speed = v;
        std::printf("  speed %5.2f:", v);
        for (double w : winds) { int n = 0; for (unsigned s = 1; s <= 30; ++s) n += throw_once(Airframe::EasyStar, w, s).phase == Phase::Landed; std::printf(" %5d", n); }
        std::printf("\n");
    }
    v3_launch_speed = 7.5;
    std::printf("pitch at release, calm, 50 cm, 0.5 deg of bank\n");
    v3_launch_bank_deg = 0.5;
    for (double p : {-5.0, -2.0, 0.0, 3.0, 6.0, 10.0}) { v3_launch_pitch_deg = p; line("pitch", p, throw_once(Airframe::Span50, 0, 1)); }
}
