// Claim 4: which contact point touches first, and at what bank and ground speed, in the radio-loss circle
// flown by the autopilot (scenario radio_loss of autopilot_test, here for wind 0/2/4 and N seeds). Unpatched library.
#include <algorithm>
#include <cstdlib>
#include <vector>
#include "v2_harness.h"
static int lowest_point(const Aircraft &a, double *bank_tip_first = nullptr) {
    const AircraftState &s = a.state;
    const Panel &tip = a.panels[WING_PANELS_PER_HALF - 1];
    const double scale = a.config.span / 0.8;
    const Vec3 points[] = {vec3(0.13 * scale, 0, 0.02), vec3(0, 0, 0.04), vec3(-a.config.tail_arm - 0.05, 0, 0.01),
                           vec3(0, tip.position.y, tip.position.z), vec3(0, -tip.position.y, tip.position.z)};
    int best = 0; double lowest = -1e9;
    for (int i = 0; i < 5; ++i) { const double z = s.position.z + quat_rotate(s.attitude, points[i]).z; if (z > lowest) { lowest = z; best = i; } }
    (void)bank_tip_first;
    return best;
}
int main(int argc, char **argv) {
    const int seeds = argc > 1 ? atoi(argv[1]) : 20;
    // geometry: smallest bank at which a tip is the lowest point, for the pitch of a glide (-3 deg) and level
    for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) {
        Flight f(1); f.set_airframe(af);
        Aircraft a = f.aircraft();
        for (double pitch : {-6.0, -3.0, 0.0, 3.0}) {
            double first = -1;
            for (double b = 0; b < 40; b += 0.05) { a.state.attitude = quat_from_euler(deg_to_rad(b), deg_to_rad(pitch), 0); a.state.position = vec3(0, 0, -1); if (lowest_point(a) >= 3) { first = b; break; } }
            std::printf("%s pitch %+.0f deg: a tip is the first point to touch above %.1f deg of bank\n", af == Airframe::Span50 ? "50cm" : "ES  ", pitch, first);
        }
    }
    const char *names[] = {"nose", "belly", "tail", "tip", "tip"};
    for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) for (double wind : {0.0, 2.0, 4.0}) {
        int landed = 0, crashed = 0, tipfirst = 0, strict = 0, n = 0; std::vector<double> gs, bk, sk, as;
        for (unsigned seed = 1; seed <= (unsigned)seeds; ++seed) {
            Flight f(seed); f.set_airframe(af); f.set_wind(wind);
            const Channels c = sticks_after_climb(f); f.set_channels(c); f.advance(10);
            f.set_radio(false); f.advance(1);
            Vec3 v = f.aircraft().state.velocity; double airspeed = 0;
            for (int i = 0; i < 300 * 1000 && f.phase() == Phase::Flying; ++i) { v = f.aircraft().state.velocity; airspeed = f.airspeed(); f.advance(0.001); }
            if (f.phase() == Phase::Flying) continue;
            ++n;
            const int p = lowest_point(f.aircraft());
            const double ground = std::hypot(v.x, v.y), bank = roll_deg(f);
            gs.push_back(ground); bk.push_back(std::fabs(bank)); sk.push_back(v.z); as.push_back(airspeed);
            if (f.phase() == Phase::Landed) ++landed; else ++crashed;
            if (p >= 3) ++tipfirst;
            if (f.phase() == Phase::Landed && p < 3 && ground < 10) ++strict;
            if (argc > 2) std::printf("   seed %u %s first %s bank %.1f ground %.1f air %.1f sink %.2f\n", seed, f.phase() == Phase::Landed ? "landed" : "crashed", names[p], bank, ground, airspeed, v.z);
        }
        auto med = [](std::vector<double> x) { std::sort(x.begin(), x.end()); return x.empty() ? 0.0 : x[x.size() / 2]; };
        auto mx = [](const std::vector<double> &x) { return x.empty() ? 0.0 : *std::max_element(x.begin(), x.end()); };
        auto mn = [](const std::vector<double> &x) { return x.empty() ? 0.0 : *std::min_element(x.begin(), x.end()); };
        std::printf("%s W10=%.0f: 'landed' %d/%d, tip first %d/%d, landed by 'no tip first and ground speed < 10' %d/%d | bank median %.1f (%.1f..%.1f), ground speed median %.1f (%.1f..%.1f), airspeed median %.1f, sink median %.2f max %.2f\n",
            af == Airframe::Span50 ? "50cm" : "ES  ", wind, landed, n, tipfirst, n, strict, n, med(bk), mn(bk), mx(bk), med(gs), mn(gs), mx(gs), med(as), med(sk), mx(sk));
    }
}
