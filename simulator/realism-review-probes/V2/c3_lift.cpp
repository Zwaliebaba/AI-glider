// Claim 3a: level flight under the autopilot in uniformly rising air (calm otherwise, seed 1; the wind
// argument adds the simulator's own gusts). The updraught starts when the autopilot is switched on.
#include <cstdlib>
#include "v2_harness.h"
#include "hooks.h"
int main(int argc, char **argv) {
    const double wind = argc > 1 ? atof(argv[1]) : 0;
    for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) {
        for (double up : {0.0, 0.4, 0.6, 0.8, 1.0, 1.5, 2.0}) {
            g_h = Hooks{};
            Flight f(1); f.set_airframe(af); f.set_wind(wind);
            Channels c = sticks_after_climb(f); f.set_channels(c); f.advance(0.1);
            g_h.updraught = up;
            const double target = f.autopilot().target.height;  // taken at engage
            double h15 = 0, h60 = 0, h75 = 0, h30 = 0; Stat thr, spd; double peak = -1e9;
            for (int i = 1; i <= 75 * 50 && f.phase() == Phase::Flying; ++i) {
                f.advance(0.02);
                const double dh = height_h(f) - f.autopilot().target.height;
                if (i == 15 * 50) h15 = dh; if (i == 30 * 50) h30 = dh; if (i == 60 * 50) h60 = dh; if (i == 75 * 50) h75 = dh;
                if (i > 30 * 50) { thr.add(f.controls().throttle); spd.add(f.airspeed()); }
                peak = std::max(peak, dh);
            }
            std::printf("%s updraught %.1f m/s: above target after 15/30/60/75 s: %6.1f %6.1f %6.1f %6.1f m; climb 30-75 s %.2f m/s; mean throttle %.3f; airspeed %.2f; mode %d\n",
                af == Airframe::Span50 ? "50cm" : "ES  ", up, h15, h30, h60, h75, (h75 - h30) / 45, thr.mean(), spd.mean(), (int)f.supervisor().mode);
            (void)target;
        }
    }
}
