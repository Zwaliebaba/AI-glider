// Claim 3b: the radio-loss circle of the autopilot (20 deg, motor off; scenario radio_loss of autopilot_test,
// wind 2 m/s) inside a Gaussian thermal that is centred on the glider when the radio is lost and drifts
// with the mean wind of that height. usage: c3_thermal core radius seeds [airframe 0/1]
#include <cstdlib>
#include "v2_harness.h"
#include "hooks.h"
int main(int argc, char **argv) {
    const double core = argc > 1 ? atof(argv[1]) : 1.5, radius = argc > 2 ? atof(argv[2]) : 40;
    const int seeds = argc > 3 ? atoi(argv[3]) : 5;
    const double wind = 2;
    for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) {
        if (argc > 4 && (atoi(argv[4]) == 1) != (af == Airframe::EasyStar)) continue;
        int airborne = 0, landed = 0, crashed = 0; double tsum = 0, maxh = 0;
        for (unsigned seed = 1; seed <= (unsigned)seeds; ++seed) {
            g_h = Hooks{};
            Flight f(seed); f.set_airframe(af); f.set_wind(wind);
            const Channels c = sticks_after_climb(f); f.set_channels(c); f.advance(10);
            f.set_radio(false); f.advance(1);
            g_h.thermal_core = core; g_h.thermal_radius = radius;
            g_h.thermal_x0 = f.aircraft().state.position.x; g_h.thermal_y0 = f.aircraft().state.position.y; g_h.thermal_t0_ms = f.now_ms();
            const Vec3 w = f.wind();  // contains the gust of the moment; use the mean profile instead
            (void)w;
            const double profile = std::log(std::max(0.5, f.height()) / 0.03) / std::log(10 / 0.03);
            g_h.thermal_drift_x = -wind * profile; g_h.thermal_drift_y = 0;
            const double t0 = f.seconds_flown(); double top = f.height();
            for (int i = 0; i < 600 * 10 && f.phase() == Phase::Flying; ++i) { f.advance(0.1); top = std::max(top, f.height()); }
            const double dx = f.aircraft().state.position.x, dy = f.aircraft().state.position.y;
            std::printf("  %s seed %u: %s after %.0f s, height now %.0f m, highest %.0f m, %.0f m from the pilot, mode %d\n", af == Airframe::Span50 ? "50cm" : "ES", seed,
                f.phase() == Phase::Flying ? "AIRBORNE" : f.phase() == Phase::Landed ? "landed" : "crashed", f.seconds_flown() - t0, f.height(), top, std::hypot(dx, dy), (int)f.supervisor().mode);
            if (f.phase() == Phase::Flying) ++airborne; else if (f.phase() == Phase::Landed) ++landed; else ++crashed;
            tsum += f.seconds_flown() - t0; maxh = std::max(maxh, top);
        }
        std::printf("%s thermal core %.1f m/s radius %.0f m: still airborne after 600 s %d/%d, landed %d, crashed %d, highest %.0f m\n", af == Airframe::Span50 ? "50cm" : "ES", core, radius, airborne, seeds, landed, crashed, maxh);
    }
}
