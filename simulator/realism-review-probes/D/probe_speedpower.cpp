// Review D: what a wrong airspeed scale costs in speed and power. Level flight with the autopilot
// for 120 s (seed 1), still air and 2 m/s wind. "reads x %" is the error of the speed that the
// software computes from the tube, as a share of the true speed.
#include "harness.h"

int main() {
    std::printf("%-8s %-5s %-12s | %9s %9s %9s | %8s %8s | %8s | %s\n", "airframe", "wind", "tube reads", "true mean", "lowest", "believed", "throttle", "power", "height", "minutes on the simulator's battery");
    for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
        for (const double wind : {0.0, 2.0}) {
            for (const double error : {-0.156, -0.10, -0.05, 0.0, 0.05, 0.10}) {
                g_inject = Inject{};
                g_inject.pitot_scale = (1 + error) * (1 + error) - 1;
                Flight f(1);
                f.set_airframe(a);
                f.set_wind(wind);
                const Channels c = sticks_after_climb(f);
                f.set_channels(c);
                f.advance(20);
                const double target = static_cast<double>(f.autopilot().target.height);
                const double e0 = f.aircraft().state.energy_used;
                const Watch w = watch(f, 120);
                const double watts = (f.aircraft().state.energy_used - e0) / 120;
                const double wh = a == Airframe::Span50 ? 3.7 : 24.4;
                const double cruise = cruise_of(f);
                std::printf("%-8s %-5.0f %+5.1f %%      | %9.3f %9.3f %9.3f | %8.3f %6.2f W | %+7.2f m | %.0f\n", name_of(a), wind, 100 * error,
                            w.speed.mean() / cruise, w.speed.low / cruise, w.est_speed.mean() / cruise, w.throttle.mean(), watts,
                            w.height.mean() - target, wh / watts * 60);
                std::fflush(stdout);
            }
        }
    }
    g_inject = Inject{};
}
