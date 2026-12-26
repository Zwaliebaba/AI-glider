// Review D: airspeed tube. Part 1: a scale error of the installed tube (the flow around pod and
// wing, tube losses), which the simulator limits to the chip's own 3 % of pressure. Part 2: what a
// partly blocked, leaking, stuck or drifting tube does, against the simulator's "reads zero".
#include "harness.h"

int main(int count, char **arguments) {
    const int part = count > 1 ? std::atoi(arguments[1]) : 0;
    if (part == 0 || part == 1) {
        std::printf("PART 1: speed read too high or too low by the given share (pressure by its square). 15 flights per line: wind 0, 2, 4; seeds 1-5\n");
        header();
        for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
            for (const double speed_error : {0.0, -0.10, -0.05, 0.05, 0.10, 0.15, 0.20}) {
                g_inject = Inject{};
                g_inject.pitot_scale = (1 + speed_error) * (1 + speed_error) - 1;
                char name[64];
                std::snprintf(name, sizeof name, "tube reads %+.0f %% of speed", 100 * speed_error);
                const Worst w = sweep(a, {0.0, 2.0, 4.0}, 5);
                line(name, a, w);
                std::printf("      true airspeed, share of cruise: level mean %.3f lowest %.3f | circle mean %.3f lowest %.3f | throttle level %.2f circle %.2f\n",
                            w.level_speed_mean.mean(), w.level_speed_low.low, w.circle_speed_mean.mean(), w.circle_speed_low.low,
                            w.level_throttle_mean.mean(), w.circle_throttle_mean.mean());
            }
        }
    }
    if (part == 0 || part == 2) {
        std::printf("\nPART 2: faults 20 s after the autopilot took over, watched for 60 s. Seed 11, wind 2 m/s, as the test's broken_sensor.\n");
        broken_header();
        for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
            const auto start = [](Flight &f) { g_inject.start_ms = f.now_ms(); };
            g_inject = Inject{};
            broken_line("none", a, broken(a, 11, 2, nullptr));
            broken_line("simulator's fault: reads zero", a, broken(a, 11, 2, [](Flight &f) { f.set_fault(Fault::Airspeed); }));
            for (const double share : {-0.3, -0.5, -0.75, -0.9, 0.3, 0.5, 1.0}) {
                g_inject = Inject{};
                g_inject.pitot_fault_scale = share;
                char name[64];
                std::snprintf(name, sizeof name, "pressure times %.2f (speed x %.2f)", 1 + share, std::sqrt(1 + share));
                broken_line(name, a, broken(a, 11, 2, start));
            }
            g_inject = Inject{};
            g_inject.pitot_frozen = true;
            broken_line("stuck at its last reading", a, broken(a, 11, 2, start));
            for (const double ramp : {-0.5, 0.5, 2.0}) {
                g_inject = Inject{};
                g_inject.pitot_ramp = ramp;
                char name[64];
                std::snprintf(name, sizeof name, "drifts %+.1f Pa/s", ramp);
                broken_line(name, a, broken(a, 11, 2, start));
            }
            g_inject = Inject{};
        }
    }
}
