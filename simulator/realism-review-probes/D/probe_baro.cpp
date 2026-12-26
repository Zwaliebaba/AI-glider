// Review D: barometer. Part 1: static-pressure error with airspeed and with throttle, flown through
// the test's 15 "holds" flights. Part 2: faults.
#include "harness.h"

int main(int count, char **arguments) {
    const int part = count > 1 ? std::atoi(arguments[1]) : 0;
    if (part == 1 || part == 2) {
        header();
        for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
            if (part == 1) {
                for (const double cp : {-0.5, -0.2, 0.2, 0.5, 1.0}) {
                    g_inject = Inject{};
                    g_inject.baro_cp = cp;
                    char name[64];
                    std::snprintf(name, sizeof name, "static error %+.1f of dynamic pressure", cp);
                    line(name, a, sweep(a, {0.0, 2.0, 4.0}, 5));
                }
            } else {
                for (const double pa : {-30.0, -10.0, 10.0, 30.0}) {
                    g_inject = Inject{};
                    g_inject.baro_throttle = pa;
                    char name[64];
                    std::snprintf(name, sizeof name, "%+.0f Pa at full throttle", pa);
                    line(name, a, sweep(a, {0.0, 2.0, 4.0}, 5));
                }
                g_inject = Inject{};
                g_inject.baro_noise = 6;
                line("6 Pa more white noise", a, sweep(a, {0.0, 2.0, 4.0}, 5));
            }
        }
    }
    if (part == 3) {
        const auto start = [](Flight &f) { g_inject.start_ms = f.now_ms(); };
        std::printf("\nFaults in level flight. Seed 11, wind 2 m/s, watched for 60 s (180 s where said).\n");
        broken_header();
        for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
            g_inject = Inject{};
            broken_line("none", a, broken(a, 11, 2, nullptr));
            broken_line("simulator's fault: silent", a, broken(a, 11, 2, [](Flight &f) { f.set_fault(Fault::Barometer); }));
            g_inject = Inject{};
            g_inject.baro_frozen = true;
            broken_line("repeats its last reading", a, broken(a, 11, 2, start));
            broken_line("repeats its last reading, 180 s", a, broken(a, 11, 2, start, 180));
            for (const double ramp : {0.03, 0.5, -0.5, 2.0, -2.0}) {
                g_inject = Inject{};
                g_inject.baro_ramp = ramp;
                char name[64];
                std::snprintf(name, sizeof name, "drifts %+.2f Pa/s (%+.2f m/min)", ramp, -ramp / 12.02 * 60);
                broken_line(name, a, broken(a, 11, 2, start));
                if (ramp == 0.03 || ramp == 0.5 || ramp == -0.5) {
                    std::snprintf(name, sizeof name, "drifts %+.2f Pa/s, 180 s", ramp);
                    broken_line(name, a, broken(a, 11, 2, start, 180));
                }
            }
            for (const double step : {30.0, -30.0, 100.0, -100.0}) {
                g_inject = Inject{};
                g_inject.baro_step = step;
                char name[64];
                std::snprintf(name, sizeof name, "jumps %+.0f Pa (%+.1f m)", step, -step / 12.02);
                broken_line(name, a, broken(a, 11, 2, start));
            }
        }
        g_inject = Inject{};
    }
}
