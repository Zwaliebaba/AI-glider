// Review D: compass. Part 1: offsets of an uncalibrated compass, soft iron, and the field of the
// motor current, through the test's 15 "holds" flights. Part 2: faults.
#include "harness.h"

int main(int count, char **arguments) {
    const int part = count > 1 ? std::atoi(arguments[1]) : 0;
    if (part == 1 || part == 2) {
        header();
        for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
            if (part == 1) {
                for (const double hard : {0.1, 0.3, 1.0}) {
                    g_inject = Inject{};
                    g_inject.compass_hard[0] = hard, g_inject.compass_hard[1] = -hard;
                    char name[64];
                    std::snprintf(name, sizeof name, "offset %.1f of the field on x and y", hard);
                    line(name, a, sweep(a, {0.0, 2.0, 4.0}, 5));
                }
                g_inject = Inject{};
                g_inject.compass_soft[0] = 0.15, g_inject.compass_soft[1] = -0.15;
                line("soft iron +15 % x, -15 % y", a, sweep(a, {0.0, 2.0, 4.0}, 5));
            } else {
                for (const double current : {0.1, 0.3, 1.0}) {
                    g_inject = Inject{};
                    g_inject.compass_throttle[1] = current;
                    char name[64];
                    std::snprintf(name, sizeof name, "motor field %.1f on y at full throttle", current);
                    line(name, a, sweep(a, {0.0, 2.0, 4.0}, 5));
                }
                g_inject = Inject{};
                g_inject.compass_throttle[0] = 0.3, g_inject.compass_throttle[2] = 0.3;
                line("motor field 0.3 on x and z", a, sweep(a, {0.0, 2.0, 4.0}, 5));
            }
        }
    }
    if (part == 3) {
        const auto start = [](Flight &f) { g_inject.start_ms = f.now_ms(); };
        for (const bool circle : {false, true}) {
            std::printf("\nFaults %s. Seed 11, wind 2 m/s, watched for 60 s.\n", circle ? "in the 20 degree circle" : "in level flight");
            broken_header();
            for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
                g_inject = Inject{};
                broken_line("simulator's fault: silent", a, broken(a, 11, 2, [](Flight &f) { f.set_fault(Fault::Compass); }, 60, circle));
                g_inject.compass_frozen = true;
                broken_line("repeats its last reading", a, broken(a, 11, 2, start, 60, circle));
                for (const double step : {0.3, 1.0}) {
                    g_inject = Inject{};
                    g_inject.compass_step[1] = step;
                    char name[64];
                    std::snprintf(name, sizeof name, "offset jumps by %.1f of the field on y", step);
                    broken_line(name, a, broken(a, 11, 2, start, 60, circle));
                }
            }
        }
        g_inject = Inject{};
    }
}
