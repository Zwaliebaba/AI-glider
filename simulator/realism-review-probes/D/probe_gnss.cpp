// Review D: satellite navigation. Part 1: errors that are always there (delay other than the 120 ms
// the estimator assumes, the receiver's own filter, more noise), flown through the test's 15
// "holds" flights. Part 2: faults in level flight and in the 20 degree circle.
#include "harness.h"

int main(int count, char **arguments) {
    const int part = count > 1 ? std::atoi(arguments[1]) : 0;
    if (part == 1 || part == 2) {
        header();
        for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
            if (part == 1) {
                for (const unsigned delay : {120u, 20u, 220u, 320u, 520u}) {
                    g_inject = Inject{};
                    g_inject.gnss_delay_ms = delay;
                    char name[64];
                    std::snprintf(name, sizeof name, "fix arrives %u ms late", delay);
                    line(name, a, sweep(a, {0.0, 2.0, 4.0}, 5));
                }
            } else {
                for (const double tau : {0.2, 0.5, 1.0}) {
                    g_inject = Inject{};
                    g_inject.gnss_filter_tau = tau;
                    char name[64];
                    std::snprintf(name, sizeof name, "receiver smooths velocity, %.1f s", tau);
                    line(name, a, sweep(a, {0.0, 2.0, 4.0}, 5));
                }
                for (const double gain : {3.0, 6.0}) {
                    g_inject = Inject{};
                    g_inject.gnss_noise_gain = gain;
                    char name[64];
                    std::snprintf(name, sizeof name, "all GNSS errors times %.0f", gain);
                    line(name, a, sweep(a, {0.0, 2.0, 4.0}, 5));
                }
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
                broken_line("none", a, broken(a, 11, 2, nullptr, 60, circle));
                broken_line("simulator's fault: silent", a, broken(a, 11, 2, [](Flight &f) { f.set_fault(Fault::Gnss); }, 60, circle));
                g_inject = Inject{};
                g_inject.gnss_frozen = true;
                broken_line("repeats its last fix", a, broken(a, 11, 2, start, 60, circle));
                g_inject = Inject{};
                g_inject.gnss_outage_period = 10, g_inject.gnss_outage_length = 3;
                broken_line("silent 3 s in every 10 s", a, broken(a, 11, 2, start, 60, circle));
                for (const double jump : {10.0, 30.0}) {
                    g_inject = Inject{};
                    g_inject.gnss_jump[0] = jump, g_inject.gnss_jump_seconds = 10;
                    char name[64];
                    std::snprintf(name, sizeof name, "position jumps %.0f m for 10 s", jump);
                    broken_line(name, a, broken(a, 11, 2, start, 60, circle));
                }
                for (const double step : {1.0, 3.0}) {
                    g_inject = Inject{};
                    g_inject.gnss_vel_step[0] = step, g_inject.gnss_vel_step[1] = -step, g_inject.gnss_jump_seconds = 10;
                    char name[64];
                    std::snprintf(name, sizeof name, "velocity off by %.0f m/s N and E, 10 s", step);
                    broken_line(name, a, broken(a, 11, 2, start, 60, circle));
                }
                g_inject = Inject{};
                g_inject.gnss_ramp[0] = 1.0;
                broken_line("position creeps 1 m/s", a, broken(a, 11, 2, start, 60, circle));
                g_inject = Inject{};
                g_inject.gnss_ramp[2] = -0.5;
                broken_line("height creeps up 0.5 m/s", a, broken(a, 11, 2, start, 60, circle));
            }
        }
        g_inject = Inject{};
    }
}
