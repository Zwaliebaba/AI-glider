// Review D: how much the tuned autopilot depends on the servo model. The simulator has a 40 ms
// first-order lag and nothing else. Each line flies the test's 15 "holds" flights (wind 0, 2, 4;
// seeds 1-5) with one property of a real servo chain added.
#include "harness.h"

namespace {

void row(const char *name, Airframe a) {
    const Worst w = sweep(a, {0.0, 2.0, 4.0}, 5);
    line(name, a, w);
    std::printf("      level flight, worst flight: roll rate sd %.2f deg/s, rudder sd %.2f deg, aileron sd %.2f deg, bank mean %.2f..%.2f deg | circle bank %.1f..%.1f deg off target, circle lowest speed %.3f\n",
                w.level_roll_rate_sd.high, w.level_rudder_sd.high, w.level_aileron_sd.high, w.level_bank_mean.low, w.level_bank_mean.high,
                w.circle_bank_low.low, w.circle_bank_high.high, w.circle_speed_low.low);
}

}  // namespace

int main(int count, char **arguments) {
    const int part = count > 1 ? std::atoi(arguments[1]) : 0;
    const double deg = SIM_PI / 180;
    header();
    for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
        if (part == 1) {
            g_inject = Inject{};
            row("baseline (40 ms lag)", a);
            for (const unsigned dead : {10u, 20u, 40u}) {
                g_inject = Inject{};
                g_inject.servo = true;
                g_inject.servo_dead_ms = dead;
                char name[64];
                std::snprintf(name, sizeof name, "+ %u ms of pure delay", dead);
                row(name, a);
            }
        }
        if (part == 2) {
            for (const unsigned dead : {60u, 80u, 120u, 160u}) {
                g_inject = Inject{};
                g_inject.servo = true;
                g_inject.servo_dead_ms = dead;
                char name[64];
                std::snprintf(name, sizeof name, "+ %u ms of pure delay", dead);
                row(name, a);
            }
        }
        if (part == 3) {
            g_inject = Inject{};
            g_inject.servo = true;
            g_inject.pwm_period_ms = 20;
            row("pulses every 20 ms", a);
            g_inject.pwm_phase_ms = 4;
            g_inject.servo_dead_ms = 4;
            row("pulses every 20 ms + 4 ms + 4 ms", a);
            for (const double tau : {0.01, 0.08, 0.15}) {
                g_inject = Inject{};
                g_inject.servo_tau = tau;
                char name[64];
                std::snprintf(name, sizeof name, "lag %.0f ms instead of 40 ms", 1000 * tau);
                row(name, a);
            }
        }
        if (part == 4) {
            for (const double rate : {300.0, 120.0, 60.0}) {
                g_inject = Inject{};
                g_inject.servo = true;
                g_inject.servo_rate = rate * deg;
                char name[64];
                std::snprintf(name, sizeof name, "surface rate limit %.0f deg/s", rate);
                row(name, a);
            }
            for (const double band : {0.25, 0.5, 1.0}) {
                g_inject = Inject{};
                g_inject.servo = true;
                g_inject.servo_deadband = band * deg;
                char name[64];
                std::snprintf(name, sizeof name, "dead band +-%.2f deg of surface", band);
                row(name, a);
            }
        }
        if (part == 5) {
            for (const double play : {0.5, 1.0, 2.0, 4.0}) {
                g_inject = Inject{};
                g_inject.servo = true;
                g_inject.servo_backlash = play * deg;
                char name[64];
                std::snprintf(name, sizeof name, "play %.1f deg of surface in total", play);
                row(name, a);
            }
        }
        if (part == 6) {
            // A servo chain as it is likely to be built. Small servo: 0.10 s for 60 deg at the arm,
            // half of that at the surface, so 300 deg/s; its own loop modelled as a 10 ms lag.
            g_inject = Inject{};
            g_inject.servo = true;
            g_inject.pwm_period_ms = 20;
            g_inject.pwm_phase_ms = 4;
            g_inject.servo_dead_ms = 6;
            g_inject.servo_tau = 0.010;
            g_inject.servo_rate = 300 * deg;
            g_inject.servo_deadband = 0.2 * deg;
            g_inject.servo_backlash = 1.0 * deg;
            row("likely chain, good servo", a);
            g_inject.servo_dead_ms = 15;
            g_inject.servo_tau = 0.020;
            g_inject.servo_rate = 150 * deg;
            g_inject.servo_deadband = 0.5 * deg;
            g_inject.servo_backlash = 2.0 * deg;
            row("likely chain, poor servo", a);
        }
    }
    g_inject = Inject{};
}
