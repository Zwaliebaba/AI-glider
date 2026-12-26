// Review D: where the 50 cm glider's bank loop gives way when pure delay is added between the
// flight software and the rudder. Per wind, 5 seeds each: spread of roll rate in level flight,
// largest bank in level flight, bands of the test missed. Then the rescue from a steep bank.
#include "harness.h"

int main(int count, char **arguments) {
    const int part = count > 1 ? std::atoi(arguments[1]) : 1;
    if (part == 1) {
        std::printf("%-22s | %-34s | %-34s | %-34s\n", "50 cm glider", "wind 0: rollSD  bank  missed", "wind 2: rollSD  bank  missed", "wind 4: rollSD  bank  missed");
        for (const unsigned dead : {0u, 10u, 20u, 30u, 40u, 50u, 60u, 70u}) {
            g_inject = Inject{};
            g_inject.servo = dead > 0;
            g_inject.servo_dead_ms = dead;
            std::printf("+ %2u ms of pure delay  |", dead);
            for (const double wind : {0.0, 2.0, 4.0}) {
                const Worst w = sweep(Airframe::Span50, {wind}, 5);
                std::printf(" %6.1f deg/s %6.1f deg  %d of 5 flights |", w.level_roll_rate_sd.high, std::max(-w.level_bank_low.low, w.level_bank_high.high), w.failed_flights);
            }
            std::printf("\n");
            std::fflush(stdout);
        }
    }
    if (part == 2) {
        const double deg = SIM_PI / 180;
        for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
            for (const double stick : {0.5, -0.5}) {
                g_inject = Inject{};
                rescue_line(stick > 0 ? "rescue, right (the test)" : "rescue, left (the test)", a, rescue(a, stick));
                for (const unsigned dead : {20u, 40u}) {
                    g_inject = Inject{};
                    g_inject.servo = true;
                    g_inject.servo_dead_ms = dead;
                    char name[64];
                    std::snprintf(name, sizeof name, "  + %u ms of pure delay", dead);
                    rescue_line(name, a, rescue(a, stick));
                }
                g_inject = Inject{};
                g_inject.servo = true;
                g_inject.servo_rate = 150 * deg;
                rescue_line("  surface rate limit 150 deg/s", a, rescue(a, stick));
                g_inject.servo_rate = 0;
                g_inject.servo_backlash = 2 * deg;
                rescue_line("  play 2 deg", a, rescue(a, stick));
                g_inject = Inject{};
                g_inject.pitot_scale = 1.1 * 1.1 - 1;
                rescue_line("  tube reads +10 % of speed", a, rescue(a, stick));
                g_inject = Inject{};
                g_inject.hand_sway_rate = 2 * deg;
                rescue_line("  hand sways 2 deg/s before the throw", a, rescue(a, stick));
            }
        }
    }
    g_inject = Inject{};
}
