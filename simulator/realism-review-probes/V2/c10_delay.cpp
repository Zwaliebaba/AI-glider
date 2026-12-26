// Claim 10: extra pure delay between the supervisor's output and the servo, and the real boards' known timing.
#include <cstdlib>
#include <cstring>
#include "v2_harness.h"
#include "hooks.h"
int main(int argc, char **argv) {
    const char *mode = argc > 1 ? argv[1] : "delay";
    for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) {
        if (argc > 2 && ((argv[2][0] == '5') != (af == Airframe::Span50))) continue;
        if (!std::strcmp(mode, "delay")) {
            for (int d : {0, 10, 20, 30, 40, 50, 60, 80}) {
                g_h = Hooks{}; g_h.servo = true; g_h.post_delay_ms = d;
                char label[64]; std::snprintf(label, sizeof label, "pure delay +%d ms", d);
                holds15(label, af, [](Flight &) {});
            }
        } else if (!std::strcmp(mode, "board")) {
            // wire 1 ms and loop wait 2 ms before the latch; 20 ms pulse period; 2 ms pulse after it
            for (int phase : {0, 5, 10, 15}) {
                g_h = Hooks{}; g_h.servo = true; g_h.pre_delay_ms = 3; g_h.pwm_period_ms = 20; g_h.pwm_phase_ms = phase; g_h.post_delay_ms = 2;
                char label[64]; std::snprintf(label, sizeof label, "board timing, latch phase %d ms", phase);
                holds15(label, af, [](Flight &) {});
            }
            for (int more : {10, 20, 30, 40}) {
                g_h = Hooks{}; g_h.servo = true; g_h.pre_delay_ms = 3; g_h.pwm_period_ms = 20; g_h.pwm_phase_ms = 7; g_h.post_delay_ms = 2 + more;
                char label[64]; std::snprintf(label, sizeof label, "board timing + %d ms dead time", more);
                holds15(label, af, [](Flight &) {});
            }
        } else if (!std::strcmp(mode, "lag")) {
            for (double tau : {0.04, 0.08, 0.15}) {
                g_h = Hooks{}; g_h.servo = true; g_h.servo_tau = tau;
                char label[64]; std::snprintf(label, sizeof label, "first-order lag %.0f ms", tau * 1000);
                holds15(label, af, [](Flight &) {});
            }
        } else if (!std::strcmp(mode, "long")) {
            for (int d : {100, 160, 240}) {
                g_h = Hooks{}; g_h.servo = true; g_h.post_delay_ms = d;
                char label[64]; std::snprintf(label, sizeof label, "pure delay +%d ms", d);
                holds15(label, af, [](Flight &) {});
            }
        }
    }
}
