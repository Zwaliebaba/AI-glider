// Claim 2b: the autopilot (15 flights of holds) with one surface standing off by a fixed angle.
#include <cstdlib>
#include "v2_harness.h"
#include "hooks.h"
int main() {
    for (double r : {1.0, 2.0, 3.0, -3.0}) {
        g_h = Hooks{}; g_h.servo = true; g_h.servo_offset[2] = deg_to_rad(r);
        char label[64]; std::snprintf(label, sizeof label, "rudder off by %+.0f deg", r);
        holds15(label, Airframe::Span50, [](Flight &) {});
    }
    for (double a : {1.0, 2.0, 3.0}) {
        g_h = Hooks{}; g_h.servo = true; g_h.servo_offset[1] = deg_to_rad(a);
        char label[64]; std::snprintf(label, sizeof label, "aileron off by %+.0f deg", a);
        holds15(label, Airframe::EasyStar, [](Flight &) {});
    }
    for (double r : {2.0, 3.0}) {
        g_h = Hooks{}; g_h.servo = true; g_h.servo_offset[2] = deg_to_rad(r);
        char label[64]; std::snprintf(label, sizeof label, "rudder off by %+.0f deg", r);
        holds15(label, Airframe::EasyStar, [](Flight &) {});
    }
    for (double e : {2.0, -2.0}) {
        g_h = Hooks{}; g_h.servo = true; g_h.servo_offset[0] = deg_to_rad(e);
        char label[64]; std::snprintf(label, sizeof label, "elevator off by %+.0f deg", e);
        holds15(label, Airframe::Span50, [](Flight &) {});
        holds15(label, Airframe::EasyStar, [](Flight &) {});
    }
}
