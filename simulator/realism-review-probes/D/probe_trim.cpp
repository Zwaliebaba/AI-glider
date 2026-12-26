// Review D: a surface that does not stand where the servo was told, by a fixed amount (centring
// of the servo, length of the pushrod). The autopilot's commands reach the servos without any
// trim. Through the test's 15 "holds" flights. Positive elevator pitches up, positive rudder and
// aileron turn right.
#include "harness.h"

namespace {
const double deg = SIM_PI / 180;

void run(Airframe a, const char *surface, int index, double offset) {
    g_inject = Inject{};
    g_inject.servo = true;
    g_inject.servo_offset[index] = offset * deg;
    char name[64];
    std::snprintf(name, sizeof name, "%s stands %+.0f deg off", surface, offset);
    const Worst w = sweep(a, {0.0, 2.0, 4.0}, 5);
    line(name, a, w);
    std::printf("      level: bank mean %.2f..%.2f deg, speed mean %.3f, lowest %.3f, throttle %.2f | circle: bank %.1f..%.1f off target, lowest speed %.3f\n",
                w.level_bank_mean.low, w.level_bank_mean.high, w.level_speed_mean.mean(), w.level_speed_low.low, w.level_throttle_mean.mean(),
                w.circle_bank_low.low, w.circle_bank_high.high, w.circle_speed_low.low);
}
}  // namespace

int main(int count, char **arguments) {
    const int part = count > 1 ? std::atoi(arguments[1]) : 1;
    header();
    if (part == 1) {
        for (const double offset : {1.0, 2.0, 3.0}) run(Airframe::Span50, "rudder", 2, offset);
        for (const double offset : {2.0, -2.0}) run(Airframe::Span50, "elevator", 0, offset);
    }
    if (part == 2) {
        for (const double offset : {1.0, 2.0, 3.0}) run(Airframe::EasyStar, "aileron", 1, offset);
        run(Airframe::EasyStar, "rudder", 2, 2.0);
        for (const double offset : {2.0, -2.0}) run(Airframe::EasyStar, "elevator", 0, offset);
    }
    g_inject = Inject{};
}
