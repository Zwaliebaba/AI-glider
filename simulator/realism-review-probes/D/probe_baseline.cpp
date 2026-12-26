// Review D: the baseline. Flies the test's "holds" flights on the patched copies with no error
// injected, prints the first flight in the test's own terms, and the worst over all flights.
#include "harness.h"

int main() {
    const Holds h = holds(Airframe::Span50, 0, 1);
    std::printf("50 cm, wind 0, seed 1 (compare with autopilot_test -v): attitude %.3f speed %.3f height %.3f position %.3f circle attitude %.3f "
                "level h %.3f..%.3f circle h %.3f..%.3f\n",
                h.level.tilt_error.high, h.level.speed_error.peak(), h.level.height_error.peak(), h.level.position_error.high,
                h.circle.tilt_error.high, h.level.height.low - h.target, h.level.height.high - h.target,
                h.circle.height.low - h.target, h.circle.height.high - h.target);
    header();
    for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
        for (const double wind : {0.0, 2.0, 4.0}) {
            char name[64];
            std::snprintf(name, sizeof name, "baseline wind %.0f, seeds 1-5", wind);
            line(name, a, sweep(a, {wind}, 5));
        }
        line("baseline all winds, seeds 1-5", a, sweep(a, {0.0, 2.0, 4.0}, 5));
        line("baseline all winds, seeds 6-25*", a, [&] {
            Worst w;
            for (const double wind : {0.0, 2.0, 4.0}) for (unsigned seed = 6; seed <= 25; ++seed) w.add(holds(a, wind, seed));
            return w;
        }());
    }
}
