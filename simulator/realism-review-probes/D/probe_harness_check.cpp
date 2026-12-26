// Review D: the harness against the repository's own test. Prints, for the first flight of
// autopilot_test (holds), the estimate errors that `autopilot_test -v` prints.
#include "harness.h"

int main() {
    for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
        for (const double wind : {0.0, 2.0, 4.0}) {
            g_inject = Inject{};
            const Holds h = holds(a, wind, 1);
            std::printf("%-8s wind %.0f seed 1: attitude error %.3f deg, airspeed error %.3f m/s, height error %.3f m, position error %.3f m, circle attitude error %.3f deg, bands missed %d\n",
                        name_of(a), wind, h.level.tilt_error.high, h.level.speed_error.peak(), h.level.height_error.peak(), h.level.position_error.high,
                        h.circle.tilt_error.high, h.failed);
        }
    }
}
