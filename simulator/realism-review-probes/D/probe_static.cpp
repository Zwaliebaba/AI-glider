// Review D: the propeller sits behind the pod and lowers the pressure ahead of it. If the static
// side of the airspeed sensor feels that, the tube reads more with more throttle: most in the
// climb, where the speed is lowest. Part 1: the test's 15 "holds" flights. Part 2: the autopilot's
// climb (stick back for 20 s), where the throttle is high.
#include "harness.h"

namespace {

void climb(Airframe a, double suction, double wind, unsigned seed, Stat &lowest, Stat &throttle, Stat &bank, Stat &climb_rate, int &down) {
    g_inject = Inject{};
    g_inject.pitot_throttle = suction;
    Flight f(seed);
    f.set_airframe(a);
    f.set_wind(wind);
    Channels c = sticks_after_climb(f);
    f.set_channels(c);
    f.advance(20);
    c[PITCH] = -0.35;
    f.set_channels(c);
    f.advance(3);
    const double h0 = f.height();
    const Watch w = watch(f, 20);
    if (!w.flew_to_the_end) ++down;
    lowest.add(w.speed.low / cruise_of(f));
    throttle.add(w.throttle.mean());
    bank.add(std::max(-w.bank.low, w.bank.high));
    climb_rate.add((f.height() - h0) / 20);
}

}  // namespace

int main(int count, char **arguments) {
    const int part = count > 1 ? std::atoi(arguments[1]) : 1;
    if (part == 1) {
        header();
        for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
            for (const double suction : {5.0, 10.0, 20.0}) {
                g_inject = Inject{};
                g_inject.pitot_throttle = suction;
                char name[64];
                std::snprintf(name, sizeof name, "tube +%.0f Pa at full throttle", suction);
                const Worst w = sweep(a, {0.0, 2.0, 4.0}, 5);
                line(name, a, w);
                std::printf("      level: lowest speed %.3f, mean %.3f, throttle %.2f | circle: lowest speed %.3f, bank %.1f..%.1f off target\n", w.level_speed_low.low,
                            w.level_speed_mean.mean(), w.level_throttle_mean.mean(), w.circle_speed_low.low, w.circle_bank_low.low, w.circle_bank_high.high);
            }
        }
    }
    if (part == 2) {
        std::printf("The autopilot's climb, stick back for 20 s. 6 flights per line: wind 0 and 4 m/s, seeds 1-3.\n");
        std::printf("%-8s %-28s | %-22s | %-14s | %-12s | %-12s | %s\n", "airframe", "case", "lowest speed / cruise", "mean throttle", "largest bank", "climb", "came down");
        for (const Airframe a : {Airframe::Span50, Airframe::EasyStar}) {
            for (const double suction : {0.0, 5.0, 10.0, 20.0}) {
                Stat lowest, throttle, bank, rate;
                int down = 0;
                for (const double wind : {0.0, 4.0}) {
                    for (unsigned seed = 1; seed <= 3; ++seed) climb(a, suction, wind, seed, lowest, throttle, bank, rate, down);
                }
                char name[64];
                std::snprintf(name, sizeof name, "tube +%.0f Pa at full throttle", suction);
                std::printf("%-8s %-28s | %.3f (mean %.3f)    | %.2f           | %5.1f deg    | %.2f m/s     | %d of 6\n", name_of(a), name, lowest.low, lowest.mean(),
                            throttle.mean(), bank.high, rate.mean(), down);
                std::fflush(stdout);
            }
        }
    }
    g_inject = Inject{};
}
