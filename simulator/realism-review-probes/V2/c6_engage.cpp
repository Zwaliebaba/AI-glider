// Claim 6: bank at the moment the test hands over to the autopilot (EasyStar and 50 cm, wind 4, seeds 1..20), by gust model.
#include "v2_harness.h"
#include "hooks.h"
int main() {
    const char *names[] = {"simulator", "simulator + MIL roll gust", "MIL Dryden", "MIL Dryden + roll gust"};
    for (Airframe af : {Airframe::Span50, Airframe::EasyStar}) for (int k = 0; k < 4; ++k) {
        int beyond = 0; double worst = 0; Stat s;
        for (unsigned seed = 1; seed <= 20; ++seed) {
            g_h = Hooks{}; g_h.gust_model = k / 2; g_h.roll_gust = k % 2;
            Flight f(seed); f.set_airframe(af); f.set_wind(4);
            Channels c = sticks_after_climb(f);
            const double est = rad_to_deg(static_cast<double>(f.autopilot().estimator.roll));
            s.add(est); worst = std::max(worst, std::fabs(est)); beyond += std::fabs(est) >= 10.0;
        }
        std::printf("%s %-26s: estimated bank at hand-over: sd %.1f deg, largest %.1f deg, at or beyond 10 deg (2 x LEVEL_WITHIN: kept as the bank target) in %d of 20\n",
                    af == Airframe::Span50 ? "50cm" : "ES  ", names[k], s.sd(), worst, beyond);
    }
}
