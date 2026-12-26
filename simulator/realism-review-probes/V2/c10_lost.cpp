// Claim 10: settle "4 of 5 lost" (E) against "4 of 15 fail" (D) at +60 ms: largest bank in the level part, wind 4 and 2, seeds 1..5.
#include "v2_harness.h"
#include "hooks.h"
#include <cstdlib>
int main(int argc, char **argv) {
    for (int d : {argc > 1 ? atoi(argv[1]) : 50, argc > 2 ? atoi(argv[2]) : 60}) for (double wind : {2.0, 4.0}) {
        int over60 = 0, over45 = 0, band = 0, left = 0;
        std::printf("+%d ms, wind %.0f:", d, wind);
        for (unsigned seed = 1; seed <= 5; ++seed) {
            g_h = Hooks{}; g_h.servo = true; g_h.post_delay_ms = d;
            Flight f(seed); f.set_airframe(Airframe::Span50); f.set_wind(wind);
            Channels c = sticks_after_climb(f); f.set_channels(c); f.advance(15);
            double worst = 0;
            for (int i = 0; i < 60 * 200 && f.phase() == Phase::Flying; ++i) { f.advance(0.005); worst = std::max(worst, std::fabs(roll_deg(f))); }
            over60 += worst > 60; over45 += worst > 45; band += worst > 5 + 2 * wind;
            left += f.phase() != Phase::Flying || f.supervisor().mode != MODE_AUTOPILOT;
            std::printf(" seed %u max bank %.0f", seed, worst);
        }
        std::printf(" | beyond 60 deg %d/5, beyond the test band (5 + 2 x wind) %d/5, no longer flying on the autopilot %d/5\n", over60, band, left);
    }
}
