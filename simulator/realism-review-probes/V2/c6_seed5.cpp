// Claim 6: why does the EasyStar at wind 4, seed 5 miss the bank band with the MIL roll gust? Trace of the level part.
#include "v2_harness.h"
#include "hooks.h"
int main(int argc, char **argv) {
    for (int roll = 0; roll < 2; ++roll) {
        g_h = Hooks{}; g_h.gust_model = 1; g_h.roll_gust = roll;
        Flight f(5); f.set_airframe(Airframe::EasyStar); f.set_wind(4);
        Channels c = sticks_after_climb(f); f.set_channels(c);
        std::printf("MIL Dryden%s, EasyStar, wind 4, seed 5: seconds after the autopilot took over: true bank (mean over 5 s), estimated bank, heading, mode\n", roll ? " + roll gust" : "");
        for (int k = 0; k < 12; ++k) {
            Stat b, e;
            for (int i = 0; i < 250 && f.phase() == Phase::Flying; ++i) {
                f.advance(0.02);
                b.add(roll_deg(f));
                const Estimator &est = f.autopilot().estimator;
                e.add(rad_to_deg(static_cast<double>(est.roll)));
            }
            std::printf("  %3d s: true bank %6.1f (sd %.1f), estimated %6.1f, heading %6.1f deg, autopilot mode %d, airspeed %.1f\n", (k + 1) * 5, b.mean(), b.sd(), e.mean(),
                        rad_to_deg(quat_yaw(f.aircraft().state.attitude)), (int)f.supervisor().mode, f.airspeed());
        }
    }
}
