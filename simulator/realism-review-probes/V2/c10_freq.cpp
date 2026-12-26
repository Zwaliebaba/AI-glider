// Claim 10: frequency of the oscillation with +60 ms of pure delay (50 cm, 4 m/s wind, level flight).
#include <cstdlib>
#include "v2_harness.h"
#include "hooks.h"
int main(int argc, char **argv) {
    const int d = argc > 1 ? atoi(argv[1]) : 60; const unsigned seed = argc > 2 ? atoi(argv[2]) : 2;
    g_h.servo = true; g_h.post_delay_ms = d;
    Flight f(seed); f.set_airframe(Airframe::Span50); f.set_wind(4);
    Channels c = sticks_after_climb(f); f.set_channels(c); f.advance(15);
    for (int i = 0; i < 60 * 100; ++i) { f.advance(0.01); std::printf("%.4f %.4f\n", roll_deg(f), rad_to_deg(f.controls().rudder)); }
}
