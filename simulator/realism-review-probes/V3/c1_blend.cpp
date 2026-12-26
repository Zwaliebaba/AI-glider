// Verifier 3, claim 1: how much of the knife edge is the model's stall? Hands-off throw of the 50 cm glider with the
// stall blend width and the launch speed varied, on the patched copies (which equal the stock library at defaults).
#include <cmath>
#include <cstdio>
#include "flight.h"
extern "C" {
#include "extras_F.h"
}
static int landed(double wind, int seeds, double *sink_sum) {
    int n = 0;
    for (int seed = 1; seed <= seeds; ++seed) {
        Flight f(static_cast<unsigned>(seed));
        f.set_airframe(Airframe::Span50);
        f.set_wind(wind);
        Channels c{}; c[THROTTLE] = c[ARM] = c[AUTOPILOT] = -1;
        f.set_channels(c); f.advance(1); f.launch();
        for (int i = 0; i < 3000 && f.phase() == Phase::Flying; ++i) f.advance(0.02);
        if (f.phase() == Phase::Landed) ++n;
        *sink_sum += f.touchdown().sink;
    }
    return n;
}
int main() {
    const int seeds = 30;
    for (double speed : {7.5, 6.2}) {
        for (double blend : {3.0, 5.0, 8.0, 12.0}) {
            g_extras = model_extras_default(); g_world = world_extras_default();
            g_extras.stall_blend = blend * 3.14159265358979323846 / 180; g_world.launch_speed = speed;
            std::printf("launch %.1f m/s, stall blend %4.1f deg: landed of %d at wind", speed, blend, seeds);
            for (double w : {0.0, 0.3, 1.0, 2.0, 4.0}) { double s = 0; const int n = landed(w, seeds, &s); std::printf("  %.1f: %2d (mean sink %.2f)", w, n, s / seeds); }
            std::printf("\n");
        }
    }
}
