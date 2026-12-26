// Claim 12: extra drag area of a stopped propeller added to the 50 cm glider's body drag area; steady glide.
#include <math.h>
#include <stdio.h>
#include "sim/aircraft.h"
static void glide(double extra, const char *label) {
    AircraftConfig c = aircraft_50cm_config();
    c.body_drag_area += extra;
    Aircraft a; aircraft_init(&a, &c);
    a.state.position = vec3(0, 0, -1000);
    a.state.velocity = vec3(5.9, 0, 0.85);
    Controls u = {0};
    double z0 = 0, t0 = 0;
    for (int i = 0; i < 120000; ++i) { aircraft_step(&a, &u, vec3(0, 0, 0), 0.001); if (i == 59999) { z0 = a.state.position.z; t0 = 60; } }
    const double sink = (a.state.position.z - z0) / (120 - t0), speed = vec3_norm(a.state.velocity);
    static double base = 0; if (extra == 0) base = sink;
    printf("%-52s drag area +%.5f m2: speed %.2f m/s, sink %.3f m/s (%+.1f %%), glide ratio %.2f\n", label, extra, speed, sink, 100 * (sink / base - 1), sqrt(speed * speed - sink * sink) / sink);
}
int main(void) {
    const double pi = 3.14159265358979;
    const double disc100 = pi / 4 * 0.10 * 0.10, disc65 = pi / 4 * 0.065 * 0.065;
    glide(0, "no propeller drag (the simulator)");
    glide(0.1 * disc100, "0.1 of the disc, 100 mm propeller");
    glide(0.2 * disc100, "0.2 of the disc, 100 mm propeller");
    glide(0.3 * disc100, "0.3 of the disc, 100 mm propeller");
    glide(0.1 * disc65, "0.1 of the disc, 65 mm propeller (Ranger)");
    glide(0.0008, "specialist A: +8 cm2");
    glide(0.0004, "blade area 7 cm2 x 0.6");
    glide(0.0007, "blade area 7 cm2 x 1.0");
    printf("disc areas: 100 mm %.5f m2, 65 mm %.5f m2\n", disc100, disc65);
    return 0;
}
