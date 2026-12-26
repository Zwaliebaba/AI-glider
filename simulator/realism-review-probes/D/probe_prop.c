// Review D: a propeller that is not driven. The model's thrust is exactly zero at zero throttle; a
// real fixed propeller then stands or windmills in the airflow and adds drag. Flight model alone:
// glide with neutral controls, motor off, with the drag area of the propeller added to the body's.
// Drag area = coefficient x disc area. The coefficients are guesses that bracket a stopped
// two-blade propeller (about 0.1) and a windmilling one (about 0.2 to 0.3); they can be measured in
// a glide with and without the propeller.
#include <stdio.h>

#include "sim/aircraft.h"

static void glide(const char *name, AircraftConfig config, double disc_diameter, double coefficient) {
    const double disc = SIM_PI / 4 * disc_diameter * disc_diameter;
    const double base = config.body_drag_area;
    config.body_drag_area = base + coefficient * disc;
    Aircraft a;
    aircraft_init(&a, &config);
    a.state.velocity = vec3(7, 0, 0.8);
    a.state.position = vec3(0, 0, -2000);
    const Controls c = {0};
    double t = 0;
    for (; t < 120; t += 0.002) aircraft_step(&a, &c, vec3(0, 0, 0), 0.002);
    // Mean over the last 60 s takes out what is left of the phugoid.
    const Vec3 p0 = a.state.position;
    double speed = 0;
    int n = 0;
    for (; t < 180; t += 0.002) {
        aircraft_step(&a, &c, vec3(0, 0, 0), 0.002);
        speed += vec3_norm(a.state.velocity);
        ++n;
    }
    const double sink = (a.state.position.z - p0.z) / 60, along = (a.state.position.x - p0.x) / 60;
    printf("%-9s propeller %3.0f mm, coefficient %.2f: drag area %.5f m2 (body %.5f) | speed %5.2f m/s | sink %5.3f m/s | glide ratio %5.2f\n", name,
           1000 * disc_diameter, coefficient, coefficient * disc, base, speed / n, sink, along / sink);
}

int main(void) {
    const double coefficients[] = {0.0, 0.1, 0.2, 0.3};
    for (int i = 0; i < 4; ++i) glide("50 cm", aircraft_50cm_config(), 0.100, coefficients[i]);
    for (int i = 0; i < 4; ++i) glide("50 cm*", aircraft_50cm_config(), 0.065, coefficients[i]);  // the Ranger's propeller
    for (int i = 0; i < 4; ++i) glide("EasyStar", aircraft_easystar_config(), 0.178, coefficients[i]);
    return 0;
}
