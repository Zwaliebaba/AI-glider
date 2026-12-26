// Probe C10: how much ground effect would change a touchdown. Flight model alone (patched copy of
// aircraft.c, where sim_patch_ground_effect scales the wing's induced drag by
// (16 h/b)^2 / (1 + (16 h/b)^2), h = height of the wing above the ground).
// A steady glide from 60 m in calm air; "hands off" keeps neutral controls to the ground,
// "flare" pulls the elevator below 1 m to hold 0.3 m/s of sink (a crude pilot, the same in both cases).
#include <stdio.h>

#include "sim/aircraft.h"
#include "wind_field.h"

typedef struct {
    double sink, airspeed, ground_speed, pitch, distance_from_2m, time_from_2m;
} Touch;

static Touch glide(AircraftConfig config, int ground_effect, double wing_above_cg, int flare) {
    Aircraft a;
    aircraft_init(&a, &config);
    sim_patch_ground_effect = ground_effect;
    sim_patch_wing_above_cg = wing_above_cg;
    a.state.position = vec3(0, 0, -60);
    a.state.velocity = vec3(config.mass < 0.2 ? 5.9 : 8.0, 0, 0.9);
    Controls c = {0, 0, 0, 0};
    double x2 = 0, t2 = 0, t = 0;
    int below = 0;
    const double dt = 0.001;
    while (-a.state.position.z > 0.04 && t < 400) {
        if (flare && -a.state.position.z < 1.0) {
            const double want = clamp(0.35 * (a.state.velocity.z - 0.3), 0, deg_to_rad(15));
            c.elevator += (want - c.elevator) * dt / 0.04;
        }
        aircraft_step(&a, &c, vec3(0, 0, 0), dt);
        t += dt;
        if (!below && -a.state.position.z < 2.0) below = 1, x2 = a.state.position.x, t2 = t;
    }
    const Touch touch = {a.state.velocity.z, vec3_norm(a.state.velocity), a.state.velocity.x,
                         rad_to_deg(quat_pitch(a.state.attitude)), a.state.position.x - x2, t - t2};
    return touch;
}

int main(void) {
    printf("airframe,case,ground_effect,touch_sink,touch_airspeed,touch_pitch_deg,distance_from_2m,time_from_2m\n");
    for (int plane = 0; plane < 2; ++plane) {
        const AircraftConfig config = plane == 0 ? aircraft_50cm_config() : aircraft_easystar_config();
        const double wing = plane == 0 ? 0.02 : 0.08;  // m above the centre of gravity, a guess from the layout
        for (int flare = 0; flare < 2; ++flare) {
            for (int ge = 0; ge < 2; ++ge) {
                const Touch t = glide(config, ge, wing, flare);
                printf("%s,%s,%d,%.3f,%.3f,%.2f,%.2f,%.2f\n", plane == 0 ? "50cm" : "EasyStar", flare ? "flare" : "hands off", ge,
                       t.sink, t.airspeed, t.pitch, t.distance_from_2m, t.time_from_2m);
            }
        }
    }
    return 0;
}
