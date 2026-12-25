// Flies the 50 cm glider with fixed controls and writes the trajectory as CSV.
//
//   glide [seconds] [elevator deg] [rudder deg] [throttle 0..1] [initial bank deg]
#include <stdio.h>
#include <stdlib.h>

#include "sim/aircraft.h"

static double argument(int argc, char **argv, int index, double fallback) {
    return argc > index ? strtod(argv[index], NULL) : fallback;
}

int main(int argc, char **argv) {
    const double seconds = argument(argc, argv, 1, 60);
    const Controls controls = {
        .elevator = deg_to_rad(argument(argc, argv, 2, 0)),
        .rudder = deg_to_rad(argument(argc, argv, 3, 0)),
        .throttle = argument(argc, argv, 4, 0),
    };

    const AircraftConfig config = aircraft_50cm_config();
    Aircraft glider;
    aircraft_init(&glider, &config);
    glider.state.position = vec3(0, 0, -100);
    glider.state.velocity = vec3(6.2, 0, 0);
    glider.state.attitude = quat_from_euler(deg_to_rad(argument(argc, argv, 5, 0)), 0, 0);

    const double dt = 0.002;
    const int steps_per_row = 50;
    printf("time_s,north_m,east_m,altitude_m,airspeed_mps,sink_mps,roll_deg,pitch_deg,yaw_deg,"
           "energy_J\n");
    for (int i = 0; i * dt <= seconds; ++i) {
        const AircraftState *s = &glider.state;
        if (i % steps_per_row == 0) {
            printf("%g,%g,%g,%g,%g,%g,%g,%g,%g,%g\n", i * dt, s->position.x, s->position.y,
                   -s->position.z, vec3_norm(s->velocity), s->velocity.z,
                   rad_to_deg(quat_roll(s->attitude)), rad_to_deg(quat_pitch(s->attitude)),
                   rad_to_deg(quat_yaw(s->attitude)), s->energy_used);
        }
        aircraft_step(&glider, &controls, vec3(0, 0, 0), dt);
    }
    return 0;
}
