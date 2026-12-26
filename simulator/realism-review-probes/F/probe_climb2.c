// EasyStar at full throttle, started from its trimmed glide instead of from 8 m/s level.
#include <stdio.h>
#include <stdlib.h>
#include "sim/aircraft.h"
int main(int argc, char **argv) {
    const double v0 = argc > 1 ? atof(argv[1]) : 8.1613, descent_deg = argc > 2 ? atof(argv[2]) : 5.83, pitch_deg = argc > 3 ? atof(argv[3]) : -4.02;
    const AircraftConfig config = aircraft_easystar_config();
    Aircraft a;
    aircraft_init(&a, &config);
    a.state.velocity = vec3(v0 * cos(deg_to_rad(descent_deg)), 0, v0 * sin(deg_to_rad(descent_deg)));
    a.state.attitude = quat_from_euler(0, deg_to_rad(pitch_deg), 0);
    const Controls full = {.throttle = 1};
    printf("t_s height_m climb_mps airspeed pitch_deg roll_deg\n");
    for (int i = 0; i <= 20000; ++i) {
        const AircraftState *s = &a.state;
        if (i % 1000 == 0 || (i < 5000 && i % 250 == 0)) printf("%5.1f %8.2f %7.2f %7.2f %7.1f %7.1f\n", i * 0.002, -s->position.z, -s->velocity.z, vec3_norm(s->velocity), rad_to_deg(quat_pitch(s->attitude)), rad_to_deg(quat_roll(s->attitude)));
        aircraft_step(&a, &full, vec3(0, 0, 0), 0.002);
    }
    return 0;
}
