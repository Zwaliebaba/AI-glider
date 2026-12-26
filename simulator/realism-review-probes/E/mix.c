// Probe E11: what the simulator's "roll stick also moves the rudder" (transmitter.cpp, both airframes)
// does to the roll response of the EasyStar model, against ailerons alone as the real supervisor
// would pass channel 1 to S1 and channel 4 to S3 without a mix.
// Build: gcc -std=c17 -O2 -Isim/include $WORK/E/mix.c $WORK/build/sim/libglider_sim.a -lm -o $WORK/E/mix
#include <math.h>
#include <stdio.h>
#include "sim/aircraft.h"

int main(void) {
    const AircraftConfig cfg = aircraft_easystar_config();
    const Vec3 calm = {0, 0, 0};
    printf("EasyStar model from a steady glide, roll stick held; surfaces follow a 40 ms servo lag as in the simulator\n");
    printf("  stick   surfaces             bank after 0.5 s   1 s      2 s     sideslip at 1 s deg   speed at 2 s\n");
    const double sticks[] = {0.2, 0.35, 0.6};
    for (int k = 0; k < 3; ++k) {
        const double stick = sticks[k];
        for (int mixed = 0; mixed < 2; ++mixed) {
            Aircraft a;
            aircraft_init(&a, &cfg);
            a.state.velocity = vec3(8.16, 0, 0.83);
            const Controls none = {0};
            for (int i = 0; i < 20000; ++i) aircraft_step(&a, &none, calm, 0.001);
            Controls c = {0};
            double bank[3] = {0}, slip = 0, speed = 0;
            for (int i = 1; i <= 2000; ++i) {
                const double wanted = stick * 512.0 / 500.0 * cfg.max_deflection;
                c.aileron += (wanted - c.aileron) * 0.001 / 0.04;
                if (mixed) c.rudder += (wanted - c.rudder) * 0.001 / 0.04;
                aircraft_step(&a, &c, calm, 0.001);
                const Vec3 air = a.state.velocity;
                Quat inv = a.state.attitude;
                inv.x = -inv.x, inv.y = -inv.y, inv.z = -inv.z;
                const Vec3 body = quat_rotate(inv, air);
                if (i == 500) bank[0] = rad_to_deg(quat_roll(a.state.attitude));
                if (i == 1000) bank[1] = rad_to_deg(quat_roll(a.state.attitude)), slip = rad_to_deg(asin(body.y / vec3_norm(body)));
                if (i == 2000) bank[2] = rad_to_deg(quat_roll(a.state.attitude)), speed = vec3_norm(air);
            }
            printf("  %4.2f   %-19s  %8.1f        %8.1f  %8.1f     %8.1f            %6.2f\n", stick, mixed ? "aileron and rudder" : "aileron alone", bank[0], bank[1], bank[2], slip, speed);
        }
    }
    return 0;
}
