// p12: what the stall model does in two manoeuvres a pilot flies (build with -DVARIANT, KN_* switches).
// (a) Held up-elevator from the trimmed glide: range of speed, pitch, angle of attack and sink
//     between 10 and 40 s (steady mush, or stall-and-recover cycles?).
// (b) Flare: from the trimmed glide at 1.0 m height the elevator steps up and is held;
//     sink rate, speed and pitch when the centre of gravity reaches the ground.
#include "trimlib.h"

static void held(const char *name, const AircraftConfig *cfg, double Vg, double elev_deg) {
    Aircraft a;
    aircraft_init(&a, cfg);
    Trim g = {.V = Vg, .alpha = rad(3), .theta = rad(-5)};
    const Trim t = trim_solve(&a, g, 0);
    a.state.attitude = quat_from_euler(0, t.theta, 0);
    a.state.velocity = quat_rotate(a.state.attitude, vec3(t.V * cos(t.alpha), 0, t.V * sin(t.alpha)));
    const Controls c = {.elevator = rad(elev_deg)};
    double vlo = 1e9, vhi = 0, plo = 1e9, phi = -1e9, slo = 1e9, shi = -1e9, alo = 1e9, ahi = -1e9, z10 = 0;
    for (int i = 1; i <= 40000; ++i) {
        aircraft_step(&a, &c, vec3(0, 0, 0), 0.001);
        if (i == 10000) z10 = a.state.position.z;
        if (i > 10000) {
            const Vec3 air = quat_unrotate(a.state.attitude, a.state.velocity);
            const double V = vec3_norm(air), al = deg(atan2(air.z, air.x)), p = deg(quat_pitch(a.state.attitude));
            vlo = fmin(vlo, V), vhi = fmax(vhi, V), plo = fmin(plo, p), phi = fmax(phi, p);
            slo = fmin(slo, a.state.velocity.z), shi = fmax(shi, a.state.velocity.z), alo = fmin(alo, al), ahi = fmax(ahi, al);
        }
    }
    printf("  %-8s elevator %+5.1f deg held: V %.2f..%.2f m/s, alpha_body %.1f..%.1f deg, pitch %+.1f..%+.1f deg, sink %.2f..%.2f, mean sink %.2f m/s\n", name,
           elev_deg, vlo, vhi, alo, ahi, plo, phi, slo, shi, (a.state.position.z - z10) / 30.0);
}

static void flare(const char *name, const AircraftConfig *cfg, double Vg, double elev_deg, double height) {
    Aircraft a;
    aircraft_init(&a, cfg);
    Trim g = {.V = Vg, .alpha = rad(3), .theta = rad(-5)};
    const Trim t = trim_solve(&a, g, 0);
    a.state.attitude = quat_from_euler(0, t.theta, 0);
    a.state.velocity = quat_rotate(a.state.attitude, vec3(t.V * cos(t.alpha), 0, t.V * sin(t.alpha)));
    a.state.position = vec3(0, 0, -height);
    const Controls c = {.elevator = rad(elev_deg)};
    double least_sink = 1e9, t_least = 0;
    int i = 0;
    while (a.state.position.z < 0 && i < 20000) {
        aircraft_step(&a, &c, vec3(0, 0, 0), 0.001);
        ++i;
        if (a.state.velocity.z < least_sink) least_sink = a.state.velocity.z, t_least = i * 0.001;
    }
    printf("  %-8s flare %+5.1f deg from %.1f m: ground after %.2f s and %.1f m, sink %.2f m/s, speed %.2f m/s, pitch %+.1f deg (least sink on the way %.2f m/s at %.2f s; glide sink %.2f)\n",
           name, elev_deg, height, i * 0.001, a.state.position.x, a.state.velocity.z, vec3_norm(a.state.velocity), deg(quat_pitch(a.state.attitude)), least_sink,
           t_least, t.V * sin(t.alpha - t.theta));
}

int main(void) {
    const AircraftConfig c50 = aircraft_50cm_config(), ces = aircraft_easystar_config();
    const double e[] = {3, 5, 10, 25};
    for (int i = 0; i < 4; ++i) held("50 cm", &c50, 6, e[i]);
    for (int i = 0; i < 4; ++i) held("EasyStar", &ces, 8, e[i]);
    const double f[] = {2, 4, 6, 10, 15, 25};
    for (int i = 0; i < 6; ++i) flare("50 cm", &c50, 6, f[i], 1.0);
    for (int i = 0; i < 6; ++i) flare("EasyStar", &ces, 8, f[i], 1.0);
    return 0;
}
