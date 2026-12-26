// p09: effects the model leaves out of the propulsion: reaction torque (50 cm glider, rudder only)
// and a thrust line above the centre of gravity (EasyStar). Build with -DVARIANT.
#include "trimlib.h"

static void torque(const AircraftConfig *cfg, double q_per_t) {
    KN.torque_per_thrust = q_per_t;
    Aircraft a;
    aircraft_init(&a, cfg);
    // Start in the steady full-throttle climb of the model without torque.
    Trim g = {.V = 5.57, .alpha = rad(3.27), .theta = rad(27.3), .throttle = 1};
    KN.torque_per_thrust = 0;
    const Trim t = trim_solve(&a, g, 0);
    KN.torque_per_thrust = q_per_t;
    a.state.attitude = quat_from_euler(0, t.theta, 0);
    a.state.velocity = quat_rotate(a.state.attitude, vec3(t.V * cos(t.alpha), 0, t.V * sin(t.alpha)));
    const Controls full = {.throttle = 1};
    const double T = thrust(cfg, 1, t.V);
    printf("  Q/T = %.3f m (Q = %.2f mN m at T = %.3f N, Cl = %.4f): hands off, bank and heading change after 2 / 5 / 10 s:", q_per_t, 1e3 * q_per_t * T,
           T, q_per_t * T / (0.5 * SIM_AIR_DENSITY * t.V * t.V * wing_area(cfg) * cfg->span));
    for (int i = 1; i <= 10000; ++i) {
        aircraft_step(&a, &full, vec3(0, 0, 0), 0.001);
        if (i == 2000 || i == 5000 || i == 10000)
            printf("  %.1f/%.1f deg", deg(quat_roll(a.state.attitude)), deg(quat_yaw(a.state.attitude)));
    }
    printf("; climb after 10 s %.2f m/s\n", -a.state.velocity.z);
    // Rudder that holds the wings level: slow integral controller on bank, 60 s.
    aircraft_init(&a, cfg);
    a.state.attitude = quat_from_euler(0, t.theta, 0);
    a.state.velocity = quat_rotate(a.state.attitude, vec3(t.V * cos(t.alpha), 0, t.V * sin(t.alpha)));
    double integral = 0;
    Controls c = full;
    for (int i = 1; i <= 60000; ++i) {
        const double bank = quat_roll(a.state.attitude);
        integral += -0.3 * bank * 0.001;
        c.rudder = clamp(-0.5 * bank - 0.1 * a.state.rates.x + integral, -0.4, 0.4);
        aircraft_step(&a, &c, vec3(0, 0, 0), 0.001);
    }
    const Vec3 air = quat_unrotate(a.state.attitude, a.state.velocity);
    printf("      rudder that holds the wings level in this climb: %.2f deg (%.0f%% of travel), sideslip %.2f deg, bank %.2f deg\n", deg(c.rudder),
           100 * c.rudder / cfg->max_deflection, deg(asin(air.y / vec3_norm(air))), deg(quat_roll(a.state.attitude)));
    KN.torque_per_thrust = 0;
}

static void thrust_line(const AircraftConfig *cfg, double z) {
    KN.thrust_z = z;
    Aircraft a;
    aircraft_init(&a, cfg);
    printf("  thrust line %.2f m above the CG:\n    hands off (neutral elevator): ", z);
    Trim t = {.V = 8.16, .alpha = rad(1.8), .theta = rad(-4)};
    for (int i = 0; i <= 4; ++i) {
        t.throttle = i * 0.25;
        // continuation in small throttle steps
        for (int j = 0; j < 25 && i > 0; ++j) {
            Trim s = t;
            s.throttle = (i - 1) * 0.25 + (j + 1) * 0.01;
            s = trim_solve(&a, s, 0);
            if (s.ok) t = s;
        }
        if (i == 0) t = trim_solve(&a, t, 0);
        printf(" thr %.2f: V %.2f m/s climb %+.2f |", i * 0.25, t.V, t.V * sin(t.theta - t.alpha));
    }
    printf("\n    elevator that holds 8.4 m/s: ");
    for (int i = 0; i <= 4; ++i) {
        Trim g = {.V = 8.4, .alpha = rad(1.4), .theta = rad(1.4), .throttle = i * 0.25};
        const Trim s = trim_solve(&a, g, 2);
        printf(" thr %.2f: %+.2f deg (climb %+.2f) |", i * 0.25, deg(s.elevator), 8.4 * sin(s.theta - s.alpha));
    }
    printf("\n");
    KN.thrust_z = 0;
}

int main(void) {
    const AircraftConfig c50 = aircraft_50cm_config(), ces = aircraft_easystar_config();
    printf("50 cm glider, full throttle, reaction torque of a right-hand propeller (rolls left):\n");
    torque(&c50, 0.0);
    torque(&c50, 0.004);
    torque(&c50, 0.008);
    torque(&c50, 0.012);
    printf("EasyStar 3, thrust line above the centre of gravity:\n");
    thrust_line(&ces, 0.0);
    thrust_line(&ces, 0.05);
    thrust_line(&ces, 0.10);
    printf("50 cm glider, thrust line above the centre of gravity:\n");
    thrust_line(&c50, 0.015);
    return 0;
}
