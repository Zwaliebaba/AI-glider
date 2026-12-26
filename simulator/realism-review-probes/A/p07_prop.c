// p07: thrust and electrical power of the model against airspeed and throttle; what the numbers
// imply for the propeller (speed of rotation, advance ratio, figure of merit); and the same
// level-flight and climb points with a propeller-physics thrust law (variant switch).
// Build with -DVARIANT.
#include "trimlib.h"

static void table(const char *name, const AircraftConfig *c) {
    const double D = c->propeller_diameter, A = SIM_PI / 4 * D * D;
    printf("\n== %s: T0 = %.2f N, V0 = %.1f m/s, D = %.3f m, drive efficiency %.2f ==\n", name, c->static_thrust, c->zero_thrust_speed, D,
           c->drive_efficiency);
    printf("model as it stands: thrust N / electrical power W (without the %.2f W of avionics) / T*V/P\n", c->avionics_power);
    printf("   V m/s:");
    const double vmax = c->zero_thrust_speed;
    for (int i = 0; i <= 6; ++i) printf("      %5.1f       ", vmax * i / 6.5);
    printf("\n");
    for (double thr = 0.25; thr <= 1.001; thr += 0.25) {
        printf("  thr %.2f", thr);
        for (int i = 0; i <= 6; ++i) {
            const double V = vmax * i / 6.5;
            const double T = thrust(c, thr, V), P = aircraft_power(c, thr, V) - c->avionics_power;
            printf("  %5.3f/%6.2f/%4.2f", T, P, P > 0 ? T * V / P : 0.0);
        }
        printf("\n");
    }
    // Implied propeller numbers at full throttle, static.
    const double ideal = pow(c->static_thrust, 1.5) / sqrt(2 * SIM_AIR_DENSITY * A);
    printf("static, full throttle: ideal (momentum) power %.2f W, model electrical %.2f W -> figure of merit x motor x controller = %.2f\n", ideal,
           aircraft_power(c, 1, 0) - c->avionics_power, c->drive_efficiency);
    printf("implied rotation and zero-thrust advance ratio for a static thrust coefficient CT0 (T = CT0 rho n^2 D^4):\n");
    for (double ct = 0.08; ct <= 0.1401; ct += 0.02) {
        const double n = sqrt(c->static_thrust / (ct * SIM_AIR_DENSITY * pow(D, 4)));
        printf("  CT0 = %.2f: n = %.0f rev/s (%.0f rpm), tip speed %.0f m/s, J0 = V0/(n D) = %.2f; shaft power for CP0 = 0.04/0.05/0.06: %.1f/%.1f/%.1f W, figure of merit %.2f/%.2f/%.2f\n",
               ct, n, n * 60, SIM_PI * n * D, c->zero_thrust_speed / (n * D), 0.04 * SIM_AIR_DENSITY * pow(n, 3) * pow(D, 5),
               0.05 * SIM_AIR_DENSITY * pow(n, 3) * pow(D, 5), 0.06 * SIM_AIR_DENSITY * pow(n, 3) * pow(D, 5),
               pow(ct, 1.5) / 0.04 * sqrt(2 / SIM_PI), pow(ct, 1.5) / 0.05 * sqrt(2 / SIM_PI), pow(ct, 1.5) / 0.06 * sqrt(2 / SIM_PI));
    }
}

static void laws(const char *name, const AircraftConfig *cfg, double Vcruise, double ctl_cruise_throttle, double throttle_per_climb) {
    printf("\n-- %s: level flight and climb under the two thrust laws --\n", name);
    printf("law                         level thr @%.1f m/s   dT/dthr there (N)   T at thr 0.10 (N)   climb @thr = ctl cruise %.2f (m/s)  climb gain d(climb)/dthr (m/s)   full-thr climb\n",
           Vcruise, ctl_cruise_throttle);
    const double drs[4] = {-1, 0.0, 0.2, 0.3};
    for (int i = 0; i < 4; ++i) {
        KN.thrust_law = drs[i] < 0 ? 0 : 1;
        KN.thrust_dr = drs[i] < 0 ? 0 : drs[i];
        Aircraft a;
        aircraft_init(&a, cfg);
        Trim g = {.V = Vcruise, .alpha = rad(2), .throttle = 0.5};
        const Trim l = trim_solve(&a, g, 1);
        const double h = 1e-4;
        const double slope = (thrust(cfg, l.throttle + h, Vcruise) - thrust(cfg, l.throttle - h, Vcruise)) / (2 * h);
        // Climb at the controller's cruise throttle, speed held at cruise by the elevator (mode 2).
        Trim g2 = {.V = Vcruise, .alpha = l.alpha, .theta = l.alpha, .elevator = l.elevator, .throttle = ctl_cruise_throttle};
        const Trim c2 = trim_solve(&a, g2, 2);
        Trim g3 = g2;
        g3.throttle = l.throttle + 0.05;
        const Trim c3 = trim_solve(&a, g3, 2);
        Trim g4 = g2;
        g4.throttle = 1;
        const Trim c4 = trim_solve(&a, g4, 2);
        char label[64];
        if (drs[i] < 0) snprintf(label, sizeof label, "code: T0 thr (1 - V/V0)");
        else snprintf(label, sizeof label, "T0 x (x - V/V0), dr = %.1f", drs[i]);
        printf("%-27s %8.3f (ok %d)      %8.3f           %+8.4f            %+8.3f                         %8.2f                 %+7.3f\n", label,
               l.throttle, l.ok, slope, thrust(cfg, 0.10, Vcruise), c2.ok ? Vcruise * sin(c2.theta - c2.alpha) : NAN,
               c3.ok ? Vcruise * sin(c3.theta - c3.alpha) / 0.05 : NAN, c4.ok ? Vcruise * sin(c4.theta - c4.alpha) : NAN);
    }
    KN.thrust_law = 0, KN.thrust_dr = 0;
    printf("controller: cruise_throttle %.2f, throttle_per_climb %.2f per m/s -> assumes d(climb)/dthr = %.2f m/s\n", ctl_cruise_throttle,
           throttle_per_climb, 1 / throttle_per_climb);
}

int main(void) {
    const AircraftConfig c50 = aircraft_50cm_config(), ces = aircraft_easystar_config();
    table("50 cm glider", &c50);
    table("EasyStar 3", &ces);
    laws("50 cm glider", &c50, 6.4, 0.33, 0.33);
    laws("EasyStar 3", &ces, 8.4, 0.16, 0.18);
    return 0;
}
