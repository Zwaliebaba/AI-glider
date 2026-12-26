// p15: the power model for the propeller the final aircraft will carry (Design/small-glider.md:
// 65 mm behind the pod, 0.75 N static thrust wanted from one cell) against the 100 mm one in the
// 50 cm configuration, and the static thrust that a given electrical power can give at all.
#include "access.h"

static void one(double diameter) {
    AircraftConfig c = aircraft_50cm_config();
    c.propeller_diameter = diameter;
    const double A = SIM_PI / 4 * diameter * diameter;
    const double V[] = {0, 5.573, 6.4};
    const double thr[] = {1.0, 1.0, 0.3118};
    printf("propeller %.0f mm (disc %.5f m2), drive efficiency %.2f as configured\n", diameter * 1000, A, c.drive_efficiency);
    for (int i = 0; i < 3; ++i) {
        const double T = thrust(&c, thr[i], V[i]);
        const double P = aircraft_power(&c, thr[i], V[i]) - c.avionics_power;
        const double ideal = T * (V[i] / 2 + sqrt(V[i] * V[i] / 4 + T / (2 * SIM_AIR_DENSITY * A)));
        printf("  V %5.2f m/s throttle %.2f: thrust %.3f N, ideal (momentum) power %5.2f W, model motor power %5.2f W, with 0.30..0.45 drive efficiency %5.2f..%5.2f W\n",
               V[i], thr[i], T, ideal, P, ideal / 0.45, ideal / 0.30);
    }
    for (double amps = 2; amps <= 4.01; amps += 1) {
        const double Pel = amps * 3.7;
        printf("  %.0f A at 3.7 V (%.1f W): static thrust at drive efficiency 0.30 / 0.40 / 0.48 = %.3f / %.3f / %.3f N\n", amps, Pel,
               pow(Pel * 0.30 * sqrt(2 * SIM_AIR_DENSITY * A), 2.0 / 3), pow(Pel * 0.40 * sqrt(2 * SIM_AIR_DENSITY * A), 2.0 / 3),
               pow(Pel * 0.48 * sqrt(2 * SIM_AIR_DENSITY * A), 2.0 / 3));
    }
}

int main(void) {
    one(0.10);
    one(0.065);
    const AircraftConfig e = aircraft_easystar_config();
    const double A = SIM_PI / 4 * e.propeller_diameter * e.propeller_diameter;
    printf("EasyStar 3: %.0f mm propeller, 154 W at rest: static thrust at overall efficiency 0.30 / 0.40 / 0.45 / 0.60 = %.2f / %.2f / %.2f / %.2f N (configured 8 N)\n",
           e.propeller_diameter * 1000, pow(154 * 0.30 * sqrt(2 * SIM_AIR_DENSITY * A), 2.0 / 3), pow(154 * 0.40 * sqrt(2 * SIM_AIR_DENSITY * A), 2.0 / 3),
           pow(154 * 0.45 * sqrt(2 * SIM_AIR_DENSITY * A), 2.0 / 3), pow(152.73 * 0.60 * sqrt(2 * SIM_AIR_DENSITY * A), 2.0 / 3));
    return 0;
}
