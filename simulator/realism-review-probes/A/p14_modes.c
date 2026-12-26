// p14: linearisation of the model about the trimmed glide (8 states: u v w p q r phi theta) by
// central differences on derivative(). Prints the matrix; p14_modes.py takes the eigenvalues.
// Build with -DVARIANT; KN_* switches select the variant; P14_ELEV_50 / P14_ELEV_ES set an
// elevator (deg) to retrim.
#include "trimlib.h"

static void xdot(const Aircraft *a, const double x[8], const Controls *c, double out[8]) {
    AircraftState s;
    memset(&s, 0, sizeof s);
    s.attitude = quat_from_euler(x[6], x[7], 0);
    const Vec3 vb = vec3(x[0], x[1], x[2]);
    s.velocity = quat_rotate(s.attitude, vb);
    s.rates = vec3(x[3], x[4], x[5]);
    const Derivative d = derivative(a, &s, c, vec3(0, 0, 0));
    const Vec3 ab = vec3_sub(quat_unrotate(s.attitude, d.acceleration), vec3_cross(s.rates, vb));
    out[0] = ab.x, out[1] = ab.y, out[2] = ab.z;
    out[3] = d.angular_acceleration.x, out[4] = d.angular_acceleration.y, out[5] = d.angular_acceleration.z;
    out[6] = x[3] + (x[4] * sin(x[6]) + x[5] * cos(x[6])) * tan(x[7]);
    out[7] = x[4] * cos(x[6]) - x[5] * sin(x[6]);
}

static void one(const char *name, const AircraftConfig *cfg, double Vg, double elev_deg) {
    Aircraft a;
    aircraft_init(&a, cfg);
    Trim g = {.V = Vg, .alpha = rad(3), .theta = rad(-5), .elevator = rad(elev_deg)};
    const Trim t = trim_solve(&a, g, 0);
    const Controls c = {.elevator = rad(elev_deg)};
    double x0[8] = {t.V * cos(t.alpha), 0, t.V * sin(t.alpha), 0, 0, 0, 0, t.theta};
    printf("%s %.6f %.6f\n", name, t.V, deg(t.alpha));
    for (int i = 0; i < 8; ++i) {
        double row[8];
        (void)row;
    }
    double A[8][8];
    for (int j = 0; j < 8; ++j) {
        const double h = j < 3 ? 1e-4 : 1e-5;
        double xp[8], xm[8], fp[8], fm[8];
        memcpy(xp, x0, sizeof xp), memcpy(xm, x0, sizeof xm);
        xp[j] += h, xm[j] -= h;
        xdot(&a, xp, &c, fp), xdot(&a, xm, &c, fm);
        for (int i = 0; i < 8; ++i) A[i][j] = (fp[i] - fm[i]) / (2 * h);
    }
    for (int i = 0; i < 8; ++i) {
        for (int j = 0; j < 8; ++j) printf("%.10g ", A[i][j]);
        printf("\n");
    }
}

int main(void) {
    const AircraftConfig c50 = aircraft_50cm_config(), ces = aircraft_easystar_config();
    const char *e50 = getenv("P14_ELEV_50"), *ees = getenv("P14_ELEV_ES");
    one("50cm", &c50, 6, e50 ? atof(e50) : 0);
    one("EasyStar", &ces, 8, ees ? atof(ees) : 0);
    return 0;
}
