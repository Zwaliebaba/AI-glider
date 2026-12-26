// p04: derivatives of the wing alone (tail areas set to 1e-12 m2, body drag kept) and of the
// complete aircraft, at the neutral-glide trim of the complete aircraft. Feeds vlm.py.
#include "trimlib.h"
static void one(const char *name, const AircraftConfig *cfg, double Vg, FILE *f) {
    Aircraft full, wing;
    aircraft_init(&full, cfg);
    AircraftConfig c2 = *cfg;
    c2.horizontal_tail_area = 1e-12, c2.vertical_tail_area = 1e-12;
    aircraft_init(&wing, &c2);
    Trim g = {.V = Vg, .alpha = rad(3), .theta = rad(-5)};
    const Trim t = trim_solve(&full, g, 0);
    const Controls n = {0};
    const Derivs w = derivs_at(&wing, t.V, t.alpha, n), a = derivs_at(&full, t.V, t.alpha, n);
    printf("%s at V = %.4f, alpha_body = %.4f deg\n", name, t.V, deg(t.alpha));
    printf("  %-10s %9s %9s\n", "", "wing only", "aircraft");
#define ROW(x) printf("  %-10s %9.4f %9.4f\n", #x, w.x, a.x); fprintf(f, "%s,%s,%.6f,%.6f\n", name, #x, w.x, a.x)
    ROW(CL); ROW(CD); ROW(Cm); ROW(CLa); ROW(Cma); ROW(Cmq); ROW(CYb); ROW(Clb); ROW(Cnb);
    ROW(Clp); ROW(Cnp); ROW(Clr); ROW(Cnr); ROW(Clda); ROW(Cnda); ROW(Cmde); ROW(Cndr);
    fprintf(f, "%s,V,%.6f,%.6f\n%s,alpha_deg,%.6f,%.6f\n", name, t.V, t.V, name, deg(t.alpha), deg(t.alpha));
    // Panel layout for the lattice.
    for (int i = 0; i < PANEL_COUNT; ++i) {
        const Panel *p = &full.panels[i];
        fprintf(f, "%s,panel%d,%.6f;%.6f;%.6f;%.6f;%.6f;%.6f,%.6f\n", name, i, p->position.x, p->position.y, p->position.z,
                p->up.y, p->up.z, p->area, p->chord);
    }
}
int main(void) {
    const AircraftConfig c50 = aircraft_50cm_config(), ces = aircraft_easystar_config();
    FILE *f = fopen("wingonly.csv", "w");
    one("50cm", &c50, 6, f);
    one("easystar", &ces, 8, f);
    fclose(f);
    return 0;
}
