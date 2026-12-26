// p01: lift curve, drag polar and pitching moment of the model, section and whole aircraft,
// alpha -20..+60 deg, at the Reynolds numbers the two airframes fly at.
// Output: polar_section_<name>.csv, polar_aircraft_<name>.csv and a short table on stdout.
#include "access.h"

static void section_table(const char *name, const Aircraft *a, double V) {
    const Panel *wing = &a->panels[0], *ht = &a->panels[2 * WING_PANELS_PER_HALF];
    const Panel *fin = &a->panels[2 * WING_PANELS_PER_HALF + 1];
    const double re_w = SIM_AIR_DENSITY * V * wing->chord / SIM_AIR_VISCOSITY;
    const double re_t = SIM_AIR_DENSITY * V * ht->chord / SIM_AIR_VISCOSITY;
    const double re_f = SIM_AIR_DENSITY * V * fin->chord / SIM_AIR_VISCOSITY;
    printf("\n== %s: section (panel) coefficients at V = %.2f m/s ==\n", name, V);
    printf("wing: chord %.4f m, Re %.0f, slope %.4f /rad, alpha0 %.1f deg, CLmax %.2f, cd0(Re) %.4f, k %.4f, cm %.3f\n",
           wing->chord, re_w, wing->section.lift_slope, deg(wing->section.zero_lift_angle),
           wing->section.max_lift, wing->section.profile_drag * sqrt(50e3 / fmax(re_w, 10e3)),
           wing->section.induced_factor, wing->section.pitching_moment);
    printf("htail: chord %.4f m, Re %.0f, slope %.4f /rad, CLmax %.2f, cd0(Re) %.4f, k %.4f\n",
           ht->chord, re_t, ht->section.lift_slope, ht->section.max_lift,
           ht->section.profile_drag * sqrt(50e3 / fmax(re_t, 10e3)), ht->section.induced_factor);
    printf("fin:   chord %.4f m, Re %.0f, slope %.4f /rad, CLmax %.2f, cd0(Re) %.4f, k %.4f\n",
           fin->chord, re_f, fin->section.lift_slope, fin->section.max_lift,
           fin->section.profile_drag * sqrt(50e3 / fmax(re_f, 10e3)), fin->section.induced_factor);
    const double a_stall_pos = wing->section.zero_lift_angle + wing->section.max_lift / wing->section.lift_slope;
    const double a_stall_neg = wing->section.zero_lift_angle - wing->section.max_lift / wing->section.lift_slope;
    printf("wing clamp starts at alpha = %+.2f deg and %+.2f deg; fully 'plate' 3 deg beyond: %+.2f, %+.2f\n",
           deg(a_stall_pos), deg(a_stall_neg), deg(a_stall_pos) + 3, deg(a_stall_neg) - 3);

    char file[128];
    snprintf(file, sizeof file, "polar_section_%s.csv", name);
    FILE *f = fopen(file, "w");
    fprintf(f, "alpha_deg,CL_wing,CD_wing,cm_wing,CL_tail,CD_tail\n");
    printf("alpha  CL_wing CD_wing  L/D   | CL_tail CD_tail\n");
    for (int i = -40; i <= 120; ++i) {
        const double al = rad(i * 0.5);
        const Coefficients w = coefficients(&wing->section, al, re_w);
        const Coefficients t = coefficients(&ht->section, al, re_t);
        fprintf(f, "%.1f,%.5f,%.5f,%.3f,%.5f,%.5f\n", i * 0.5, w.lift, w.drag,
                wing->section.pitching_moment, t.lift, t.drag);
        const int show = (i % 10 == 0) || (i >= 12 && i <= 30 && i % 2 == 0) || (i <= -28 && i >= -44 && i % 2 == 0);
        if (show) printf("%5.1f  %7.3f %7.4f %6.2f | %7.3f %7.4f\n", i * 0.5, w.lift, w.drag, w.lift / w.drag, t.lift, t.drag);
    }
    fclose(f);
}

static void aircraft_table(const char *name, const AircraftConfig *cfg, double V) {
    Aircraft a, tailoff;
    aircraft_init(&a, cfg);
    AircraftConfig c2 = *cfg;
    c2.horizontal_tail_area = 1e-12;
    c2.vertical_tail_area = 1e-12;
    aircraft_init(&tailoff, &c2);
    const double elev[] = {0, -25, -10, -5, 5, 10, 25};
    char file[128];
    snprintf(file, sizeof file, "polar_aircraft_%s.csv", name);
    FILE *f = fopen(file, "w");
    fprintf(f, "alpha_body_deg,CL,CD,Cm,CL_tailoff,CD_tailoff,Cm_tailoff,Cm_e-25,Cm_e-10,Cm_e-5,Cm_e+5,Cm_e+10,Cm_e+25,CL_e-25,CL_e+25\n");
    printf("\n== %s: whole aircraft at V = %.2f m/s (moments about the CG, ref S and c) ==\n", name, V);
    printf("a_body    CL      CD     L/D     Cm   | CLtailoff Cmtailoff | Cm(e=-25) Cm(e=-10) Cm(e=+10) Cm(e=+25)\n");
    for (int i = -40; i <= 120; ++i) {
        const double al = rad(i * 0.5);
        const AircraftState s = state_ab(V, al, 0);
        Coef k[7];
        for (int j = 0; j < 7; ++j) {
            const Controls c = {.elevator = rad(elev[j])};
            k[j] = coef_of(&a, &s, &c);
        }
        const Controls zero = {0};
        const Coef t = coef_of(&tailoff, &s, &zero);
        fprintf(f, "%.1f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n", i * 0.5,
                k[0].CL, k[0].CD, k[0].Cm, t.CL, t.CD, t.Cm, k[1].Cm, k[2].Cm, k[3].Cm, k[4].Cm, k[5].Cm,
                k[6].Cm, k[1].CL, k[6].CL);
        const int show = (i % 10 == 0) || (i >= 8 && i <= 28 && i % 2 == 0);
        if (show)
            printf("%5.1f  %7.3f %7.4f %6.2f %7.4f | %7.3f  %7.4f  | %7.4f   %7.4f   %7.4f   %7.4f\n", i * 0.5,
                   k[0].CL, k[0].CD, k[0].CL / k[0].CD, k[0].Cm, t.CL, t.Cm, k[1].Cm, k[2].Cm, k[5].Cm, k[6].Cm);
    }
    fclose(f);

    // Maximum whole-aircraft lift coefficient with neutral elevator and the alpha it occurs at.
    double best = 0, at = 0;
    for (int i = 0; i <= 3000; ++i) {
        const double al = rad(i * 0.01);
        const AircraftState s = state_ab(V, al, 0);
        const Controls zero = {0};
        const Coef k0 = coef_of(&a, &s, &zero);
        if (k0.CL > best) best = k0.CL, at = i * 0.01;
    }
    const double W = cfg->mass * SIM_GRAVITY, S = wing_area(cfg);
    printf("%s: whole-aircraft CLmax (neutral elevator) = %.4f at alpha_body = %.2f deg -> 1 g stall speed %.3f m/s\n",
           name, best, at, sqrt(2 * W / (SIM_AIR_DENSITY * S * best)));
}

int main(void) {
    const AircraftConfig c50 = aircraft_50cm_config(), ces = aircraft_easystar_config();
    Aircraft a50, aes;
    aircraft_init(&a50, &c50);
    aircraft_init(&aes, &ces);
    section_table("50cm", &a50, 5.90);
    section_table("easystar", &aes, 8.17);
    aircraft_table("50cm", &c50, 5.90);
    aircraft_table("easystar", &ces, 8.17);
    return 0;
}
