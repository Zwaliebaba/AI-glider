#!/usr/bin/env python3
"""Generates aircraft_var.c from the repository's sim/src/aircraft.c by textual patches.
Every knob defaults to the repository's behaviour; with all knobs at default the variant must reproduce
the original exactly (checked by p08_variant_check.py). Knobs are read from environment variables at
aircraft_init() and can also be set through b_knob() from Python.

  B_BLEND_DEG   width of the stall blend in degrees of angle of attack (repository: 3)
  B_POST_FLOOR  post-stall lift is not allowed below this share of max_lift (repository: 0 = no floor)
  B_ANTI        factor on the antisymmetric part of the wing panels' circulation, speed x CL (repository: 1)
  B_IXZ         product of inertia Ixz, kg m^2 (repository: 0)
  B_TORQUE      rolling moment per newton of thrust, m (reaction torque of the propeller; repository: 0)
  B_SIDE_AREA   body side-force area, m^2: Y = -0.5 rho |V| v * area, applied B_SIDE_X ahead of the cg (repository: 0)
  B_WARP_DEG    differential wing incidence: left wing +warp/2, right wing -warp/2, degrees (repository: 0)
  B_FIN_DEG     fin incidence offset, degrees (repository: 0)
  B_IXX_SCALE, B_IYY_SCALE, B_IZZ_SCALE   factors on the principal moments of inertia (repository: 1)
  B_THRUST_Z    height of the thrust line above the centre of gravity, m: pitching moment -z*T (repository: 0)
  B_DOWNWASH_LAG  1: the downwash at the tail follows the wing's lift through a first-order lag of tail_arm/airspeed,
                  advanced once per aircraft_step (repository: 0 = instantaneous). Only acts in time simulation.
"""
import sys
src = open("/work/AI-glider/sim/src/aircraft.c").read()

def rep(old, new, count=1):
    global src
    assert src.count(old) == count, (old, src.count(old))
    src = src.replace(old, new)

rep('#include <string.h>\n', '''#include <string.h>
#include <stdlib.h>

// ---- specialist B's knobs (defaults reproduce the repository) ----
static double b_blend_deg = 3, b_post_floor = 0, b_anti = 1, b_ixz = 0, b_torque = 0;
static double b_side_area = 0, b_side_x = 0, b_warp_deg = 0, b_fin_deg = 0;
static double b_ixx_scale = 1, b_iyy_scale = 1, b_izz_scale = 1, b_downwash_lag = 0, b_thrust_z = 0;
// lagged downwash per aircraft object (the state lives outside AircraftState so that the header stays unchanged)
enum { B_SLOTS = 64 };
static struct { const void *key; double eps; int valid; } b_slots[B_SLOTS];
static int b_slot(const void *key) {
    for (int i = 0; i < B_SLOTS; ++i) if (b_slots[i].key == key) return i;
    for (int i = 0; i < B_SLOTS; ++i) if (b_slots[i].key == 0) { b_slots[i].key = key; b_slots[i].valid = 0; return i; }
    b_slots[0].key = key; b_slots[0].valid = 0; return 0;
}
static double b_last_downwash = 0;
static int b_env_read = 0;
static double b_env(const char *name, double fallback) {
    const char *s = getenv(name);
    return s ? atof(s) : fallback;
}
static void b_read_env(void) {
    if (b_env_read) return;
    b_env_read = 1;
    b_blend_deg = b_env("B_BLEND_DEG", b_blend_deg);
    b_post_floor = b_env("B_POST_FLOOR", b_post_floor);
    b_anti = b_env("B_ANTI", b_anti);
    b_ixz = b_env("B_IXZ", b_ixz);
    b_torque = b_env("B_TORQUE", b_torque);
    b_side_area = b_env("B_SIDE_AREA", b_side_area);
    b_side_x = b_env("B_SIDE_X", b_side_x);
    b_warp_deg = b_env("B_WARP_DEG", b_warp_deg);
    b_fin_deg = b_env("B_FIN_DEG", b_fin_deg);
    b_ixx_scale = b_env("B_IXX_SCALE", b_ixx_scale);
    b_iyy_scale = b_env("B_IYY_SCALE", b_iyy_scale);
    b_izz_scale = b_env("B_IZZ_SCALE", b_izz_scale);
    b_downwash_lag = b_env("B_DOWNWASH_LAG", b_downwash_lag);
    b_thrust_z = b_env("B_THRUST_Z", b_thrust_z);
}
void b_knob(int which, double value) {
    b_env_read = 1;
    double *knobs[] = {&b_blend_deg, &b_post_floor, &b_anti, &b_ixz, &b_torque, &b_side_area, &b_side_x, &b_warp_deg, &b_fin_deg,
                       &b_ixx_scale, &b_iyy_scale, &b_izz_scale, &b_downwash_lag, &b_thrust_z};
    *knobs[which] = value;
}
''')

# asymmetries are applied when the panels are built
rep('''    *next = tail_panel(PANEL_RUDDER, c->vertical_tail_area, 1.8, vec3(-c->tail_arm, 0, -0.05),
                       vec3(0, 1, 0), 0);
}''', '''    *next = tail_panel(PANEL_RUDDER, c->vertical_tail_area, 1.8, vec3(-c->tail_arm, 0, -0.05),
                       vec3(0, 1, 0), 0);
    b_read_env();
    for (int i = 0; i < 2 * WING_PANELS_PER_HALF; ++i) {
        aircraft->panels[i].incidence += (i < WING_PANELS_PER_HALF ? 0.5 : -0.5) * deg_to_rad(b_warp_deg);
    }
    aircraft->panels[PANEL_COUNT - 1].incidence += deg_to_rad(b_fin_deg);
    aircraft->config.inertia.x *= b_ixx_scale;
    aircraft->config.inertia.y *= b_iyy_scale;
    aircraft->config.inertia.z *= b_izz_scale;
    b_slots[b_slot(aircraft)].valid = 0;
}''')

# lagged downwash
rep('''            const double downwash = 2 * wing_lift / (SIM_PI * c->span / c->chord);''',
    '''            double downwash = 2 * wing_lift / (SIM_PI * c->span / c->chord);
            b_last_downwash = downwash;
            if (b_downwash_lag != 0) {
                const int slot = b_slot(aircraft);
                if (b_slots[slot].valid) downwash = b_slots[slot].eps;
            }''')
rep('''    const Derivative k1 = derivative(aircraft, &start, controls, wind);
''', '''    const Derivative k1 = derivative(aircraft, &start, controls, wind);
    if (b_downwash_lag != 0) {
        const int slot = b_slot(aircraft);
        const double speed = fmax(vec3_norm(vec3_sub(start.velocity, wind)), 1.0);
        const double tau = aircraft->config.tail_arm / speed;
        if (!b_slots[slot].valid) { b_slots[slot].eps = b_last_downwash; b_slots[slot].valid = 1; }
        else b_slots[slot].eps += (b_last_downwash - b_slots[slot].eps) * (1 - exp(-dt / tau));
    }
''')

# stall blend width and post-stall floor
rep('''    const double excess = (fabs(linear) - s->max_lift) / (s->lift_slope * deg_to_rad(3));''',
    '''    const double excess = (fabs(linear) - s->max_lift) / (s->lift_slope * deg_to_rad(b_blend_deg));''')
rep('''    const double plate = clamp(1.1 * sin(2 * alpha), -0.8, 0.8);''',
    '''    double plate = clamp(1.1 * sin(2 * alpha), -0.8, 0.8);
    if (b_post_floor > 0 && fabs(alpha) < deg_to_rad(45)) {
        const double floor_lift = b_post_floor * s->max_lift;
        if (linear > 0 && plate < floor_lift) plate = floor_lift;
        if (linear < 0 && plate > -floor_lift) plate = -floor_lift;
    }''')

# body side force and propeller torque
rep('''    Vec3 moment = vec3(0, 0, 0);
''', '''    Vec3 moment = vec3(0, 0, 0);
    {
        const double side = -0.5 * SIM_AIR_DENSITY * airspeed * air.y * b_side_area;
        force.y += side;
        moment.z += b_side_x * side;
        moment.x -= b_torque * thrust(c, controls->throttle, airspeed);
        moment.y -= b_thrust_z * thrust(c, controls->throttle, airspeed);
    }
''')

# two passes over the panels so that the antisymmetric part of the wing lift can be scaled
rep('''        const double reynolds = SIM_AIR_DENSITY * speed * p->chord / SIM_AIR_VISCOSITY;
        const Coefficients k = coefficients(&p->section, alpha, reynolds);
        if (p->kind == PANEL_WING) wing_lift += k.lift / (2 * WING_PANELS_PER_HALF);
''', '''        const double reynolds = SIM_AIR_DENSITY * speed * p->chord / SIM_AIR_VISCOSITY;
        Coefficients k = coefficients(&p->section, alpha, reynolds);
        if (p->kind == PANEL_WING) wing_lift += k.lift / (2 * WING_PANELS_PER_HALF);
        if (p->kind == PANEL_WING && b_anti != 1) {
            // mirror panel: evaluate its lift coefficient with the same local-flow rules
            const int j = i < WING_PANELS_PER_HALF ? i + WING_PANELS_PER_HALF : i - WING_PANELS_PER_HALF;
            const Panel *m = &aircraft->panels[j];
            const Vec3 lm = vec3_add(air, vec3_cross(s->rates, m->position));
            const double fm = lm.x, nm = vec3_dot(lm, m->up);
            double am = atan2(-nm, fm) + m->incidence;
            if (j % WING_PANELS_PER_HALF >= WING_PANELS_PER_HALF / 2) {
                am += (m->position.y < 0 ? 1 : -1) * c->aileron_effectiveness * aileron;
            }
            const double sm = sqrt(fm * fm + nm * nm);
            const double rm = SIM_AIR_DENSITY * sm * m->chord / SIM_AIR_VISCOSITY;
            const Coefficients km = coefficients(&m->section, am, rm);
            // the circulation is proportional to local speed times lift coefficient; lifting line reduces its
            // antisymmetric part (from sideslip on dihedral, roll rate, yaw rate and aileron alike)
            const double gi = speed * k.lift, gj = sm * km.lift;
            const double sym = 0.5 * (gi + gj), anti = 0.5 * (gi - gj);
            k.lift = (sym + b_anti * anti) / speed;
        }
''')

# full inertia tensor with Ixz
rep('''    const Vec3 inertia = c->inertia, w = s->rates;
    const Vec3 momentum = vec3(inertia.x * w.x, inertia.y * w.y, inertia.z * w.z);
    const Vec3 net = vec3_sub(moment, vec3_cross(w, momentum));''',
    '''    const Vec3 inertia = c->inertia, w = s->rates;
    const Vec3 momentum = vec3(inertia.x * w.x - b_ixz * w.z, inertia.y * w.y, inertia.z * w.z - b_ixz * w.x);
    const Vec3 net = vec3_sub(moment, vec3_cross(w, momentum));''')
rep('''    d.angular_acceleration = vec3(net.x / inertia.x, net.y / inertia.y, net.z / inertia.z);''',
    '''    {
        const double det = inertia.x * inertia.z - b_ixz * b_ixz;
        d.angular_acceleration = vec3((inertia.z * net.x + b_ixz * net.z) / det, net.y / inertia.y,
                                      (b_ixz * net.x + inertia.x * net.z) / det);
    }''')
open("aircraft_var.c", "w").write(src)
print("aircraft_var.c written,", len(src.splitlines()), "lines")
