#include "sim/aircraft.h"

#include <string.h>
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

typedef struct {
    double lift, drag;
} Coefficients;

typedef struct {
    Vec3 velocity;
    Vec3 acceleration;
    Vec3 angular_acceleration;
    Quat attitude_rate;
} Derivative;

AircraftConfig aircraft_50cm_config(void) {
    const AircraftConfig config = {
        .mass = 0.081,
        .inertia = {0.00038, 0.00031, 0.00067},

        .span = 0.50,
        .chord = 0.11,
        .inner_dihedral = deg_to_rad(4),
        .outer_dihedral = deg_to_rad(16),
        .wing_incidence = deg_to_rad(2),
        .wing_ahead_of_cg = 0.006,
        .max_lift = 0.95,
        .wing_profile_drag = 0.028,  // midway between the sizing script's cases
        .body_drag_area = 0.016 * 0.055,

        .tail_arm = 0.25,
        .horizontal_tail_area = 0.0125,  // with less, two degrees of elevator led to a dive
        .vertical_tail_area = 0.0044,
        .tail_incidence = deg_to_rad(1.4),  // trims near 5.9 m/s with neutral elevator
        .control_effectiveness = 0.55,
        .max_deflection = deg_to_rad(25),

        .static_thrust = 0.75,
        .zero_thrust_speed = 13.0,
        .propeller_diameter = 0.10,
        .drive_efficiency = 0.48,
        .avionics_power = 1.35,
    };
    return config;
}

AircraftConfig aircraft_easystar_config(void) {
    const AircraftConfig config = {
        .mass = 0.76,  // 700 g and 60 g of our boards
        .inertia = {0.032, 0.037, 0.065},

        .span = 1.366,
        .chord = 0.205,  // 28 dm^2
        .inner_dihedral = deg_to_rad(4),
        .outer_dihedral = deg_to_rad(8),
        .wing_incidence = deg_to_rad(2),
        .wing_ahead_of_cg = 0.020,
        .max_lift = 1.0,
        .wing_profile_drag = 0.028,
        .body_drag_area = 0.018 * 0.28,
        .aileron_effectiveness = 0.35,

        .tail_arm = 0.55,
        .horizontal_tail_area = 0.045,
        .vertical_tail_area = 0.020,
        .tail_incidence = deg_to_rad(1.4),  // trims near 8 m/s with neutral elevator
        .control_effectiveness = 0.55,
        .max_deflection = deg_to_rad(25),

        .static_thrust = 8.0,  // 150 W, 14 A from three cells
        .zero_thrust_speed = 22.0,
        .propeller_diameter = 0.178,
        .drive_efficiency = 0.60,
        .avionics_power = 1.35,
    };
    return config;
}

static double finite_lift_slope(double aspect_ratio) {
    return 2 * SIM_PI / (1 + 2 / aspect_ratio);
}

static Panel tail_panel(PanelKind kind, double area, double aspect_ratio, Vec3 position, Vec3 up,
                        double incidence) {
    const Panel panel = {
        .kind = kind,
        .position = position,
        .up = up,
        .area = area,
        .chord = sqrt(area / aspect_ratio),
        .incidence = incidence,
        .section = {.lift_slope = finite_lift_slope(aspect_ratio),
                    .max_lift = 0.8,
                    .profile_drag = 0.025,
                    .induced_factor = 1 / (SIM_PI * aspect_ratio * 0.8)},
    };
    return panel;
}

void aircraft_init(Aircraft *aircraft, const AircraftConfig *config) {
    const AircraftConfig *c = config;
    memset(aircraft, 0, sizeof *aircraft);
    aircraft->config = *c;
    aircraft->state.attitude.w = 1;

    const double aspect_ratio = c->span / c->chord;
    const Section wing = {
        .lift_slope = finite_lift_slope(aspect_ratio),
        .zero_lift_angle = deg_to_rad(-4),
        .max_lift = c->max_lift,
        .profile_drag = c->wing_profile_drag,
        .induced_factor = 1 / (SIM_PI * aspect_ratio * 0.85),
        .pitching_moment = -0.08,
    };
    const double width = c->span / 2 / WING_PANELS_PER_HALF;
    Panel *next = aircraft->panels;
    for (int side = -1; side <= 1; side += 2) {
        double y = 0, z = 0;
        for (int i = 0; i < WING_PANELS_PER_HALF; ++i) {
            const double dihedral =
                2 * i < WING_PANELS_PER_HALF ? c->inner_dihedral : c->outer_dihedral;
            const double dy = width * cos(dihedral), dz = -width * sin(dihedral);
            const Panel panel = {
                .kind = PANEL_WING,
                .position = vec3(c->wing_ahead_of_cg, side * (y + dy / 2), z + dz / 2),
                .up = vec3(0, -side * sin(dihedral), -cos(dihedral)),
                .area = width * c->chord,
                .chord = c->chord,
                .incidence = c->wing_incidence,
                .section = wing,
            };
            *next++ = panel;
            y += dy;
            z += dz;
        }
    }
    *next++ = tail_panel(PANEL_ELEVATOR, c->horizontal_tail_area, 4.0, vec3(-c->tail_arm, 0, 0),
                         vec3(0, 0, -1), c->tail_incidence);
    *next = tail_panel(PANEL_RUDDER, c->vertical_tail_area, 1.8, vec3(-c->tail_arm, 0, -0.05),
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
}

// Linear lift up to max_lift, blending into flat-plate behaviour past the stall.
static Coefficients coefficients(const Section *s, double alpha, double reynolds) {
    const double linear = s->lift_slope * (alpha - s->zero_lift_angle);
    double plate = clamp(1.1 * sin(2 * alpha), -0.8, 0.8);
    if (b_post_floor > 0 && fabs(alpha) < deg_to_rad(45)) {
        const double floor_lift = b_post_floor * s->max_lift;
        if (linear > 0 && plate < floor_lift) plate = floor_lift;
        if (linear < 0 && plate > -floor_lift) plate = -floor_lift;
    }
    const double excess = (fabs(linear) - s->max_lift) / (s->lift_slope * deg_to_rad(b_blend_deg));
    const double stalled = clamp(excess, 0.0, 1.0);
    const double attached = clamp(linear, -s->max_lift, s->max_lift);
    const double sine = sin(alpha);

    Coefficients k;
    k.lift = (1 - stalled) * attached + stalled * plate;
    k.drag = s->profile_drag * sqrt(50e3 / fmax(reynolds, 10e3)) +
             s->induced_factor * k.lift * k.lift + stalled * 1.8 * sine * sine;
    return k;
}

static double thrust(const AircraftConfig *c, double throttle, double airspeed) {
    const double fade = fmax(0.0, 1 - airspeed / c->zero_thrust_speed);
    return c->static_thrust * clamp(throttle, 0.0, 1.0) * fade;
}

double aircraft_power(const AircraftConfig *config, double throttle, double airspeed) {
    const double force = thrust(config, throttle, airspeed);
    const double disc = SIM_PI / 4 * config->propeller_diameter * config->propeller_diameter;
    const double half = airspeed / 2;
    const double wake = half + sqrt(half * half + force / (2 * SIM_AIR_DENSITY * disc));
    return force * wake / config->drive_efficiency + config->avionics_power;
}

static Derivative derivative(const Aircraft *aircraft, const AircraftState *s,
                             const Controls *controls, Vec3 wind) {
    const AircraftConfig *c = &aircraft->config;
    const Vec3 forward_axis = vec3(1, 0, 0);
    const Vec3 air = quat_unrotate(s->attitude, vec3_sub(s->velocity, wind));
    const double airspeed = vec3_norm(air);
    const double elevator = clamp(controls->elevator, -c->max_deflection, c->max_deflection);
    const double aileron = clamp(controls->aileron, -c->max_deflection, c->max_deflection);
    const double rudder = clamp(controls->rudder, -c->max_deflection, c->max_deflection);

    Vec3 force = vec3(thrust(c, controls->throttle, airspeed), 0, 0);
    force = vec3_add(force, vec3_scale(air, -0.5 * SIM_AIR_DENSITY * airspeed * c->body_drag_area));
    Vec3 moment = vec3(0, 0, 0);
    {
        const double side = -0.5 * SIM_AIR_DENSITY * airspeed * air.y * b_side_area;
        force.y += side;
        moment.z += b_side_x * side;
        moment.x -= b_torque * thrust(c, controls->throttle, airspeed);
        moment.y -= b_thrust_z * thrust(c, controls->throttle, airspeed);
    }

    // Wing panels come first, so their mean lift gives the downwash at the tail.
    double wing_lift = 0;
    for (int i = 0; i < PANEL_COUNT; ++i) {
        const Panel *p = &aircraft->panels[i];
        const Vec3 local = vec3_add(air, vec3_cross(s->rates, p->position));
        const double forward = local.x, normal = vec3_dot(local, p->up);
        const double speed_squared = forward * forward + normal * normal;
        if (speed_squared < 1e-6) continue;
        const double speed = sqrt(speed_squared);

        double alpha = atan2(-normal, forward) + p->incidence;
        // Ailerons span the outer half of each wing.
        if (p->kind == PANEL_WING && i % WING_PANELS_PER_HALF >= WING_PANELS_PER_HALF / 2) {
            alpha += (p->position.y < 0 ? 1 : -1) * c->aileron_effectiveness * aileron;
        }
        if (p->kind == PANEL_ELEVATOR) {
            double downwash = 2 * wing_lift / (SIM_PI * c->span / c->chord);
            b_last_downwash = downwash;
            if (b_downwash_lag != 0) {
                const int slot = b_slot(aircraft);
                if (b_slots[slot].valid) downwash = b_slots[slot].eps;
            }
            alpha -= downwash + c->control_effectiveness * elevator;
        } else if (p->kind == PANEL_RUDDER) {
            // Right rudder pushes the tail left, against the panel's "up" direction.
            alpha -= c->control_effectiveness * rudder;
        }

        const double reynolds = SIM_AIR_DENSITY * speed * p->chord / SIM_AIR_VISCOSITY;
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

        const double pressure = 0.5 * SIM_AIR_DENSITY * speed_squared * p->area;
        const Vec3 along = vec3_add(vec3_scale(forward_axis, forward / speed),
                                    vec3_scale(p->up, normal / speed));
        const Vec3 lift_direction = vec3_sub(vec3_scale(p->up, forward / speed),
                                             vec3_scale(forward_axis, normal / speed));
        const Vec3 f = vec3_sub(vec3_scale(lift_direction, pressure * k.lift),
                                vec3_scale(along, pressure * k.drag));
        force = vec3_add(force, f);
        moment = vec3_add(moment, vec3_cross(p->position, f));
        // Nose-up axis of the panel: for a level wing this is body +y.
        const Vec3 pitch_axis = vec3_cross(forward_axis, p->up);
        const double pitching = pressure * p->chord * p->section.pitching_moment;
        moment = vec3_add(moment, vec3_scale(pitch_axis, pitching));
    }

    const Vec3 inertia = c->inertia, w = s->rates;
    const Vec3 momentum = vec3(inertia.x * w.x - b_ixz * w.z, inertia.y * w.y, inertia.z * w.z - b_ixz * w.x);
    const Vec3 net = vec3_sub(moment, vec3_cross(w, momentum));
    const Quat q = s->attitude;

    Derivative d;
    d.velocity = s->velocity;
    d.acceleration = vec3_add(vec3_scale(quat_rotate(q, force), 1 / c->mass),
                              vec3(0, 0, SIM_GRAVITY));
    {
        const double det = inertia.x * inertia.z - b_ixz * b_ixz;
        d.angular_acceleration = vec3((inertia.z * net.x + b_ixz * net.z) / det, net.y / inertia.y,
                                      (b_ixz * net.x + inertia.x * net.z) / det);
    }
    d.attitude_rate.w = 0.5 * (-q.x * w.x - q.y * w.y - q.z * w.z);
    d.attitude_rate.x = 0.5 * (q.w * w.x + q.y * w.z - q.z * w.y);
    d.attitude_rate.y = 0.5 * (q.w * w.y - q.x * w.z + q.z * w.x);
    d.attitude_rate.z = 0.5 * (q.w * w.z + q.x * w.y - q.y * w.x);
    return d;
}

static AircraftState advance(AircraftState s, const Derivative *d, double h) {
    s.position = vec3_add(s.position, vec3_scale(d->velocity, h));
    s.velocity = vec3_add(s.velocity, vec3_scale(d->acceleration, h));
    s.rates = vec3_add(s.rates, vec3_scale(d->angular_acceleration, h));
    s.attitude.w += d->attitude_rate.w * h;
    s.attitude.x += d->attitude_rate.x * h;
    s.attitude.y += d->attitude_rate.y * h;
    s.attitude.z += d->attitude_rate.z * h;
    return s;
}

void aircraft_step(Aircraft *aircraft, const Controls *controls, Vec3 wind, double dt) {
    // Classic fourth-order Runge-Kutta.
    const AircraftState start = aircraft->state;
    const Derivative k1 = derivative(aircraft, &start, controls, wind);
    if (b_downwash_lag != 0) {
        const int slot = b_slot(aircraft);
        const double speed = fmax(vec3_norm(vec3_sub(start.velocity, wind)), 1.0);
        const double tau = aircraft->config.tail_arm / speed;
        if (!b_slots[slot].valid) { b_slots[slot].eps = b_last_downwash; b_slots[slot].valid = 1; }
        else b_slots[slot].eps += (b_last_downwash - b_slots[slot].eps) * (1 - exp(-dt / tau));
    }
    const AircraftState s2 = advance(start, &k1, dt / 2);
    const Derivative k2 = derivative(aircraft, &s2, controls, wind);
    const AircraftState s3 = advance(start, &k2, dt / 2);
    const Derivative k3 = derivative(aircraft, &s3, controls, wind);
    const AircraftState s4 = advance(start, &k3, dt);
    const Derivative k4 = derivative(aircraft, &s4, controls, wind);

    AircraftState next = advance(start, &k1, dt / 6);
    next = advance(next, &k2, dt / 3);
    next = advance(next, &k3, dt / 3);
    next = advance(next, &k4, dt / 6);
    next.attitude = quat_normalize(next.attitude);

    const double airspeed = vec3_norm(vec3_sub(start.velocity, wind));
    next.energy_used += aircraft_power(&aircraft->config, controls->throttle, airspeed) * dt;
    aircraft->state = next;
}
