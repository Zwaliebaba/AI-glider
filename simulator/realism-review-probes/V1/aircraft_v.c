#include "sim/aircraft.h"

#include <string.h>
#include <stdlib.h>

// ---- Verifier 1 variant switches, read from the environment at aircraft_init(). ----
// With no variable set this file computes exactly what sim/src/aircraft.c computes.
typedef struct {
    int anti_mode;          // V_ANTI: 0 off, 1 uniform factor on the antisymmetric strip angle, 2 lattice matrix
    double anti_factor;     // V_ANTI_F (mode 1)
    double flat_k;          // V_FLATK: rolling moment coefficient per rad sideslip per unit wing CL (negative is stable)
    double p_scale;         // V_PSCALE: scales only the roll-rate part of the wing strips' local velocity
    double blend_deg;       // V_BLEND: width of the stall blend, deg (code: 3)
    double floor;           // V_FLOOR: post-stall lift floor as a share of max_lift (code: none = 0)
    double warp_deg;        // V_WARP: right wing incidence minus left wing incidence, deg
    double fin_deg;         // V_FIN: fin incidence, deg
    double t0_scale;        // V_T0S
    double v0_scale;        // V_V0S
    int prop_law;           // V_PROP: 1 = T0*x*(x - V/V0), negative thrust allowed
    double downwash;        // V_DW: scale on the downwash
    double tail_inc_deg;    // V_TAILINC: tail incidence override, deg (unset: unchanged)
    int tail_inc_set;
    double torque_arm;      // V_QT: propeller reaction torque / thrust, m (rolls left)
    double thrust_z;        // V_TZ: thrust line above the centre of gravity, m
    double iyy_scale;       // V_IYY
    double inertia_scale;   // V_INERTIA: all three
    double cg_shift;        // V_CG: centre of gravity moved forward, m
} Variant;
static Variant V = {.anti_factor = 1, .p_scale = 1, .blend_deg = 3, .t0_scale = 1, .v0_scale = 1,
                    .downwash = 1, .iyy_scale = 1, .inertia_scale = 1};
static double env_or(const char *name, double fallback) {
    const char *s = getenv(name);
    return s && *s ? atof(s) : fallback;
}
static void variant_load(void) {
    V.anti_mode = (int)env_or("V_ANTI", 0);
    V.anti_factor = env_or("V_ANTI_F", 1);
    V.flat_k = env_or("V_FLATK", 0);
    V.p_scale = env_or("V_PSCALE", 1);
    V.blend_deg = env_or("V_BLEND", 3);
    V.floor = env_or("V_FLOOR", 0);
    V.warp_deg = env_or("V_WARP", 0);
    V.fin_deg = env_or("V_FIN", 0);
    V.t0_scale = env_or("V_T0S", 1);
    V.v0_scale = env_or("V_V0S", 1);
    V.prop_law = (int)env_or("V_PROP", 0);
    V.downwash = env_or("V_DW", 1);
    V.tail_inc_set = getenv("V_TAILINC") != NULL;
    V.tail_inc_deg = env_or("V_TAILINC", 0);
    V.torque_arm = env_or("V_QT", 0);
    V.thrust_z = env_or("V_TZ", 0);
    V.iyy_scale = env_or("V_IYY", 1);
    V.inertia_scale = env_or("V_INERTIA", 1);
    V.cg_shift = env_or("V_CG", 0);
}
// Antisymmetric coupling of the wing strips from the verifier's own vortex lattice (v1_vlm.py, 8 x 4):
// effective antisymmetric angle of strip i (root..tip) per unit antisymmetric angle of strip j,
// in units of the code's own strip lift slope.
static const double G_50[6][6] = {
#include "g50.inc"
};
static const double G_ES[6][6] = {
#include "ges.inc"
};
static const double (*G_now)[6] = G_50;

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
    variant_load();
    AircraftConfig changed = *config;
    changed.static_thrust *= V.t0_scale;
    changed.zero_thrust_speed *= V.v0_scale;
    changed.inertia.y *= V.iyy_scale;
    changed.inertia = vec3_scale(changed.inertia, V.inertia_scale);
    if (V.tail_inc_set) changed.tail_incidence = deg_to_rad(V.tail_inc_deg);
    changed.wing_ahead_of_cg -= V.cg_shift;
    changed.tail_arm += V.cg_shift;
    const AircraftConfig *c = &changed;
    memset(aircraft, 0, sizeof *aircraft);
    aircraft->config = *c;
    aircraft->state.attitude.w = 1;
    G_now = c->span > 1.0 ? G_ES : G_50;
    const char *flat = getenv("V_FLATK");
    if (flat && strcmp(flat, "vlm") == 0) V.flat_k = c->span > 1.0 ? -0.0713 : -0.1217;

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
                .incidence = c->wing_incidence + side * deg_to_rad(V.warp_deg) / 2,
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
                       vec3(0, 1, 0), deg_to_rad(V.fin_deg));
}

// Linear lift up to max_lift, blending into flat-plate behaviour past the stall.
static Coefficients coefficients(const Section *s, double alpha, double reynolds) {
    const double linear = s->lift_slope * (alpha - s->zero_lift_angle);
    double plate = clamp(1.1 * sin(2 * alpha), -0.8, 0.8);
    if (V.floor > 0 && fabs(alpha) < deg_to_rad(35)) {
        plate = linear > 0 ? fmax(plate, V.floor * s->max_lift) : fmin(plate, -V.floor * s->max_lift);
    }
    const double excess = (fabs(linear) - s->max_lift) / (s->lift_slope * deg_to_rad(V.blend_deg));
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
    const double x = clamp(throttle, 0.0, 1.0);
    if (V.prop_law == 1) return x <= 0 ? 0 : c->static_thrust * x * (x - airspeed / c->zero_thrust_speed);
    const double fade = fmax(0.0, 1 - airspeed / c->zero_thrust_speed);
    return c->static_thrust * x * fade;
}

double aircraft_power(const AircraftConfig *config, double throttle, double airspeed) {
    const double force = fmax(0.0, thrust(config, throttle, airspeed));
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

    const double pull = thrust(c, controls->throttle, airspeed);
    Vec3 force = vec3(pull, 0, 0);
    force = vec3_add(force, vec3_scale(air, -0.5 * SIM_AIR_DENSITY * airspeed * c->body_drag_area));
    Vec3 moment = vec3(-V.torque_arm * pull, -V.thrust_z * pull, 0);

    // Variant: the wing strips' angles, coupled across the span.
    double wing_alpha[2 * WING_PANELS_PER_HALF];
    double wing_cl[2 * WING_PANELS_PER_HALF];
    const int couple = V.anti_mode == 1 || V.anti_mode == 2;
    const int couple_circulation = V.anti_mode == 3 || V.anti_mode == 4;
    if (couple_circulation) {
        // Modes 3 and 4: couple the antisymmetric part of the strips' circulation (speed x CL), so
        // that the loading from yaw rate is reduced as well. 3: lattice matrix, 4: uniform factor.
        const int n = WING_PANELS_PER_HALF;
        double circ[2 * WING_PANELS_PER_HALF], spd[2 * WING_PANELS_PER_HALF];
        for (int i = 0; i < 2 * n; ++i) {
            const Panel *p = &aircraft->panels[i];
            const Vec3 turning = vec3(s->rates.x * V.p_scale, s->rates.y, s->rates.z);
            const Vec3 local = vec3_add(air, vec3_cross(turning, p->position));
            const double forward = local.x, normal = vec3_dot(local, p->up);
            const double speed = sqrt(forward * forward + normal * normal);
            double a = atan2(-normal, forward) + p->incidence;
            if (i % n >= n / 2) a += (p->position.y < 0 ? 1 : -1) * c->aileron_effectiveness * aileron;
            const double reynolds = SIM_AIR_DENSITY * speed * p->chord / SIM_AIR_VISCOSITY;
            spd[i] = speed;
            circ[i] = speed * coefficients(&p->section, a, reynolds).lift;
        }
        for (int i = 0; i < n; ++i) {
            const double sym = (circ[i + n] + circ[i]) / 2;
            double anti = 0;
            if (V.anti_mode == 4) {
                anti = V.anti_factor * (circ[i + n] - circ[i]) / 2;
            } else {
                for (int j = 0; j < n; ++j) anti += G_now[i][j] * (circ[j + n] - circ[j]) / 2;
            }
            wing_cl[i] = spd[i] > 1e-3 ? (sym - anti) / spd[i] : 0;
            wing_cl[i + n] = spd[i + n] > 1e-3 ? (sym + anti) / spd[i + n] : 0;
        }
    }
    if (couple) {
        double raw[2 * WING_PANELS_PER_HALF];
        for (int i = 0; i < 2 * WING_PANELS_PER_HALF; ++i) {
            const Panel *p = &aircraft->panels[i];
            const Vec3 turning = vec3(s->rates.x * V.p_scale, s->rates.y, s->rates.z);
            const Vec3 local = vec3_add(air, vec3_cross(turning, p->position));
            double a = atan2(-vec3_dot(local, p->up), local.x) + p->incidence;
            if (i % WING_PANELS_PER_HALF >= WING_PANELS_PER_HALF / 2) {
                a += (p->position.y < 0 ? 1 : -1) * c->aileron_effectiveness * aileron;
            }
            raw[i] = a;
        }
        const int n = WING_PANELS_PER_HALF;
        for (int i = 0; i < n; ++i) {
            const double sym = (raw[i + n] + raw[i]) / 2;
            double anti = 0;  // right minus left, halved
            if (V.anti_mode == 1) {
                anti = V.anti_factor * (raw[i + n] - raw[i]) / 2;
            } else {
                for (int j = 0; j < n; ++j) anti += G_now[i][j] * (raw[j + n] - raw[j]) / 2;
            }
            wing_alpha[i] = sym - anti;
            wing_alpha[i + n] = sym + anti;
        }
    }

    // Wing panels come first, so their mean lift gives the downwash at the tail.
    double wing_lift = 0;
    for (int i = 0; i < PANEL_COUNT; ++i) {
        const Panel *p = &aircraft->panels[i];
        Vec3 turning = s->rates;
        if (p->kind == PANEL_WING) turning.x *= V.p_scale;
        const Vec3 local = vec3_add(air, vec3_cross(turning, p->position));
        const double forward = local.x, normal = vec3_dot(local, p->up);
        const double speed_squared = forward * forward + normal * normal;
        if (speed_squared < 1e-6) continue;
        const double speed = sqrt(speed_squared);

        double alpha = atan2(-normal, forward) + p->incidence;
        // Ailerons span the outer half of each wing.
        if (p->kind == PANEL_WING && i % WING_PANELS_PER_HALF >= WING_PANELS_PER_HALF / 2) {
            alpha += (p->position.y < 0 ? 1 : -1) * c->aileron_effectiveness * aileron;
        }
        if (couple && p->kind == PANEL_WING) alpha = wing_alpha[i];
        if (p->kind == PANEL_ELEVATOR) {
            const double downwash = V.downwash * 2 * wing_lift / (SIM_PI * c->span / c->chord);
            alpha -= downwash + c->control_effectiveness * elevator;
        } else if (p->kind == PANEL_RUDDER) {
            // Right rudder pushes the tail left, against the panel's "up" direction.
            alpha -= c->control_effectiveness * rudder;
        }

        const double reynolds = SIM_AIR_DENSITY * speed * p->chord / SIM_AIR_VISCOSITY;
        Coefficients k = coefficients(&p->section, alpha, reynolds);
        if (couple_circulation && p->kind == PANEL_WING) k.lift = wing_cl[i];
        if (p->kind == PANEL_WING) wing_lift += k.lift / (2 * WING_PANELS_PER_HALF);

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

    if (V.flat_k != 0 && airspeed > 0.5) {
        // Rolling moment of a lifting wing in sideslip that strips cannot have (cross-flow on the
        // chordwise bound vorticity): Cl = flat_k * CL_wing * beta.
        const double beta = asin(clamp(air.y / airspeed, -1.0, 1.0));
        const double q_s_b = 0.5 * SIM_AIR_DENSITY * airspeed * airspeed * c->span * c->chord * c->span;
        moment.x += V.flat_k * clamp(wing_lift, -1.2, 1.2) * beta * q_s_b;
    }

    const Vec3 inertia = c->inertia, w = s->rates;
    const Vec3 momentum = vec3(inertia.x * w.x, inertia.y * w.y, inertia.z * w.z);
    const Vec3 net = vec3_sub(moment, vec3_cross(w, momentum));
    const Quat q = s->attitude;

    Derivative d;
    d.velocity = s->velocity;
    d.acceleration = vec3_add(vec3_scale(quat_rotate(q, force), 1 / c->mass),
                              vec3(0, 0, SIM_GRAVITY));
    d.angular_acceleration = vec3(net.x / inertia.x, net.y / inertia.y, net.z / inertia.z);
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

// Verifier access: body-frame force/moment free accelerations for linearisation.
void v1_derivative(const Aircraft *aircraft, const AircraftState *s, const Controls *controls,
                   const double wind[3], double out[13]) {
    const Derivative d = derivative(aircraft, s, controls, vec3(wind[0], wind[1], wind[2]));
    out[0] = d.velocity.x; out[1] = d.velocity.y; out[2] = d.velocity.z;
    out[3] = d.acceleration.x; out[4] = d.acceleration.y; out[5] = d.acceleration.z;
    out[6] = d.attitude_rate.w; out[7] = d.attitude_rate.x; out[8] = d.attitude_rate.y; out[9] = d.attitude_rate.z;
    out[10] = d.angular_acceleration.x; out[11] = d.angular_acceleration.y; out[12] = d.angular_acceleration.z;
}
