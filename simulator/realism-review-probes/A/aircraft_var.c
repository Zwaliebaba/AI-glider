#include "sim/aircraft.h"

#include <string.h>
#include <stdlib.h>
#include "gmatrix.h"

// ---- specialist A: switches of the patched copy. All defaults reproduce aircraft.c. ----
typedef struct {
    int thrust_law;          // 0: T0*thr*(1-V/V0).  1: T0*x*(x - V/V0), x = rpm fraction from throttle
    double thrust_dr;        // share of the supply voltage lost in the winding at full throttle (law 1)
    double thrust_z;         // m, thrust line above the centre of gravity (nose-down moment T*z)
    double torque_per_thrust;  // m, propeller reaction torque / thrust; rolls left (right-hand propeller)
    double flap_clmax;       // share of a surface's linear lift increment that also moves CLmax (0: none)
    double stall_width_deg;  // width of the blend into the plate curve, deg of alpha (code: 3)
    double cm_stall;         // centre of pressure moves aft by this share of the chord when stalled
    double downwash_scale;   // multiplies the downwash angle at the tail
    double tail_q;           // dynamic pressure at the tail / free stream
    int use_g;               // 1: wing panels influence each other through GMATRIX (vortex lattice)
    double clb_planar;       // 1: adds the rolling moment of a flat wing in sideslip, -(0.75c-0.04b)*beta*L
    double wing_k_extra;     // added to the wing's induced factor (profile drag growing with CL^2)
    double downwash_lag;     // 1: downwash delayed by tail_arm / V (first-order, from alpha rate)
    double prop_drag_area;   // m^2, drag area of the stopped propeller, applied when throttle = 0
    int apply;               // thrust_z, torque, prop drag: 0 both airframes, 1 only 50 cm, 2 only EasyStar
    double clmax_scale;      // multiplies the wing's max_lift in aircraft_init (1: unchanged)
    double static_thrust_scale, zero_speed_scale;  // battery state: scale T0 and V0 (1: unchanged)
    double tail_inc_50, tail_inc_es;  // deg added to the tail incidence (retrim after a model change)
    double clp_scale;        // scales the part of each wing panel's angle of attack that comes from roll rate (1: unchanged)
    double anti_scale;       // scales the left-right antisymmetric part of the wing's attached lift (1: unchanged)
} Knobs;
Knobs KN = {.stall_width_deg = 3, .downwash_scale = 1, .tail_q = 1, .clmax_scale = 1, .static_thrust_scale = 1, .zero_speed_scale = 1, .clp_scale = 1, .anti_scale = 1};

static double env_or(const char *name, double fallback) {
    const char *v = getenv(name);
    return v ? atof(v) : fallback;
}
__attribute__((constructor)) static void knobs_from_environment(void) {
    KN.thrust_law = (int)env_or("KN_THRUST_LAW", KN.thrust_law);
    KN.thrust_dr = env_or("KN_THRUST_DR", KN.thrust_dr);
    KN.thrust_z = env_or("KN_THRUST_Z", KN.thrust_z);
    KN.torque_per_thrust = env_or("KN_TORQUE_PER_THRUST", KN.torque_per_thrust);
    KN.flap_clmax = env_or("KN_FLAP_CLMAX", KN.flap_clmax);
    KN.stall_width_deg = env_or("KN_STALL_WIDTH_DEG", KN.stall_width_deg);
    KN.cm_stall = env_or("KN_CM_STALL", KN.cm_stall);
    KN.downwash_scale = env_or("KN_DOWNWASH_SCALE", KN.downwash_scale);
    KN.tail_q = env_or("KN_TAIL_Q", KN.tail_q);
    KN.use_g = (int)env_or("KN_USE_G", KN.use_g);
    KN.clb_planar = env_or("KN_CLB_PLANAR", KN.clb_planar);
    KN.wing_k_extra = env_or("KN_WING_K_EXTRA", KN.wing_k_extra);
    KN.downwash_lag = env_or("KN_DOWNWASH_LAG", KN.downwash_lag);
    KN.prop_drag_area = env_or("KN_PROP_DRAG_AREA", KN.prop_drag_area);
    KN.apply = (int)env_or("KN_APPLY", KN.apply);
    KN.clmax_scale = env_or("KN_CLMAX_SCALE", KN.clmax_scale);
    KN.static_thrust_scale = env_or("KN_STATIC_THRUST_SCALE", KN.static_thrust_scale);
    KN.zero_speed_scale = env_or("KN_ZERO_SPEED_SCALE", KN.zero_speed_scale);
    KN.tail_inc_50 = env_or("KN_TAIL_INC_50", KN.tail_inc_50);
    KN.tail_inc_es = env_or("KN_TAIL_INC_ES", KN.tail_inc_es);
    KN.clp_scale = env_or("KN_CLP_SCALE", KN.clp_scale);
    KN.anti_scale = env_or("KN_ANTI_SCALE", KN.anti_scale);
}
static int knob_applies(const AircraftConfig *c) {
    return KN.apply == 0 || (KN.apply == 1) == (c->span < 1.0);
}

typedef struct {
    double lift, drag;
    double stalled;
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
    aircraft->config.static_thrust *= KN.static_thrust_scale;
    aircraft->config.zero_thrust_speed *= KN.zero_speed_scale;
    aircraft->config.tail_incidence += deg_to_rad(c->span < 1.0 ? KN.tail_inc_50 : KN.tail_inc_es);
    aircraft->state.attitude.w = 1;

    const double aspect_ratio = c->span / c->chord;
    const Section wing = {
        .lift_slope = finite_lift_slope(aspect_ratio),
        .zero_lift_angle = deg_to_rad(-4),
        .max_lift = c->max_lift * KN.clmax_scale,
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
                         vec3(0, 0, -1), aircraft->config.tail_incidence);
    *next = tail_panel(PANEL_RUDDER, c->vertical_tail_area, 1.8, vec3(-c->tail_arm, 0, -0.05),
                       vec3(0, 1, 0), 0);
}

// Linear lift up to max_lift, blending into flat-plate behaviour past the stall.
// `alpha` already contains the angle shift of a deflected surface, `flap` is that shift alone,
// `linear` the attached-flow lift coefficient (the code's own value when the panels are independent).
static Coefficients coefficients_x(const Section *s, double alpha, double reynolds, double linear,
                                   double flap) {
    const double plate = clamp(1.1 * sin(2 * alpha), -0.8, 0.8);
    const double shift = KN.flap_clmax * s->lift_slope * flap;
    const double max_pos = fmax(0.05, s->max_lift + shift), max_neg = fmax(0.05, s->max_lift - shift);
    const double limit = linear >= 0 ? max_pos : max_neg;
    const double excess = (fabs(linear) - limit) / (s->lift_slope * deg_to_rad(KN.stall_width_deg));
    const double stalled = clamp(excess, 0.0, 1.0);
    const double attached = clamp(linear, -max_neg, max_pos);
    const double sine = sin(alpha);

    Coefficients k;
    k.lift = (1 - stalled) * attached + stalled * plate;
    k.drag = s->profile_drag * sqrt(50e3 / fmax(reynolds, 10e3)) +
             s->induced_factor * k.lift * k.lift + stalled * 1.8 * sine * sine;
    k.stalled = stalled;
    return k;
}

static Coefficients coefficients(const Section *s, double alpha, double reynolds) {
    return coefficients_x(s, alpha, reynolds, s->lift_slope * (alpha - s->zero_lift_angle), 0);
}

// Rotational speed as a share of the full-throttle value: throttle = dr*x^2 + (1-dr)*x.
static double rpm_share(double throttle) {
    const double t = clamp(throttle, 0.0, 1.0), dr = KN.thrust_dr;
    if (dr < 1e-9) return t;
    return (-(1 - dr) + sqrt((1 - dr) * (1 - dr) + 4 * dr * t)) / (2 * dr);
}

static double thrust(const AircraftConfig *c, double throttle, double airspeed) {
    if (KN.thrust_law == 1) {
        // Propeller at rotational speed x*n_max: T = CT(J) rho n^2 D^4 with CT falling linearly to
        // zero at the advance ratio J0. Below that the propeller brakes (negative thrust).
        const double x = rpm_share(throttle);
        return c->static_thrust * x * (x - airspeed / c->zero_thrust_speed);
    }
    const double fade = fmax(0.0, 1 - airspeed / c->zero_thrust_speed);
    return c->static_thrust * clamp(throttle, 0.0, 1.0) * fade;
}

double aircraft_power(const AircraftConfig *config, double throttle, double airspeed) {
    const double force = thrust(config, throttle, airspeed);
    if (force <= 0) return config->avionics_power;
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
    const int own = knob_applies(c);
    const double body_area = c->body_drag_area + (own && controls->throttle <= 0 ? KN.prop_drag_area : 0);
    force = vec3_add(force, vec3_scale(air, -0.5 * SIM_AIR_DENSITY * airspeed * body_area));
    Vec3 moment = own ? vec3(-KN.torque_per_thrust * pull, -KN.thrust_z * pull, 0) : vec3(0, 0, 0);

    // First pass over the wing: local angles of attack, so that panels can influence each other.
    double wing_alpha[2 * WING_PANELS_PER_HALF], wing_linear[2 * WING_PANELS_PER_HALF];
    double wing_flap[2 * WING_PANELS_PER_HALF];
    for (int i = 0; i < 2 * WING_PANELS_PER_HALF; ++i) {
        const Panel *p = &aircraft->panels[i];
        const Vec3 local = vec3_add(air, vec3_cross(s->rates, p->position));
        const double forward = local.x, normal = vec3_dot(local, p->up);
        wing_flap[i] = 0;
        if (i % WING_PANELS_PER_HALF >= WING_PANELS_PER_HALF / 2) {
            wing_flap[i] = (p->position.y < 0 ? 1 : -1) * c->aileron_effectiveness * aileron;
        }
        wing_alpha[i] = atan2(-normal, forward) + p->incidence + wing_flap[i];
        if (KN.clp_scale != 1) {
            // Same angle without the roll rate; only the roll-rate part is scaled.
            const Vec3 no_roll = vec3(0, s->rates.y, s->rates.z);
            const Vec3 l0 = vec3_add(air, vec3_cross(no_roll, p->position));
            const double a0 = atan2(-vec3_dot(l0, p->up), l0.x) + p->incidence + wing_flap[i];
            wing_alpha[i] = a0 + KN.clp_scale * (wing_alpha[i] - a0);
        }
    }
    const double (*G)[12] = GMATRIX[c->span > 1.0 ? 1 : 0];
    for (int i = 0; i < 2 * WING_PANELS_PER_HALF; ++i) {
        const Section *sec = &aircraft->panels[i].section;
        if (KN.use_g) {
            wing_linear[i] = 0;
            for (int j = 0; j < 2 * WING_PANELS_PER_HALF; ++j) {
                wing_linear[i] += G[i][j] * (wing_alpha[j] - sec->zero_lift_angle);
            }
        } else {
            wing_linear[i] = sec->lift_slope * (wing_alpha[i] - sec->zero_lift_angle);
        }
    }
    if (KN.anti_scale != 1) {
        for (int i = 0; i < WING_PANELS_PER_HALF; ++i) {
            const int l = i, r = i + WING_PANELS_PER_HALF;
            const double sym = 0.5 * (wing_linear[l] + wing_linear[r]), anti = 0.5 * (wing_linear[l] - wing_linear[r]);
            wing_linear[l] = sym + KN.anti_scale * anti;
            wing_linear[r] = sym - KN.anti_scale * anti;
        }
    }
    Vec3 wing_force = vec3(0, 0, 0);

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
        double flap = 0;
        // Ailerons span the outer half of each wing.
        if (p->kind == PANEL_WING && i % WING_PANELS_PER_HALF >= WING_PANELS_PER_HALF / 2) {
            flap = (p->position.y < 0 ? 1 : -1) * c->aileron_effectiveness * aileron;
        }
        if (p->kind == PANEL_ELEVATOR) {
            double downwash = KN.downwash_scale * 2 * wing_lift / (SIM_PI * c->span / c->chord);
            if (KN.downwash_lag > 0 && airspeed > 1) {
                // alpha rate from the wing's normal force and gravity; the tail sees the downwash
                // that left the wing tail_arm / V earlier.
                const Vec3 g_body = quat_unrotate(s->attitude, vec3(0, 0, SIM_GRAVITY));
                const double alpha_rate = (wing_force.z / c->mass + g_body.z) / fmax(air.x, 1.0) + s->rates.y;
                const double slope = KN.downwash_scale * 2 * aircraft->panels[0].section.lift_slope /
                                     (SIM_PI * c->span / c->chord);
                downwash -= KN.downwash_lag * slope * alpha_rate * c->tail_arm / airspeed;
            }
            flap = -c->control_effectiveness * elevator;
            alpha -= downwash;
        } else if (p->kind == PANEL_RUDDER) {
            // Right rudder pushes the tail left, against the panel's "up" direction.
            flap = -c->control_effectiveness * rudder;
        }
        alpha += flap;

        const double reynolds = SIM_AIR_DENSITY * speed * p->chord / SIM_AIR_VISCOSITY;
        Section section = p->section;
        if (p->kind == PANEL_WING) section.induced_factor += KN.wing_k_extra;
        const double linear = p->kind == PANEL_WING ? wing_linear[i]
                                                    : section.lift_slope * (alpha - section.zero_lift_angle);
        const Coefficients k = coefficients_x(&section, alpha, reynolds, linear, flap);
        if (p->kind == PANEL_WING) wing_lift += k.lift / (2 * WING_PANELS_PER_HALF);

        const double tail_factor = p->kind == PANEL_WING ? 1.0 : KN.tail_q;
        const double pressure = 0.5 * SIM_AIR_DENSITY * speed_squared * p->area * tail_factor;
        const Vec3 along = vec3_add(vec3_scale(forward_axis, forward / speed),
                                    vec3_scale(p->up, normal / speed));
        const Vec3 lift_direction = vec3_sub(vec3_scale(p->up, forward / speed),
                                             vec3_scale(forward_axis, normal / speed));
        const Vec3 f = vec3_sub(vec3_scale(lift_direction, pressure * k.lift),
                                vec3_scale(along, pressure * k.drag));
        force = vec3_add(force, f);
        if (p->kind == PANEL_WING) wing_force = vec3_add(wing_force, f);
        moment = vec3_add(moment, vec3_cross(p->position, f));
        // Nose-up axis of the panel: for a level wing this is body +y.
        const Vec3 pitch_axis = vec3_cross(forward_axis, p->up);
        double pitching = pressure * p->chord * p->section.pitching_moment;
        if (p->kind == PANEL_WING && KN.cm_stall != 0) {
            // Stalled: the centre of pressure moves aft of the quarter chord.
            const double normal_force = k.lift * forward / speed + k.drag * (-normal) / speed;
            pitching -= k.stalled * KN.cm_stall * pressure * p->chord * normal_force;
        }
        moment = vec3_add(moment, vec3_scale(pitch_axis, pitching));
    }
    if (KN.clb_planar != 0 && airspeed > 1) {
        // Flat wing in sideslip: the lift moves towards the windward tip by (0.75 c - 0.04 b) * beta.
        const double beta = air.y / airspeed;
        moment.x += KN.clb_planar * (0.75 * c->chord - 0.04 * c->span) * beta * wing_force.z;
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
