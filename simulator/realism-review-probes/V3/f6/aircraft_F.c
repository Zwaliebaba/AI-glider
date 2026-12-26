#include "sim/aircraft.h"

#include <string.h>

#include "extras_F.h"

ModelExtras model_extras_default(void) {
    const ModelExtras x = {.wing_zero_lift = -4 * SIM_PI / 180, .oswald = 0.85, .wing_cm = -0.08,
                           .wing_slope_factor = 1, .htail_slope_factor = 1, .vtail_slope_factor = 1,
                           .downwash_factor = 1, .tail_max_lift = 0.8, .tail_cd0 = 0.025,
                           .re_exponent = 0.5, .stall_blend = 3 * SIM_PI / 180, .plate_cap = 0.8,
                           .plate_gain = 1.1};
    return x;
}
ModelExtras g_extras = {.wing_zero_lift = -4 * SIM_PI / 180, .oswald = 0.85, .wing_cm = -0.08,
                        .wing_slope_factor = 1, .htail_slope_factor = 1, .vtail_slope_factor = 1,
                        .downwash_factor = 1, .tail_max_lift = 0.8, .tail_cd0 = 0.025,
                        .re_exponent = 0.5, .stall_blend = 3 * SIM_PI / 180, .plate_cap = 0.8,
                           .plate_gain = 1.1};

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
                        double incidence, double slope_factor) {
    const Panel panel = {
        .kind = kind,
        .position = position,
        .up = up,
        .area = area,
        .chord = sqrt(area / aspect_ratio),
        .incidence = incidence,
        .section = {.lift_slope = finite_lift_slope(aspect_ratio) * slope_factor,
                    .max_lift = g_extras.tail_max_lift,
                    .profile_drag = g_extras.tail_cd0,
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
        .lift_slope = finite_lift_slope(aspect_ratio) * g_extras.wing_slope_factor,
        .zero_lift_angle = g_extras.wing_zero_lift,
        .max_lift = c->max_lift,
        .profile_drag = c->wing_profile_drag,
        .induced_factor = 1 / (SIM_PI * aspect_ratio * g_extras.oswald),
        .pitching_moment = g_extras.wing_cm,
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
                         vec3(0, 0, -1), c->tail_incidence, g_extras.htail_slope_factor);
    *next = tail_panel(PANEL_RUDDER, c->vertical_tail_area, 1.8, vec3(-c->tail_arm, 0, -0.05),
                       vec3(0, 1, 0), 0, g_extras.vtail_slope_factor);
}

// Linear lift up to max_lift, blending into flat-plate behaviour past the stall.
static Coefficients coefficients(const Section *s, double alpha, double reynolds) {
    const double linear = s->lift_slope * (alpha - s->zero_lift_angle);
    const double plate = clamp(g_extras.plate_gain * sin(2 * alpha), -g_extras.plate_cap, g_extras.plate_cap);
    const double excess = (fabs(linear) - s->max_lift) / (s->lift_slope * g_extras.stall_blend);
    const double stalled = clamp(excess, 0.0, 1.0);
    const double attached = clamp(linear, -s->max_lift, s->max_lift);
    const double sine = sin(alpha);

    Coefficients k;
    k.lift = (1 - stalled) * attached + stalled * plate;
    const double re_ratio = 50e3 / fmax(reynolds, 10e3);
    k.drag = s->profile_drag * (g_extras.re_exponent == 0.5 ? sqrt(re_ratio) : pow(re_ratio, g_extras.re_exponent)) +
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
            const double downwash = g_extras.downwash_factor * (2 * wing_lift / (SIM_PI * c->span / c->chord));
            alpha -= downwash + c->control_effectiveness * elevator;
        } else if (p->kind == PANEL_RUDDER) {
            // Right rudder pushes the tail left, against the panel's "up" direction.
            alpha -= c->control_effectiveness * rudder;
        }

        const double reynolds = SIM_AIR_DENSITY * speed * p->chord / SIM_AIR_VISCOSITY;
        const Coefficients k = coefficients(&p->section, alpha, reynolds);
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

void aircraft_derivative_F(const Aircraft *aircraft, const AircraftState *s, const Controls *controls,
                           Vec3 wind, double out[6]) {
    const Derivative d = derivative(aircraft, s, controls, wind);
    out[0] = d.acceleration.x, out[1] = d.acceleration.y, out[2] = d.acceleration.z;
    out[3] = d.angular_acceleration.x, out[4] = d.angular_acceleration.y, out[5] = d.angular_acceleration.z;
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
