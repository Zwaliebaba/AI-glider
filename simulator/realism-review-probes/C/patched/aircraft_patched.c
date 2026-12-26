#include "sim/aircraft.h"
#include "wind_field.h"  // PATCH C

int sim_patch_ground_effect = 0;        // PATCH C
double sim_patch_wing_above_cg = 0.0;   // PATCH C

#include <string.h>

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
}

// Linear lift up to max_lift, blending into flat-plate behaviour past the stall.
static Coefficients coefficients(const Section *s, double alpha, double reynolds) {
    const double linear = s->lift_slope * (alpha - s->zero_lift_angle);
    const double plate = clamp(1.1 * sin(2 * alpha), -0.8, 0.8);
    const double excess = (fabs(linear) - s->max_lift) / (s->lift_slope * deg_to_rad(3));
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
                             const Controls *controls, const WindField *field) {
    const Vec3 wind = field->wind;  // PATCH C
    // PATCH C: air seen by the tail panels, and the rotation of the air seen by the wing.
    const Vec3 air_tail = quat_unrotate(s->attitude, vec3_sub(s->velocity, field->wind_tail));
    const Vec3 wing_rates = vec3_sub(s->rates, field->gust_rates);
    double ground_factor = 1.0;
    if (sim_patch_ground_effect) {
        const double h = fmax(0.0, -s->position.z + sim_patch_wing_above_cg) / aircraft->config.span;
        ground_factor = (16 * h) * (16 * h) / (1 + (16 * h) * (16 * h));
    }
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
        // PATCH C: wing panels see the roll gust, tail panels see the delayed gust.
        const Vec3 local = p->kind == PANEL_WING
                               ? vec3_add(air, vec3_cross(wing_rates, p->position))
                               : vec3_add(air_tail, vec3_cross(s->rates, p->position));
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
            // PATCH C: near the ground the image of the wing's vortices takes part of the downwash away.
            const double downwash = ground_factor * 2 * wing_lift / (SIM_PI * c->span / c->chord);
            alpha -= downwash + c->control_effectiveness * elevator;
        } else if (p->kind == PANEL_RUDDER) {
            // Right rudder pushes the tail left, against the panel's "up" direction.
            alpha -= c->control_effectiveness * rudder;
        }

        const double reynolds = SIM_AIR_DENSITY * speed * p->chord / SIM_AIR_VISCOSITY;
        Coefficients k = coefficients(&p->section, alpha, reynolds);
        // PATCH C: ground effect. The induced angle shrinks by ground_factor, so the lift slope
        // 2 pi / (1 + 2/AR) becomes 2 pi / (1 + 2 ground_factor / AR) (attached flow only), and the
        // induced drag shrinks by the same factor.
        if (p->kind == PANEL_WING && sim_patch_ground_effect) {
            const double aspect = c->span / c->chord;
            const double more = (1 + 2 / aspect) / (1 + 2 * ground_factor / aspect);
            if (fabs(k.lift) * more < p->section.max_lift) {
                const double induced_before = p->section.induced_factor * k.lift * k.lift;
                k.lift *= more;
                k.drag += ground_factor * p->section.induced_factor * k.lift * k.lift - induced_before;
            } else {
                k.drag -= (1 - ground_factor) * p->section.induced_factor * k.lift * k.lift;
            }
        }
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
    // PATCH C: the original entry point, a uniform wind.
    const WindField field = {wind, wind, vec3(0, 0, 0)};
    aircraft_step_field(aircraft, controls, &field, dt);
}

void aircraft_step_field(Aircraft *aircraft, const Controls *controls, const WindField *field,
                         double dt) {
    const Vec3 wind = field->wind;
    // Classic fourth-order Runge-Kutta.
    const AircraftState start = aircraft->state;
    const Derivative k1 = derivative(aircraft, &start, controls, field);
    const AircraftState s2 = advance(start, &k1, dt / 2);
    const Derivative k2 = derivative(aircraft, &s2, controls, field);
    const AircraftState s3 = advance(start, &k2, dt / 2);
    const Derivative k3 = derivative(aircraft, &s3, controls, field);
    const AircraftState s4 = advance(start, &k3, dt);
    const Derivative k4 = derivative(aircraft, &s4, controls, field);

    AircraftState next = advance(start, &k1, dt / 6);
    next = advance(next, &k2, dt / 3);
    next = advance(next, &k3, dt / 3);
    next = advance(next, &k4, dt / 6);
    next.attitude = quat_normalize(next.attitude);

    const double airspeed = vec3_norm(vec3_sub(start.velocity, wind));
    next.energy_used += aircraft_power(&aircraft->config, controls->throttle, airspeed) * dt;
    aircraft->state = next;
}
