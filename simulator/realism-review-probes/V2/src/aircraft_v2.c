// Verifier 2: copy of sim/src/aircraft.c (derivative and RK4 only) with a gust roll rate. The air turns about the
// body x axis at gust_roll, so each panel sees the body rate minus that. With gust_roll = 0 it is the original.
#include "sim/aircraft.h"
#include "aircraft_v2.h"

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

static Derivative derivative(const Aircraft *aircraft, const AircraftState *s,
                             const Controls *controls, Vec3 wind, double gust_roll) {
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
        const Vec3 local = vec3_add(air, vec3_cross(vec3(s->rates.x - gust_roll, s->rates.y, s->rates.z), p->position));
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
            const double downwash = 2 * wing_lift / (SIM_PI * c->span / c->chord);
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

void v2_aircraft_step(Aircraft *aircraft, const Controls *controls, Vec3 wind, double gust_roll, double dt) {
    // Classic fourth-order Runge-Kutta.
    const AircraftState start = aircraft->state;
    const Derivative k1 = derivative(aircraft, &start, controls, wind, gust_roll);
    const AircraftState s2 = advance(start, &k1, dt / 2);
    const Derivative k2 = derivative(aircraft, &s2, controls, wind, gust_roll);
    const AircraftState s3 = advance(start, &k2, dt / 2);
    const Derivative k3 = derivative(aircraft, &s3, controls, wind, gust_roll);
    const AircraftState s4 = advance(start, &k3, dt);
    const Derivative k4 = derivative(aircraft, &s4, controls, wind, gust_roll);

    AircraftState next = advance(start, &k1, dt / 6);
    next = advance(next, &k2, dt / 3);
    next = advance(next, &k3, dt / 3);
    next = advance(next, &k4, dt / 6);
    next.attitude = quat_normalize(next.attitude);

    const double airspeed = vec3_norm(vec3_sub(start.velocity, wind));
    next.energy_used += aircraft_power(&aircraft->config, controls->throttle, airspeed) * dt;
    aircraft->state = next;
}
