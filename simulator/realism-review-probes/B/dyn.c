// Probe library for specialist B: exposes the right-hand side of the flight model.
// It compiles the repository's own aircraft.c by inclusion (MODEL_SRC), so derivative()
// is the reviewed code, unmodified. Build:
//   gcc -std=c17 -O2 -fPIC -shared -I/work/AI-glider/sim/include dyn.c -lm -o libdyn.so
#ifndef MODEL_SRC
#define MODEL_SRC "/work/AI-glider/sim/src/aircraft.c"
#endif
#include MODEL_SRC

static Aircraft g_ac;

// cfg: 25 doubles in the order of AircraftConfig (all members are doubles).
void b_default_config(int which, double *cfg) {
    AircraftConfig c = which == 0 ? aircraft_50cm_config() : aircraft_easystar_config();
    _Static_assert(sizeof(AircraftConfig) == 25 * sizeof(double), "config layout");
    memcpy(cfg, &c, sizeof c);
}

void b_init(const double *cfg) {
    AircraftConfig c;
    memcpy(&c, cfg, sizeof c);
    aircraft_init(&g_ac, &c);
}

// Optional overrides of the panels after b_init: section parameters of the wing, tail, fin.
// what: 0 lift_slope, 1 zero_lift, 2 max_lift, 3 profile_drag, 4 induced, 5 cm, 6 area, 7 pos.x, 8 pos.z
void b_panel_set(int first, int last, int what, double value) {
    for (int i = first; i <= last; ++i) {
        Panel *p = &g_ac.panels[i];
        switch (what) {
            case 0: p->section.lift_slope = value; break;
            case 1: p->section.zero_lift_angle = value; break;
            case 2: p->section.max_lift = value; break;
            case 3: p->section.profile_drag = value; break;
            case 4: p->section.induced_factor = value; break;
            case 5: p->section.pitching_moment = value; break;
            case 6: p->area = value; break;
            case 7: p->position.x = value; break;
            case 8: p->position.z = value; break;
        }
    }
}
void b_panel_get(int i, double *out) {  // pos(3), up(3), area, chord, incidence, section(6)
    const Panel *p = &g_ac.panels[i];
    out[0] = p->position.x; out[1] = p->position.y; out[2] = p->position.z;
    out[3] = p->up.x; out[4] = p->up.y; out[5] = p->up.z;
    out[6] = p->area; out[7] = p->chord; out[8] = p->incidence;
    out[9] = p->section.lift_slope; out[10] = p->section.zero_lift_angle; out[11] = p->section.max_lift;
    out[12] = p->section.profile_drag; out[13] = p->section.induced_factor; out[14] = p->section.pitching_moment;
}

// x = (u, v, w, p, q, r, phi, theta): body-axis velocity relative to the air mass (calm air),
// body rates, Euler roll and pitch. ctrl = (elevator, rudder, throttle, aileron) in rad, 0..1.
// xdot: the same eight; fm (optional, may be NULL): body-axis specific force incl. gravity (3) and angular acc (3)
void b_rhs(const double *x, const double *ctrl, double *xdot) {
    AircraftState s;
    memset(&s, 0, sizeof s);
    const Vec3 vb = vec3(x[0], x[1], x[2]);
    s.rates = vec3(x[3], x[4], x[5]);
    s.attitude = quat_from_euler(x[6], x[7], 0);
    s.velocity = quat_rotate(s.attitude, vb);
    Controls c = {.elevator = ctrl[0], .rudder = ctrl[1], .throttle = ctrl[2], .aileron = ctrl[3]};
    const Derivative d = derivative(&g_ac, &s, &c, vec3(0, 0, 0));
    const Vec3 ab = quat_unrotate(s.attitude, d.acceleration);
    const Vec3 vdot = vec3_sub(ab, vec3_cross(s.rates, vb));
    xdot[0] = vdot.x; xdot[1] = vdot.y; xdot[2] = vdot.z;
    xdot[3] = d.angular_acceleration.x; xdot[4] = d.angular_acceleration.y; xdot[5] = d.angular_acceleration.z;
    const double p = x[3], q = x[4], r = x[5], phi = x[6], th = x[7];
    xdot[6] = p + (q * sin(phi) + r * cos(phi)) * tan(th);
    xdot[7] = q * cos(phi) - r * sin(phi);
}

// Full-state access for time simulation with the model's own RK4.
// st = pos(3), vel(3) earth, quat(w,x,y,z), rates(3), energy
void b_set_state(const double *st) {
    AircraftState *s = &g_ac.state;
    s->position = vec3(st[0], st[1], st[2]);
    s->velocity = vec3(st[3], st[4], st[5]);
    s->attitude.w = st[6]; s->attitude.x = st[7]; s->attitude.y = st[8]; s->attitude.z = st[9];
    s->rates = vec3(st[10], st[11], st[12]);
    s->energy_used = st[13];
}
void b_set_state_euler(double speed_u, double v, double w, double p, double q, double r,
                       double phi, double theta, double psi, double height) {
    AircraftState *s = &g_ac.state;
    memset(s, 0, sizeof *s);
    s->attitude = quat_from_euler(phi, theta, psi);
    s->velocity = quat_rotate(s->attitude, vec3(speed_u, v, w));
    s->rates = vec3(p, q, r);
    s->position = vec3(0, 0, -height);
}
// out = pos(3), vel earth(3), body vel(3), rates(3), roll, pitch, yaw, energy  (16)
void b_get_state(double *out) {
    const AircraftState *s = &g_ac.state;
    const Vec3 vb = quat_unrotate(s->attitude, s->velocity);
    out[0] = s->position.x; out[1] = s->position.y; out[2] = s->position.z;
    out[3] = s->velocity.x; out[4] = s->velocity.y; out[5] = s->velocity.z;
    out[6] = vb.x; out[7] = vb.y; out[8] = vb.z;
    out[9] = s->rates.x; out[10] = s->rates.y; out[11] = s->rates.z;
    out[12] = quat_roll(s->attitude); out[13] = quat_pitch(s->attitude); out[14] = quat_yaw(s->attitude);
    out[15] = s->energy_used;
}
void b_step(const double *ctrl, const double *wind, double dt, int n) {
    Controls c = {.elevator = ctrl[0], .rudder = ctrl[1], .throttle = ctrl[2], .aileron = ctrl[3]};
    const Vec3 w = vec3(wind[0], wind[1], wind[2]);
    for (int i = 0; i < n; ++i) aircraft_step(&g_ac, &c, w, dt);
}
double b_power(double throttle, double airspeed) { return aircraft_power(&g_ac.config, throttle, airspeed); }
