#include "flight/guidance.h"

static const float LOOK_AHEAD_S = 2.5f;  // aims at the point on the line this far ahead
static const float TURN_GAIN = 0.6f;     // rad/s of turn for each rad of wrong heading
static const float FASTER_IN_TURN = 1.15f;  // the autopilot flies faster while it banks
static const float REACHED = 8;          // m

static float length(GroundPoint a) { return sqrtf(a.north * a.north + a.east * a.east); }

static GroundPoint between(GroundPoint from, GroundPoint to) {
    const GroundPoint d = {to.north - from.north, to.east - from.east};
    return d;
}

static float dot(GroundPoint a, GroundPoint b) { return a.north * b.north + a.east * b.east; }

GroundPoint guide_position(const Estimator *e) {
    const GroundPoint at = {e->state.position.x, e->state.position.y};
    return at;
}

float guide_distance(GroundPoint from, GroundPoint to) { return length(between(from, to)); }

// How far a point lies on the inner side of border i.
static float inside_border(const Mission *m, int i, GroundPoint at) {
    const GroundPoint corner = m->area[i];
    const GroundPoint side = between(corner, m->area[(i + 1) % m->area_count]);
    const GroundPoint d = between(corner, at);
    return (side.north * d.east - side.east * d.north) / length(side);
}

float area_room(const Mission *m, GroundPoint at) {
    float room = INFINITY;
    for (int i = 0; i < m->area_count; ++i) room = fminf(room, inside_border(m, i, at));
    return room;
}

static bool waypoint_valid(const Mission *m, const Waypoint *w, float room, float min_height, float max_height) {
    // The room is the smallest of several, which hides a value that is not a number.
    if (!isfinite(w->at.north) || !isfinite(w->at.east)) return false;
    return area_room(m, w->at) >= room && w->height >= min_height && w->height <= max_height;
}

bool mission_valid(const Mission *m, float min_height, float max_height) {
    if (m->area_count < 3 || m->area_count > AREA_CORNERS) return false;
    if (m->route_count < 0 || m->route_count > ROUTE_POINTS) return false;
    for (int i = 0; i < m->area_count; ++i) {
        const int next = (i + 1) % m->area_count;
        if (!(guide_distance(m->area[i], m->area[next]) >= 1)) return false;
        for (int j = 0; j < m->area_count; ++j) {
            if (j != i && j != next && !(inside_border(m, i, m->area[j]) > 0)) return false;
        }
    }
    const GroundPoint start = {0, 0};
    if (!(area_room(m, start) > 0)) return false;
    for (int i = 0; i < m->route_count; ++i) {
        if (!waypoint_valid(m, &m->route[i], ROUTE_TO_BORDER, min_height, max_height)) return false;
    }
    return waypoint_valid(m, &m->home, HOME_RADIUS + ROUTE_TO_BORDER, min_height, max_height);
}

static float safe_airspeed(const Estimator *e) { return fmaxf(estimator_airspeed_now(e), 4); }

// Follows the flight step by step, wind included, for six seconds straight on or until a turn has
// brought the glider in the opposite direction. Returns the least room on the way.
static float room_ahead(const Mission *m, const Estimator *e, float bank, float roll_time) {
    const float dt = 0.25f;
    // Part of that is already there when it banks now.
    const float faster = fmaxf(FASTER_IN_TURN * sqrtf(cosf(limit(e->roll, -1, 1))), 1);
    const float airspeed = faster * safe_airspeed(e);
    const float roll_step = radians(20) / roll_time * dt;
    GroundPoint at = guide_position(e);
    float roll = limit(e->roll, -1, 1), heading = e->yaw, room = area_room(m, at);
    for (int i = 0; i < (bank == 0 ? 24 : 48) && fabsf(heading - e->yaw) < FLIGHT_PI; ++i) {
        roll += limit(bank - roll, -roll_step, roll_step);
        heading += FLIGHT_GRAVITY * tanf(roll) / airspeed * dt;
        at.north += (airspeed * cosf(heading) + e->state.wind_north) * dt;
        at.east += (airspeed * sinf(heading) + e->state.wind_east) * dt;
        room = fminf(room, area_room(m, at));
    }
    return room;
}

WayOut guide_way_out(const Mission *m, const Estimator *e, float bank, float roll_time) {
    const WayOut right = {room_ahead(m, e, bank, roll_time), bank};
    const WayOut left = {room_ahead(m, e, -bank, roll_time), -bank};
    WayOut best = right.room > left.room ? right : left;
    best.room = fmaxf(best.room, room_ahead(m, e, 0, roll_time));
    return best;
}

float guide_heading(const Estimator *e, float course) {
    const float side_wind = e->state.wind_east * cosf(course) - e->state.wind_north * sinf(course);
    return course - asinf(limit(side_wind / safe_airspeed(e), -0.9f, 0.9f));
}

// Points the nose so far into the wind that the glider moves along the course.
static float steer(const Estimator *e, float course, float turn_rate, float roll_time) {
    const float airspeed = safe_airspeed(e);
    // The present turn goes on until the glider has rolled, so aim from where that ends.
    const float turning = FLIGHT_GRAVITY * tanf(limit(e->roll, -1, 1)) / airspeed;
    float error = wrap_angle(guide_heading(e, course) - e->yaw - (turning - turn_rate) * roll_time);
    // Halfway around, noise could change the shortest side again and again. Keep turning.
    if (fabsf(error) > radians(150) && fabsf(e->roll) > radians(5) && error * e->roll < 0) error = -error;
    return atanf(airspeed * (TURN_GAIN * error + turn_rate) / FLIGHT_GRAVITY);
}

float guide_course(const Estimator *e, GroundPoint to) {
    const GroundPoint d = between(guide_position(e), to);
    return atan2f(d.east, d.north);
}

float guide_to(const Estimator *e, GroundPoint to, float roll_time) {
    return steer(e, guide_course(e, to), 0, roll_time);
}

GroundPoint guide_aim(const Estimator *e, GroundPoint from, GroundPoint to) {
    const GroundPoint leg = between(from, to);
    const float size = length(leg);
    if (size < 1) return to;
    const float flown = dot(between(from, guide_position(e)), leg) / size;
    const float aim = (flown + LOOK_AHEAD_S * safe_airspeed(e)) / size;
    const GroundPoint ahead = {from.north + aim * leg.north, from.east + aim * leg.east};
    return ahead;
}

float guide_circle(const Estimator *e, GroundPoint centre, float radius, float roll_time) {
    const GroundPoint d = between(centre, guide_position(e));
    const float outside = (length(d) - radius) / radius;
    // Far away it flies at the centre, close by along the circle.
    const float course = atan2f(d.east, d.north) + FLIGHT_PI / 2 + atanf(2 * outside);
    const GroundPoint ground = {e->state.velocity.x, e->state.velocity.y};
    const float turn_rate = fabsf(outside) < 0.5f ? length(ground) / radius : 0;
    return steer(e, course, turn_rate, roll_time);
}

bool guide_faces(const Estimator *e, GroundPoint to, float within) {
    return fabsf(wrap_angle(guide_course(e, to) - atan2f(e->state.velocity.y, e->state.velocity.x))) < within;
}

bool guide_leg_done(const Estimator *e, GroundPoint from, GroundPoint to) {
    const GroundPoint left = between(guide_position(e), to);
    return length(left) < REACHED || dot(left, between(from, to)) <= 0;
}
