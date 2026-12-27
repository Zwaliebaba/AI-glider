#include "scene.h"

#include <algorithm>
#include <cmath>
#include <random>

namespace {

constexpr std::uint32_t kWhite = 0xFFF4F4F4, kOrange = 0xFF1E78F0, kDark = 0xFF3A3430;
constexpr std::uint32_t kGrey = 0xFF8C8C8C, kBrown = 0xFF2E4258, kRed = 0xFF2A2AD8;

void triangle(Mesh &mesh, Float3 a, Float3 b, Float3 c, std::uint32_t color) {
    const Float3 n = normalize(cross(b - a, c - a));
    for (const Float3 &p : {a, b, c}) mesh.push_back({p, n, color});
}

void quad(Mesh &mesh, Float3 a, Float3 b, Float3 c, Float3 d, std::uint32_t color) {
    triangle(mesh, a, b, c, color);
    triangle(mesh, a, c, d, color);
}

// A box between two rectangular ends; each end is a centre plus half-extents along u and v.
void beam(Mesh &mesh, Float3 a, Float3 b, Float3 ua, Float3 va, Float3 ub, Float3 vb,
          std::uint32_t color) {
    const Float3 p[4] = {a - ua - va, a + ua - va, a + ua + va, a - ua + va};
    const Float3 q[4] = {b - ub - vb, b + ub - vb, b + ub + vb, b - ub + vb};
    for (int i = 0; i < 4; ++i) {
        const int j = (i + 1) % 4;
        quad(mesh, p[i], p[j], q[j], q[i], color);
    }
    quad(mesh, p[0], p[1], p[2], p[3], color);
    quad(mesh, q[0], q[1], q[2], q[3], color);
}

void cone(Mesh &mesh, Float3 base, float radius, float height, int sides, std::uint32_t color) {
    const Float3 top = base + Float3{0, height, 0};
    for (int i = 0; i < sides; ++i) {
        const float a = 6.2831853f * static_cast<float>(i) / static_cast<float>(sides);
        const float b = 6.2831853f * static_cast<float>(i + 1) / static_cast<float>(sides);
        triangle(mesh, base + Float3{radius * std::cos(a), 0, radius * std::sin(a)}, top,
                 base + Float3{radius * std::cos(b), 0, radius * std::sin(b)}, color);
    }
}

std::uint32_t shade(std::uint32_t color, float factor) {
    std::uint32_t out = 0xFF000000u;
    for (int shift = 0; shift < 24; shift += 8) {
        const float value = static_cast<float>(color >> shift & 0xFFu) * factor;
        out |= static_cast<std::uint32_t>(std::min(255.0f, value)) << shift;
    }
    return out;
}

Float3 from_body(Vec3 p) {
    return {static_cast<float>(p.y), static_cast<float>(-p.z), static_cast<float>(p.x)};
}

Matrix identity() { return {{{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}}; }

}  // namespace

Float3 operator+(Float3 a, Float3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Float3 operator-(Float3 a, Float3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Float3 operator*(Float3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
float dot(Float3 a, Float3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Float3 cross(Float3 a, Float3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
Float3 normalize(Float3 a) {
    const float length = std::sqrt(dot(a, a));
    return length > 0 ? a * (1 / length) : a;
}

Float3 to_world(Vec3 p) {
    return {static_cast<float>(p.y), static_cast<float>(-p.z), static_cast<float>(p.x)};
}

Mesh make_ground() {
    constexpr float size = 3000;
    Mesh mesh;
    quad(mesh, {-size, 0, -size}, {-size, 0, size}, {size, 0, size}, {size, 0, -size}, 0xFFFFFFFF);
    return mesh;
}

// Trees stand at least 130 m away: they show distance and speed, and are never in the way.
Mesh make_scenery(bool clearing) {
    Mesh mesh;
    std::minstd_rand random(5);
    const auto uniform = [&random](float low, float high) {
        return low + (high - low) * static_cast<float>(random() % 10000) / 10000.0f;
    };
    for (int i = 0; i < 700; ++i) {
        const float angle = uniform(0, 6.2831853f);
        const float radius = 130 + 700 * uniform(0, 1) * uniform(0.2f, 1);
        const Float3 at{radius * std::cos(angle), 0, radius * std::sin(angle)};
        const float height = uniform(5, 13);
        const std::uint32_t green = shade(0xFF2F6B3A, uniform(0.6f, 1.15f));
        if (clearing && at.x > -190 && at.x < 190 && at.z > -130 && at.z < 230) continue;
        beam(mesh, at, at + Float3{0, height * 0.3f, 0}, {0.2f, 0, 0}, {0, 0, 0.2f}, {0.15f, 0, 0},
             {0, 0, 0.15f}, kBrown);
        cone(mesh, at + Float3{0, height * 0.2f, 0}, height * 0.26f, height * 0.55f, 9, green);
        cone(mesh, at + Float3{0, height * 0.45f, 0}, height * 0.19f, height * 0.55f, 9,
             shade(green, 1.15f));
    }
    // Pole for the windsock, east of the strip.
    beam(mesh, {12, 0, 25}, {12, 4, 25}, {0.04f, 0, 0}, {0, 0, 0.04f}, {0.03f, 0, 0}, {0, 0, 0.03f},
         kGrey);
    return mesh;
}

// The same shapes as the ones that the glider can hit.
Mesh make_obstacles(const std::vector<Obstacle> &obstacles) {
    constexpr std::uint32_t kLeaves = 0xFF3A7A4E, kBrick = 0xFF4A5A9C, kRoof = 0xFF3C3C48;
    constexpr int sides = 12, rings = 7;
    Mesh mesh;
    float tint = 0.8f;
    for (const Obstacle &o : obstacles) {
        const Float3 at{static_cast<float>(o.east), 0, static_cast<float>(o.north)};
        const float height = static_cast<float>(o.height), radius = static_cast<float>(o.radius);
        if (o.kind != Obstacle::Kind::Tree) {
            const bool house = o.kind == Obstacle::Kind::House;
            const Float3 across{radius, 0, 0}, along{0, 0, radius};
            beam(mesh, at, at + Float3{0, height * 0.97f, 0}, across, along, across, along, house ? kBrick : kGrey);
            beam(mesh, at + Float3{0, height * 0.97f, 0}, at + Float3{0, height, 0}, across, along, across, along, house ? kRoof : kRed);
            continue;
        }
        const float base = static_cast<float>(o.crown_base()), half = (height - base) / 2, trunk = static_cast<float>(Obstacle::kTrunk);
        beam(mesh, at, at + Float3{0, base + half, 0}, {trunk, 0, 0}, {0, 0, trunk}, {trunk, 0, 0}, {0, 0, trunk}, kBrown);
        const auto point = [&](int ring, int side) {
            const float up = 3.1415927f * static_cast<float>(ring) / rings, round = 6.2831853f * static_cast<float>(side) / sides;
            return at + Float3{radius * std::sin(up) * std::cos(round), base + half - half * std::cos(up), radius * std::sin(up) * std::sin(round)};
        };
        tint = tint > 1.1f ? 0.8f : tint + 0.07f;
        for (int i = 0; i < rings; ++i) {
            for (int j = 0; j < sides; ++j) quad(mesh, point(i, j), point(i + 1, j), point(i + 1, j + 1), point(i, j + 1), shade(kLeaves, tint));
        }
    }
    return mesh;
}

Mesh make_mission(const Mission &m) {
    constexpr std::uint32_t kBorder = 0xFF3C50E6, kHome = 0xFF78DC78;
    Mesh mesh;
    const auto place = [](GroundPoint p, float height) { return Float3{p.east, height, p.north}; };
    // A stripe on the ground that is seen from both sides of the border.
    const auto stripe = [&mesh](Float3 a, Float3 b, float half_width, std::uint32_t color) {
        const Float3 along = normalize(b - a);
        beam(mesh, a, b, cross({0, 1, 0}, along) * half_width, {0, 0.05f, 0}, cross({0, 1, 0}, along) * half_width,
             {0, 0.05f, 0}, color);
    };
    for (int i = 0; i < m.area_count; ++i) {
        const Float3 a = place(m.area[i], 0.1f), b = place(m.area[(i + 1) % m.area_count], 0.1f);
        stripe(a, b, 0.4f, kBorder);
        beam(mesh, a, a + Float3{0, 6, 0}, {0.15f, 0, 0}, {0, 0, 0.15f}, {0.15f, 0, 0}, {0, 0, 0.15f}, kBorder);
    }
    // Every waypoint is a diamond in the air above a thin pole.
    for (int i = 0; i < m.route_count; ++i) {
        const Float3 at = place(m.route[i].at, m.route[i].height + static_cast<float>(Flight::kLaunchHeight));
        beam(mesh, {at.x, 0, at.z}, at, {0.06f, 0, 0}, {0, 0, 0.06f}, {0.06f, 0, 0}, {0, 0, 0.06f}, kGrey);
        for (const float up : {1.0f, -1.0f}) {
            beam(mesh, at, at + Float3{0, 1.6f * up, 0}, {1.1f, 0, 0}, {0, 0, 1.1f}, {0.02f, 0, 0}, {0, 0, 0.02f}, kOrange);
        }
    }
    constexpr int parts = 40;
    const auto on_circle = [&](int i) {
        const float angle = 6.2831853f * static_cast<float>(i) / parts;
        return place(m.home.at, 0.1f) + Float3{HOME_RADIUS * std::sin(angle), 0, HOME_RADIUS * std::cos(angle)};
    };
    for (int i = 0; i < parts; i += 2) stripe(on_circle(i), on_circle(i + 1), 0.25f, kHome);
    return mesh;
}

// Points along +z from its mast.
Mesh make_windsock() {
    Mesh mesh;
    constexpr int rings = 5;
    for (int i = 0; i < rings; ++i) {
        const float a = static_cast<float>(i) / rings, b = static_cast<float>(i + 1) / rings;
        const float ra = 0.28f - 0.16f * a, rb = 0.28f - 0.16f * b;
        beam(mesh, {0, 0, 2 * a}, {0, 0, 2 * b}, {ra, 0, 0}, {0, ra, 0}, {rb, 0, 0}, {0, rb, 0},
             i % 2 ? kWhite : kRed);
    }
    return mesh;
}

GliderMeshes make_easystar(const Aircraft &aircraft) {
    GliderMeshes g;
    const AircraftConfig &c = aircraft.config;

    // The wing follows the panels of the flight model, so what you see is what flies.
    const float width = static_cast<float>(c.span / (2 * WING_PANELS_PER_HALF));
    for (int i = 0; i < 2 * WING_PANELS_PER_HALF; ++i) {
        const Panel &p = aircraft.panels[i];
        const Float3 up = from_body(p.up);
        const Float3 along = normalize(cross(up, {0, 0, 1})) * (width / 2);
        const Float3 quarter = from_body(p.position);
        const float chord = static_cast<float>(p.chord);
        const bool tip = i % WING_PANELS_PER_HALF >= WING_PANELS_PER_HALF - 2;
        const std::uint32_t top = tip ? kOrange : kWhite;
        const Float3 nose = quarter + Float3{0, 0, chord * 0.25f};
        const Float3 crest = quarter + up * (chord * 0.085f);
        const Float3 tail = quarter - Float3{0, 0, chord * 0.75f};
        const Float3 belly = quarter - up * (chord * 0.02f);
        const std::uint32_t bottom = tip ? kOrange : kDark;
        quad(g.body, nose - along, nose + along, crest + along, crest - along, top);
        quad(g.body, crest - along, crest + along, tail + along, tail - along, top);
        quad(g.body, nose - along, nose + along, belly + along, belly - along, bottom);
        quad(g.body, belly - along, belly + along, tail + along, tail - along, bottom);
    }

    const float arm = static_cast<float>(c.tail_arm);
    // Pod and boom.
    const float length = static_cast<float>(c.span / 0.8);
    beam(g.body, {0, -0.018f, 0.11f * length}, {0, -0.018f, -0.05f * length}, {0.014f, 0, 0}, {0, 0.014f, 0},
         {0.018f, 0, 0}, {0, 0.02f, 0}, kDark);
    beam(g.body, {0, -0.010f, -0.05f * length}, {0, 0, -arm - 0.02f}, {0.005f, 0, 0}, {0, 0.005f, 0},
         {0.003f, 0, 0}, {0, 0.003f, 0}, kGrey);

    // Tail surfaces: the front half is fixed, the rear half moves.
    const float tail_chord = static_cast<float>(std::sqrt(c.horizontal_tail_area / 4.0));
    const float tail_half = tail_chord * 2;
    const float fin_chord = static_cast<float>(std::sqrt(c.vertical_tail_area / 1.8));
    const float fin_height = fin_chord * 1.8f;
    const Float3 thin{0, 0.0015f, 0};
    beam(g.body, {0, 0, -arm + tail_chord * 0.25f}, {0, 0, -arm - tail_chord * 0.2f},
         {tail_half, 0, 0}, thin, {tail_half, 0, 0}, thin, kWhite);
    g.elevator_hinge = {0, 0, -arm - tail_chord * 0.2f};
    beam(g.elevator, {0, 0, 0}, {0, 0, -tail_chord * 0.55f}, {tail_half, 0, 0}, thin,
         {tail_half * 0.9f, 0, 0}, thin, kOrange);
    const Float3 fin{0, fin_height / 2, 0}, slim{0.0015f, 0, 0};
    beam(g.body, Float3{0, 0, -arm + fin_chord * 0.25f} + fin, Float3{0, 0, -arm - fin_chord * 0.2f} + fin,
         slim, fin * 0.8f, slim, fin, kWhite);
    g.rudder_hinge = {0, 0, -arm - fin_chord * 0.2f};
    beam(g.rudder, fin, Float3{0, 0, -fin_chord * 0.55f} + fin, slim, fin, slim, fin * 0.9f, kOrange);

    const float radius = static_cast<float>(c.propeller_diameter / 2);
    // The motor sits on top, behind the wing, so that the propeller clears the boom.
    const float top = radius + 0.02f, rear = -static_cast<float>(c.chord) * 0.8f;
    beam(g.body, {0, top, rear + 0.05f}, {0, top, rear}, {0.014f, 0, 0}, {0, 0.014f, 0},
         {0.014f, 0, 0}, {0, 0.014f, 0}, kDark);
    beam(g.body, {0, 0, rear + 0.03f}, {0, top, rear + 0.03f}, {0.006f, 0, 0}, {0, 0, 0.02f},
         {0.006f, 0, 0}, {0, 0, 0.02f}, kDark);
    g.propeller_hub = {0, top, rear - 0.006f};
    beam(g.propeller, {-radius, 0, 0}, {radius, 0, 0}, {0, 0.004f, 0.002f}, {0, 0, 0.001f},
         {0, 0.004f, -0.002f}, {0, 0, 0.001f}, kGrey);
    return g;
}

Matrix rotation_x(float a) {
    Matrix r = identity();
    r.m[1][1] = r.m[2][2] = std::cos(a);
    r.m[1][2] = std::sin(a);
    r.m[2][1] = -std::sin(a);
    return r;
}
Matrix rotation_y(float a) {
    Matrix r = identity();
    r.m[0][0] = r.m[2][2] = std::cos(a);
    r.m[2][0] = std::sin(a);
    r.m[0][2] = -std::sin(a);
    return r;
}
Matrix rotation_z(float a) {
    Matrix r = identity();
    r.m[0][0] = r.m[1][1] = std::cos(a);
    r.m[0][1] = std::sin(a);
    r.m[1][0] = -std::sin(a);
    return r;
}
Matrix translation(Float3 t) {
    Matrix r = identity();
    r.m[3][0] = t.x, r.m[3][1] = t.y, r.m[3][2] = t.z;
    return r;
}

Matrix multiply(const Matrix &a, const Matrix &b) {
    Matrix r{};
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            for (int k = 0; k < 4; ++k) r.m[i][j] += a.m[i][k] * b.m[k][j];
        }
    }
    return r;
}

Matrix body_to_world(const AircraftState &s) {
    const Float3 right = to_world(quat_rotate(s.attitude, vec3(0, 1, 0)));
    const Float3 up = to_world(quat_rotate(s.attitude, vec3(0, 0, -1)));
    const Float3 forward = to_world(quat_rotate(s.attitude, vec3(1, 0, 0)));
    const Float3 at = to_world(s.position);
    return {{{right.x, right.y, right.z, 0},
             {up.x, up.y, up.z, 0},
             {forward.x, forward.y, forward.z, 0},
             {at.x, at.y, at.z, 1}}};
}

Matrix view_projection(const Camera &c, float aspect) {
    const Matrix view = {{{c.right.x, c.up.x, c.forward.x, 0},
                          {c.right.y, c.up.y, c.forward.y, 0},
                          {c.right.z, c.up.z, c.forward.z, 0},
                          {-dot(c.right, c.eye), -dot(c.up, c.eye), -dot(c.forward, c.eye), 1}}};
    // Reversed depth: 1 at the near plane, 0 at infinity.
    constexpr float near_plane = 0.1f;
    const Matrix projection = {{{1 / (c.half_height * aspect), 0, 0, 0},
                                {0, 1 / c.half_height, 0, 0},
                                {0, 0, 0, 1},
                                {0, 0, near_plane, 0}}};
    return multiply(view, projection);
}

Camera CameraRig::update(const Flight &flight, View view, double seconds) {
    const AircraftState &s = flight.aircraft().state;
    const Float3 glider = to_world(s.position);
    const Float3 nose = to_world(quat_rotate(s.attitude, vec3(1, 0, 0)));
    const auto blend = [&](double time) {
        return fresh_ ? 1.0f : static_cast<float>(1 - std::exp(-seconds / time));
    };

    Float3 eye, target;
    float half_height;
    if (view == View::Pilot) {
        eye = {-0.5f, 1.7f, -2.5f};
        look_ = look_ + (glider - eye - look_) * blend(0.08);
        target = eye + look_;
        // Zooms in with distance, or the glider shrinks to a dot after 100 m.
        half_height = std::clamp(4.0f / std::sqrt(dot(look_, look_)), 0.05f, 0.55f);
    } else {
        const Float3 level = normalize({nose.x, 0, nose.z});
        chase_ = normalize(chase_ + (level - chase_) * blend(0.35));
        eye = glider - chase_ * 1.9f + Float3{0, 0.55f, 0};
        eye.y = std::max(eye.y, 0.3f);
        target = glider + chase_ * 1.5f;
        half_height = 0.55f;
    }
    fresh_ = false;

    Camera camera;
    camera.eye = eye;
    camera.forward = normalize(target - eye);
    camera.right = normalize(cross({0, 1, 0}, camera.forward));
    camera.up = cross(camera.forward, camera.right);
    camera.half_height = half_height;
    return camera;
}
