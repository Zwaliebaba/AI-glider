// The Volantex Ranger 600 as it looks, at its real size: 600 mm span and 520 mm long.
//
// Only those two and the 65 mm propeller are published. All other sizes were fitted to a
// photograph of the aircraft, so expect a few millimetres of error until one is measured.
#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <string_view>

#include "scene.h"

namespace {

constexpr std::uint32_t kFoam = 0xFFDADADA, kStripe = 0xFF2E26DC, kBlack = 0xFF2A2624, kGlass = 0xFF1C1816;
constexpr std::uint32_t kSeam = 0xFF9A9A9A, kPropeller = 0xFF3A3632;
constexpr float kPi = 3.14159265f;
constexpr float kDecal = 0.0004f;  // m, how far paint lies above the foam

// Everything below is in metres. z is measured from the leading edge of the wing at the root,
// and this is where that edge lies in front of the centre of gravity.
constexpr float kLeadingEdge = 0.0275f;

constexpr float kHalfSpan = 0.300f, kRootChord = 0.086f, kTipChord = 0.060f;
constexpr float kTailHeight = 0.003f, kTailHalfSpan = 0.126f, kTailRootChord = 0.060f;
constexpr float kTailTrailingEdge = -0.380f, kElevatorChord = 0.020f;
constexpr float kFinHeight = 0.078f, kFinRootChord = 0.072f, kFinTipChord = 0.044f;
constexpr float kFinTrailingEdge = -0.376f, kRudderChord = 0.018f;
constexpr float kRake = 0.21f;  // rad, how far the rudder hinge leans back

float mix(float a, float b, float t) { return a + (b - a) * t; }

// Covers shape(u, v), for u and v from 0 to 1, with triangles that are lit as a smooth surface.
template <class Shape>
void surface(Mesh &mesh, const Shape &shape, int columns, int rows, std::uint32_t color) {
    const auto vertex = [&](int i, int j) {
        const float u = static_cast<float>(i) / static_cast<float>(columns);
        const float v = static_cast<float>(j) / static_cast<float>(rows);
        constexpr float step = 0.004f;
        // Where an edge shrinks to a point, the normal comes from just beside it.
        const float a = std::clamp(u, step, 1 - step), b = std::clamp(v, step, 1 - step);
        const Float3 normal = cross(shape(a + step, b) - shape(a - step, b), shape(a, b + step) - shape(a, b - step));
        return Vertex{shape(u, v), normalize(normal), color};
    };
    for (int i = 0; i < columns; ++i) {
        for (int j = 0; j < rows; ++j) {
            const Vertex p = vertex(i, j), q = vertex(i + 1, j), r = vertex(i + 1, j + 1), s = vertex(i, j + 1);
            mesh.insert(mesh.end(), {p, q, r, p, r, s});
        }
    }
}

// A round body is a row of cross-sections, from front to back.
struct Section {
    float z, top, bottom, half_width;
};

template <std::size_t N>
Section section_at(const std::array<Section, N> &body, float z) {
    std::size_t i = 0;
    while (i + 2 < N && z < body[i + 1].z) ++i;
    const Section &a = body[i], &b = body[i + 1];
    const Section &before = body[i > 0 ? i - 1 : 0], &after = body[std::min(i + 2, N - 1)];
    const float length = b.z - a.z, t = std::clamp((z - a.z) / length, 0.0f, 1.0f);
    // A cubic through the sections, with the slope at each one taken from its neighbours.
    const auto curve = [&](float Section::*field) {
        const float slope_a = (b.*field - before.*field) / (b.z - before.z) * length;
        const float slope_b = (after.*field - a.*field) / (after.z - a.z) * length;
        const float t2 = t * t, t3 = t2 * t;
        return (2 * t3 - 3 * t2 + 1) * a.*field + (t3 - 2 * t2 + t) * slope_a + (3 * t2 - 2 * t3) * b.*field + (t3 - t2) * slope_b;
    };
    return {z, curve(&Section::top), curve(&Section::bottom), curve(&Section::half_width)};
}

constexpr std::array<Section, 13> kFuselage = {{{0.1400f, -0.0130f, -0.0170f, 0.0020f},
                                                {0.1370f, -0.0085f, -0.0230f, 0.0080f},
                                                {0.1280f, -0.0045f, -0.0275f, 0.0125f},
                                                {0.1100f, 0.0030f, -0.0310f, 0.0165f},
                                                {0.0800f, 0.0140f, -0.0330f, 0.0190f},
                                                {0.0500f, 0.0220f, -0.0340f, 0.0200f},
                                                {0.0150f, 0.0270f, -0.0335f, 0.0200f},
                                                {-0.0300f, 0.0270f, -0.0310f, 0.0185f},
                                                {-0.0700f, 0.0170f, -0.0270f, 0.0150f},
                                                {-0.1050f, 0.0000f, -0.0255f, 0.0115f},
                                                {-0.1400f, -0.0050f, -0.0245f, 0.0095f},
                                                {-0.2600f, 0.0020f, -0.0155f, 0.0075f},
                                                {-0.3780f, 0.0065f, -0.0040f, 0.0030f}}};

// The motor lies in a hump on the back, high enough for the propeller to clear the boom.
constexpr std::array<Section, 6> kMotorHump = {{{0.0350f, 0.0180f, -0.0040f, 0.0060f},
                                                {0.0000f, 0.0300f, 0.0020f, 0.0130f},
                                                {-0.0500f, 0.0410f, 0.0080f, 0.0150f},
                                                {-0.0950f, 0.0450f, 0.0150f, 0.0145f},
                                                {-0.1200f, 0.0435f, 0.0185f, 0.0120f},
                                                {-0.1260f, 0.0370f, 0.0250f, 0.0050f}}};
constexpr float kShaftHeight = 0.031f, kPropellerPlane = -0.131f, kPropellerRadius = 0.0325f;

// Angle 0 is the top, positive to the right.
template <std::size_t N>
Float3 on_body(const std::array<Section, N> &body, float z, float angle, float lift = 0) {
    const Section s = section_at(body, z);
    // Between an ellipse and a rounded box.
    const auto fuller = [](float value) { return std::copysign(std::pow(std::fabs(value), 0.85f), value); };
    const Float3 out{fuller(std::sin(angle)), fuller(std::cos(angle)), 0};
    return {out.x * (s.half_width + lift), (s.top + s.bottom) / 2 + out.y * ((s.top - s.bottom) / 2 + lift), z + kLeadingEdge};
}

template <std::size_t N>
void add_body(Mesh &mesh, const std::array<Section, N> &body) {
    const auto shape = [&](float u, float v) { return on_body(body, mix(body.front().z, body.back().z, u * u * (2 - u)), 2 * kPi * v); };
    surface(mesh, shape, 72, 28, kFoam);
    // Close the blunt end.
    const Section end = body.back();
    const Float3 middle{0, (end.top + end.bottom) / 2, end.z + kLeadingEdge};
    surface(mesh, [&](float u, float v) { return middle + (on_body(body, end.z, 2 * kPi * v) - middle) * u; }, 1, 28, kFoam);
}

// Half a wing, from root (0) to tip (1), and along the chord from nose (0) to tail (1).
struct Wing {
    float half_span, root_chord, tip_chord;
    float root_z, sweep;  // leading edge at the root, and how far it moves back towards the tip
    float round_tip;      // part of the half span over which the leading edge curves back
    float height, rise;   // at the root, and extra at the tip
    float thickness;      // share of the chord
};

constexpr Wing kWing = {kHalfSpan, kRootChord, kTipChord, 0, 0.010f, 0.16f, 0.002f, 0.010f, 0.085f};
constexpr Wing kTail = {kTailHalfSpan, kTailRootChord, 0.048f, kTailTrailingEdge + kTailRootChord, 0.012f, 0.30f, kTailHeight, 0, 0.055f};

struct Chord {
    float front, length;
};

Chord chord_at(const Wing &w, float along) {
    const float front = w.root_z - w.sweep * along;
    float length = mix(w.root_chord, w.tip_chord, along);
    // The tip is a quarter of an ellipse: the leading edge curves back to the trailing edge.
    const float into = std::max(0.0f, (along - (1 - w.round_tip)) / w.round_tip);
    const float cut = length * 0.72f * (1 - std::sqrt(std::max(0.0f, 1 - into * into)));
    length -= cut;
    return {front - cut, length};
}

// side: 1 is right, -1 is left. upper: 1 is the top of the wing, -1 the bottom.
Float3 on_wing(const Wing &w, float side, float along, float chordwise, float upper, float lift = 0) {
    const Chord c = chord_at(w, along);
    const float x = std::clamp(chordwise, 0.0f, 1.0f);
    // The NACA four-digit thickness, with more of it above the chord line than below.
    const float half = 5 * w.thickness * (0.2969f * std::sqrt(x) - 0.126f * x - 0.3516f * x * x + 0.2843f * x * x * x - 0.1036f * x * x * x * x);
    const float bulge = half * c.length * (upper > 0 ? 1.35f : 0.65f);
    return {side * w.half_span * along, w.height + w.rise * along * along + upper * (bulge + lift), c.front - c.length * x + kLeadingEdge};
}

void add_wing(Mesh &mesh, const Wing &w, float last_chordwise) {
    for (const float side : {1.0f, -1.0f}) {
        for (const float upper : {1.0f, -1.0f}) {
            // Finer towards the tip and the nose, where the shape curves most.
            surface(mesh, [&](float u, float v) { return on_wing(w, side, 1 - (1 - u) * (1 - u), v * v * last_chordwise, upper); }, 30, 12, kFoam);
        }
        surface(mesh, [&](float u, float v) { return on_wing(w, side, 1, u * last_chordwise, mix(-1, 1, v)); }, 12, 1, kFoam);
    }
}

// Paint on top of a wing, between two places along the span and two along the chord. The outer
// end is slanted when it starts and ends elsewhere at the back.
void stripe(Mesh &mesh, const Wing &w, float side, float from, float to, float front, float back, std::uint32_t color, float slant = 0) {
    surface(mesh, [&](float u, float v) { return on_wing(w, side, mix(from, to - slant * v, u), mix(front, back, v), 1, kDecal); }, 16, 6, color);
}

// Letters of five by seven dots, one byte per row.
struct Glyph {
    char letter;
    std::array<std::uint8_t, 7> rows;
};
constexpr Glyph kGlyphs[] = {{'R', {0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11}}, {'A', {0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11}},
                             {'N', {0x11, 0x19, 0x19, 0x15, 0x13, 0x13, 0x11}}, {'G', {0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0E}},
                             {'E', {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F}}, {'6', {0x0E, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x0E}},
                             {'0', {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}}};

// Writes on a surface: place(u, v) with u from 0 to 1 along the line and v from top to bottom.
template <class Place>
void write(Mesh &mesh, std::string_view text, const Place &place, std::uint32_t color) {
    const float width = static_cast<float>(text.size()) * 6 - 1;
    for (std::size_t i = 0; i < text.size(); ++i) {
        const auto *glyph = std::find_if(std::begin(kGlyphs), std::end(kGlyphs), [&](const Glyph &g) { return g.letter == text[i]; });
        if (glyph == std::end(kGlyphs)) continue;
        for (int row = 0; row < 7; ++row) {
            for (int column = 0; column < 5; ++column) {
                if ((glyph->rows[static_cast<std::size_t>(row)] >> (4 - column) & 1) == 0) continue;
                const float x = static_cast<float>(i) * 6 + static_cast<float>(column), y = static_cast<float>(row);
                surface(mesh, [&](float u, float v) { return place((x + u) / width, (y + v) / 7); }, 1, 1, color);
            }
        }
    }
}

// The fin in the plane of symmetry; up runs from 0 at the boom to 1 at the top.
Float3 on_fin(float side, float up, float chordwise, float lift = 0) {
    const float height = kTailHeight + (kFinHeight - kTailHeight) * up;
    const float back = kFinTrailingEdge - std::tan(kRake) * height;
    // Curves into the boom at the bottom and is rounded at the top.
    const float foot = 0.018f * (1 - up) * (1 - up) * (1 - up);
    const float top = std::max(0.0f, (up - 0.8f) / 0.2f);
    const float chord = mix(kFinRootChord, kFinTipChord, up) + foot - 0.020f * (1 - std::sqrt(std::max(0.0f, 1 - top * top)));
    const float fixed = chord - kRudderChord;
    const float half = 0.0032f * std::sqrt(std::max(0.0f, chordwise)) * mix(1, 0.75f, chordwise);
    return {side * (half + lift), height, back + kRudderChord + fixed * (1 - chordwise) + kLeadingEdge};
}

void add_fuselage(Mesh &mesh) {
    add_body(mesh, kFuselage);
    add_body(mesh, kMotorHump);

    // The canopy: pointed in front, and cut off at a slant behind.
    const auto canopy = [](float u, float v) {
        const float across = 2 * v - 1;
        const float width = 1.28f * std::pow(std::sin(kPi / 2 * std::min(1.0f, u * 1.25f)), 0.6f);
        const float rear = 0.012f + 0.022f * across * across;
        return on_body(kFuselage, mix(0.121f, rear, u), width * across, 0.0008f);
    };
    surface(mesh, canopy, 36, 20, kGlass);
    // The lens in the nose, the cooling hole in the hump.
    surface(mesh, [](float u, float v) {
        const float angle = 2 * kPi * v;
        return Float3{0.0050f * u * std::cos(angle), -0.0165f + 0.0050f * u * std::sin(angle), 0.1408f - 0.0010f * u + kLeadingEdge};
    }, 2, 16, kBlack);
    surface(mesh, [](float u, float v) {
        const float angle = 2 * kPi * v;
        return on_body(kMotorHump, -0.060f + 0.010f * u * std::cos(angle), 0.24f * u * std::sin(angle), kDecal);
    }, 3, 16, kBlack);

    for (const float side : {1.0f, -1.0f}) {
        for (const float angle : {2.02f, 2.20f}) {
            surface(mesh, [&](float u, float v) { return on_body(kFuselage, mix(0.055f, -0.055f, u), side * (angle + 0.09f * v), kDecal); }, 16, 1, kStripe);
        }
        surface(mesh, [&](float u, float v) { return on_body(kFuselage, mix(-0.130f, -0.200f, u), side * (1.75f + 0.25f * v), kDecal); }, 8, 1, kBlack);
        // Reads from left to right on both sides.
        write(mesh, "RANGER 600", [&](float u, float v) {
            return on_body(kFuselage, side > 0 ? mix(0.045f, 0.095f, u) : mix(0.095f, 0.045f, u), side * mix(1.52f, 1.80f, v), kDecal);
        }, kBlack);
    }
}

void add_wing_paint(Mesh &mesh) {
    // Different on both sides, as on the real one, which also shows which wing is which.
    constexpr float right = 1, left = -1, front = 0.09f, back = 0.36f;
    stripe(mesh, kWing, right, 0.085f, 0.40f, front, back, kStripe);
    stripe(mesh, kWing, right, 0.42f, 0.61f, front, back - 0.03f, kBlack);
    stripe(mesh, kWing, right, 0.63f, 0.73f, front, back - 0.07f, kBlack);
    stripe(mesh, kWing, right, 0.75f, 0.84f, front, back - 0.11f, kBlack, 0.05f);
    stripe(mesh, kWing, left, 0.085f, 0.46f, front, back, kStripe);
    stripe(mesh, kWing, left, 0.48f, 0.88f, front, back - 0.05f, kStripe, 0.04f);
    for (const float side : {right, left}) {
        // The red corner between stripe and fuselage.
        surface(mesh, [&](float u, float v) { return on_wing(kWing, side, mix(0.055f, mix(0.19f, 0.06f, v), u), mix(0.40f, 0.86f, v), 1, kDecal); }, 8, 8, kStripe);
        // The seams around the ailerons.
        stripe(mesh, kWing, side, 0.45f, 0.86f, 0.735f, 0.750f, kSeam);
        stripe(mesh, kWing, side, 0.447f, 0.451f, 0.735f, 1, kSeam);
        stripe(mesh, kWing, side, 0.859f, 0.863f, 0.735f, 1, kSeam);
    }
    // Read from behind, as the chase camera sees it.
    write(mesh, "RANGER 600", [](float u, float v) { return on_wing(kWing, -1, mix(0.70f, 0.30f, u), mix(0.43f, 0.66f, v), 1, kDecal); }, kBlack);
}

void add_tail(GliderMeshes &g) {
    // The elevator is as deep everywhere, so its hinge runs straight across.
    const float hinge_z = kTailTrailingEdge + kElevatorChord;
    const auto fixed_part = [&](float side, float along, float v, float upper, float lift) {
        const Chord c = chord_at(kTail, along);
        const float share = std::max(0.02f, (c.front - hinge_z) / c.length);
        return on_wing(kTail, side, along, v * share, upper, lift);
    };
    constexpr float reach = 0.985f;
    for (const float side : {1.0f, -1.0f}) {
        for (const float upper : {1.0f, -1.0f}) {
            surface(g.body, [&](float u, float v) { return fixed_part(side, reach * (1 - (1 - u) * (1 - u)), v * v, upper, 0); }, 20, 8, kFoam);
        }
        const auto paint = [&](float from, float to, float front, float back, std::uint32_t color) {
            surface(g.body, [&](float u, float v) { return fixed_part(side, mix(from, to, u), mix(front, back, v), 1, kDecal); }, 10, 3, color);
        };
        if (side > 0) {
            paint(0.08f, 0.36f, 0.12f, 0.52f, kStripe);
            paint(0.40f, 0.56f, 0.12f, 0.46f, kBlack);
            paint(0.60f, 0.74f, 0.12f, 0.40f, kBlack);
        } else {
            paint(0.08f, 0.80f, 0.12f, 0.48f, kStripe);
        }
    }
    g.elevator_hinge = {0, kTailHeight, hinge_z + kLeadingEdge};
    for (const float upper : {1.0f, -1.0f}) {
        surface(g.elevator, [&](float u, float v) {
            const float across = 2 * u - 1, thickness = 0.0016f * (1 - 0.8f * v);
            // Two halves with room for the rudder between them, and slightly rounded ends.
            const float x = across * kTailHalfSpan * reach;
            return Float3{x * (1 - 0.03f * v * v), upper * thickness, -0.0008f - (kElevatorChord - 0.0008f) * v};
        }, 24, 4, kFoam);
    }
    surface(g.elevator, [](float u, float v) { return Float3{(2 * u - 1) * kTailHalfSpan * reach, 0.0019f, 0.0004f - 0.0014f * v}; }, 1, 1, kSeam);

    for (const float side : {1.0f, -1.0f}) {
        surface(g.body, [&](float u, float v) { return on_fin(side, u, v * v); }, 20, 10, kFoam);
        // A red spike along the hinge that ends in a point.
        surface(g.body, [&](float u, float v) { return on_fin(side, mix(0.10f, 0.80f, u), mix(0.90f - 0.26f * (1 - u), 0.90f, v), kDecal); }, 10, 3, kStripe);
    }
    // The rudder is made upright at its hinge and leans back when it is drawn.
    g.rudder_rake = kRake;
    g.rudder_hinge = on_fin(0, 0, 1);
    g.rudder_hinge.x = 0;
    const float height = (kFinHeight - kTailHeight) / std::cos(kRake);
    for (const float side : {1.0f, -1.0f}) {
        surface(g.rudder, [&](float u, float v) {
            const float chord = kRudderChord * std::cos(kRake) * mix(1, 0.85f, u);
            return Float3{side * 0.0022f * (1 - 0.8f * v), mix(0.004f, height, u), -0.0008f - chord * v};
        }, 6, 4, kFoam);
        surface(g.rudder, [&](float u, float v) { return Float3{side * 0.0027f, mix(0.004f, height, u), 0.0004f - 0.0014f * v}; }, 1, 1, kSeam);
    }
}

void add_propeller(GliderMeshes &g) {
    g.propeller_hub = {0, kShaftHeight, kPropellerPlane + kLeadingEdge};
    for (const float side : {1.0f, -1.0f}) {
        surface(g.propeller, [&](float u, float v) {
            const float width = 0.0042f * (0.55f + 1.6f * u * (1 - 0.62f * u)), twist = mix(0.9f, 0.3f, u);
            const float across = (2 * v - 1) * width;
            return Float3{side * mix(0.002f, kPropellerRadius, u), side * across * std::cos(twist), across * std::sin(twist)};
        }, 10, 2, kPropeller);
    }
    surface(g.propeller, [](float u, float v) {
        const float angle = 2 * kPi * v, radius = 0.0040f * std::sqrt(1 - u * u);
        return Float3{radius * std::cos(angle), radius * std::sin(angle), 0.005f - 0.012f * u};
    }, 6, 12, kPropeller);
}

}  // namespace

GliderMeshes make_ranger() {
    GliderMeshes g;
    add_fuselage(g.body);
    add_wing(g.body, kWing, 1);
    add_wing_paint(g.body);
    add_tail(g);
    add_propeller(g);
    return g;
}
