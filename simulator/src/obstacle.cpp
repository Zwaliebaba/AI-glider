#include "obstacle.h"

#include <algorithm>
#include <cmath>

namespace {

double square(double x) { return x * x; }

// Whether a line passes through an upright cylinder.
bool hits_cylinder(Vec3 from, Vec3 d, double north, double east, double radius, double low, double high) {
    const double x = from.x - north, y = from.y - east;
    const double a = square(d.x) + square(d.y), b = x * d.x + y * d.y, c = square(x) + square(y) - square(radius);
    const double root = b * b - a * c;
    if (root < 0 || a <= 0) return false;
    const double enter = (-b - std::sqrt(root)) / a, leave = (-b + std::sqrt(root)) / a;
    if (leave <= 0) return false;
    // Heights above the ground where the line enters and leaves.
    const double h1 = -(from.z + std::max(0.0, enter) * d.z), h2 = -(from.z + leave * d.z);
    return std::max(h1, h2) >= low && std::min(h1, h2) <= high;
}

bool hits_box(Vec3 from, Vec3 d, double north, double east, double half, double high) {
    double enter = 0, leave = 1e9;
    const double origin[] = {from.x - north, from.y - east, -from.z - high / 2}, along[] = {d.x, d.y, -d.z};
    const double size[] = {half, half, high / 2};
    for (int i = 0; i < 3; ++i) {
        if (std::fabs(along[i]) < 1e-9) {
            if (std::fabs(origin[i]) > size[i]) return false;
            continue;
        }
        const double a = (-size[i] - origin[i]) / along[i], b = (size[i] - origin[i]) / along[i];
        enter = std::max(enter, std::min(a, b));
        leave = std::min(leave, std::max(a, b));
    }
    return enter <= leave;
}

}  // namespace

bool Obstacle::contains(Vec3 at) const {
    const double up = -at.z, away = std::hypot(at.x - north, at.y - east);
    if (up > height || up < 0) return false;
    switch (kind) {
        case Kind::House: return std::fabs(at.x - north) < radius && std::fabs(at.y - east) < radius;
        case Kind::Mast: return away < radius;
        case Kind::Tree: break;
    }
    const double half = (height - crown_base()) / 2, middle = crown_base() + half;
    return (away < kTrunk && up < middle) || square(away / radius) + square((up - middle) / half) < 1;
}

bool Obstacle::blocks_view(Vec3 from, Vec3 d) const {
    if (kind == Kind::House) return hits_box(from, d, north, east, radius, height);
    return trunk_blocks_view(from, d) || leaves_block_view(from, d);
}

bool Obstacle::trunk_blocks_view(Vec3 from, Vec3 d, double wider) const {
    if (kind == Kind::House) return false;
    const bool mast = kind == Kind::Mast;
    return hits_cylinder(from, d, north, east, (mast ? radius : kTrunk) + wider, 0, mast ? height : (height + crown_base()) / 2);
}

bool Obstacle::leaves_block_view(Vec3 from, Vec3 d) const {
    if (kind != Kind::Tree) return false;
    const double half = (height - crown_base()) / 2, middle = crown_base() + half;
    // Stretched into a ball of size one.
    const Vec3 o = vec3((from.x - north) / radius, (from.y - east) / radius, (from.z + middle) / half);
    const Vec3 v = vec3(d.x / radius, d.y / radius, d.z / half);
    const double a = vec3_dot(v, v), b = vec3_dot(o, v), c = vec3_dot(o, o) - 1;
    const double root = b * b - a * c;
    return root >= 0 && -b + std::sqrt(root) > 0;
}

std::vector<Obstacle> make_wood(unsigned seed, double south, double north, double west, double east,
                                double trees_per_hectare, double spacing) {
    Noise noise(seed);
    std::vector<Obstacle> wood;
    const int wanted = static_cast<int>((north - south) * (east - west) / 10000 * trees_per_hectare);
    for (int tries = 0; tries < 50 * wanted && static_cast<int>(wood.size()) < wanted; ++tries) {
        Obstacle tree{Obstacle::Kind::Tree, noise.uniform(south, north), noise.uniform(west, east), noise.uniform(12, 18), 0};
        tree.radius = 0.25 * tree.height;
        const bool free = std::none_of(wood.begin(), wood.end(), [&](const Obstacle &o) {
            return std::hypot(o.north - tree.north, o.east - tree.east) < spacing;
        });
        if (free) wood.push_back(tree);
    }
    return wood;
}

std::vector<Obstacle> field_obstacles() {
    std::vector<Obstacle> field = make_wood(8, -65, 165, -125, 125, 9, 15);
    std::erase_if(field, [](const Obstacle &o) { return std::hypot(o.north - 25, o.east) < 48; });
    const Obstacle house{Obstacle::Kind::House, 95, 45, 14, 6};
    std::erase_if(field, [&](const Obstacle &o) { return std::hypot(o.north - house.north, o.east - house.east) < 16; });
    field.push_back(house);
    return field;
}
