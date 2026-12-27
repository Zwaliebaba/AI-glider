// Trees, houses and masts that the glider can hit and that its camera sees.
#pragma once

#include <vector>

extern "C" {
#include "sim/math3d.h"
}

#include "noise.h"

struct Obstacle {
    enum class Kind { Tree, House, Mast };
    Kind kind;
    double north, east;    // m, its middle
    double height;         // m
    double radius;         // m, of the leaves or the mast; half the width of a house

    double bare_trunk = 0.2;  // share of the height below the leaves of a tree

    static constexpr double kTrunk = 0.2;  // m, radius
    double crown_base() const { return bare_trunk * height; }

    bool contains(Vec3 at) const;
    // Whether a line of sight from this point hits it. The direction need not have length one.
    bool blocks_view(Vec3 from, Vec3 direction) const;
    // The bare trunk of a tree up to its leaves, or a whole mast. The camera recognises it later than the leaves.
    // It can be taken wider than it is, in m on each side.
    bool trunk_blocks_view(Vec3 from, Vec3 direction, double wider = 0) const;
    bool leaves_block_view(Vec3 from, Vec3 direction) const;
};

// Trees of 12 to 18 m at random places, at least this far from each other's middle.
std::vector<Obstacle> make_wood(unsigned seed, double south, double north, double west, double east,
                                double trees_per_hectare, double spacing);

// The trees and the house of the simulator's field, with room around the pilot for the launch.
std::vector<Obstacle> field_obstacles();
