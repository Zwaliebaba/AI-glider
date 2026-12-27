// Imitates the camera and the neural network of the vision computer. The network is not trained yet,
// so this draws what it should find and adds the mistakes we expect. The code that turns the picture
// into distances is the real one.
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <vector>

extern "C" {
#include "flight/autopilot.h"
#include "sim/aircraft.h"
#include "vision/scan.h"
}

#include "noise.h"
#include "obstacle.h"

// How good camera and network are. The two distances were measured with our first network, on pictures taken from a
// car: see Design/first-network.md. The rest is still a guess.
struct CameraQuality {
    double view = 63;             // degrees across the width
    double sight = 100;           // m, where it recognises the leaves of half of all trees that are 8 m wide, with the lens of 63 degrees
    double trunk_sight = 50;      // m, where it recognises half of all bare trunks that are 40 cm wide, with that lens
    double missed = 0.1;          // share of the time that it overlooks an obstacle at the edge of its sight; less when closer
    double edge = 1;              // cells, how far the edges of an obstacle wander
    double false_alarms = 6;      // per minute, spots that are no obstacle
    double pictures = 20;         // per second
    double delay = 0.08;          // s, from the picture until the flight computer knows
    double ground_error = 0;      // m, how much higher the ground is than where the glider started
};

class ForwardCamera {
public:
    // The network works on 320 by 320 pixels. It draws outlines no finer than about 4 pixels.
    static constexpr int kSize = 80;

    explicit ForwardCamera(unsigned seed) : noise_(seed) {}

    void set_quality(const CameraQuality &quality) { quality_ = quality; }
    const CameraQuality &quality() const { return quality_; }
    void set_fog(bool fog) { fog_ = fog; }
    bool fog() const { return fog_; }
    void restart();

    void step(const AircraftState &state, const std::vector<Obstacle> &obstacles, std::uint32_t now_ms, Autopilot &autopilot);

    // The latest picture as the network marks it, for the screen.
    const std::vector<std::uint8_t> &picture() const { return picture_; }
    const ObstacleScan &scan() const { return scan_; }

private:
    struct Memory {
        double luck = 1;      // some obstacles stand out more than others
        bool overlooked = false, trunk_overlooked = false;
        double shift_across = 0, shift_down = 0;
    };
    struct Spot {
        std::uint32_t until_ms;
        double across, down, size;
    };
    void draw(const AircraftState &state, const std::vector<Obstacle> &obstacles, std::uint32_t now_ms);
    bool recognises(double width, double range, double normal_width, double sight, const Memory &memory, bool &overlooked);
    void draw_obstacle(const AircraftState &state, const Obstacle &obstacle, Memory &memory);

    CameraQuality quality_;
    Noise noise_;
    bool fog_ = false;
    std::vector<std::uint8_t> picture_ = std::vector<std::uint8_t>(kSize * kSize, CLASS_SKY);
    std::vector<Memory> memory_;  // one for each obstacle
    std::vector<Spot> spots_;
    std::array<double, kSize> ragged_{};  // cells, the outlines are not smooth
    ObstacleScan scan_{};
    struct Late {
        std::uint32_t due_ms;
        ObstacleScan scan;
    };
    std::deque<Late> late_;
    double next_ms_ = 0;
};
