#include "camera.h"

#include <algorithm>
#include <cmath>

namespace {

constexpr double kAspect = 604.0 / 644.0;  // of the camera chip; the network gets the whole picture
constexpr double kMemory = 0.3;            // s, how long a mistake typically lasts
constexpr double kNetworkPixels = 320;
constexpr double kHandAboveGround = 1.5;  // m, what the flight computer assumes
constexpr double kNose = 0.15;            // m in front of the centre of gravity

// The direction of a point in the picture, in earth axes.
struct View {
    Vec3 forward, right, down;
    explicit View(Quat attitude)
        : forward(quat_rotate(attitude, vec3(1, 0, 0))), right(quat_rotate(attitude, vec3(0, 1, 0))), down(quat_rotate(attitude, vec3(0, 0, 1))) {}
    Vec3 at(double across, double below) const { return vec3_add(forward, vec3_add(vec3_scale(right, across), vec3_scale(down, below))); }
};

}  // namespace

void ForwardCamera::restart() {
    memory_.clear();
    spots_.clear();
    late_.clear();
    next_ms_ = 0;
    std::fill(picture_.begin(), picture_.end(), std::uint8_t{CLASS_SKY});
    scan_ = {};
}

// What counts is how wide something is in the picture. A thin obstacle is recognised much later.
bool ForwardCamera::recognises(double width, double range, double normal_width, double sight, const Memory &memory, bool &overlooked) {
    const double fade = std::exp(-1 / quality_.pictures / kMemory);
    const double pixels = kNetworkPixels / (2 * std::tan(deg_to_rad(quality_.view / 2))) * width / range;
    const double needed = kNetworkPixels / (2 * std::tan(deg_to_rad(63.0 / 2))) * normal_width / sight * memory.luck;
    // Something that fills much of the picture is seldom overlooked.
    if (noise_.uniform(0, 1) > fade) overlooked = noise_.uniform(0, 1) < quality_.missed * std::min(1.0, needed / pixels);
    return pixels >= needed && !overlooked;
}

void ForwardCamera::draw_obstacle(const AircraftState &state, const Obstacle &o, Memory &memory) {
    const double period = 1 / quality_.pictures, fade = std::exp(-period / kMemory), kick = std::sqrt(1 - fade * fade);
    memory.shift_across = fade * memory.shift_across + noise_(0.7 * quality_.edge * kick);
    memory.shift_down = fade * memory.shift_down + noise_(0.7 * quality_.edge * kick);

    const double tangent = std::tan(deg_to_rad(quality_.view / 2));
    const Vec3 eye = vec3_add(state.position, quat_rotate(state.attitude, vec3(kNose, 0, 0)));
    const double range = std::hypot(o.north - eye.x, o.east - eye.y);
    if (range > 150 || range < o.radius) return;
    const bool thin = o.kind == Obstacle::Kind::Mast;
    const bool leaves = !thin && recognises(2 * o.radius, range, 8, quality_.sight, memory, memory.overlooked);
    const bool trunk = o.kind != Obstacle::Kind::House &&
                       recognises(2 * (thin ? o.radius : Obstacle::kTrunk), range, 0.4, quality_.trunk_sight, memory, memory.trunk_overlooked);
    if (!leaves && !trunk) return;
    // The network learned to mark a part of the picture when a trunk covers a fifth of it. Without this, a trunk
    // thinner than one part would show gaps.
    const double wider = 0.3 * 2 * tangent * range / kSize;
    const auto seen = [&](Vec3 direction) {
        if (o.kind == Obstacle::Kind::House) return o.blocks_view(eye, direction);
        return (leaves && o.leaves_block_view(eye, direction)) || (trunk && o.trunk_blocks_view(eye, direction, wider));
    };

    // Only the part of the picture around it has to be drawn.
    const double corner = std::hypot(1.5, 1.0) * o.radius;
    int left = kSize, right = -1, top = kSize, bottom = -1;
    bool ahead = false, behind = false;
    for (const double up : {-1.0, o.height + 1}) {
        for (const double n : {-corner, corner}) {
            for (const double e : {-corner, corner}) {
                const Vec3 body = quat_unrotate(state.attitude, vec3_sub(vec3(o.north + n, o.east + e, -up), eye));
                if (body.x < 0.5) {
                    behind = true;
                    continue;
                }
                ahead = true;
                const int column = static_cast<int>(clamp((body.y / body.x / tangent + 1) / 2 * kSize, -10, kSize + 10));
                const int row = static_cast<int>(clamp((body.z / body.x / (tangent * kAspect) + 1) / 2 * kSize, -10, kSize + 10));
                left = std::min(left, column), right = std::max(right, column);
                top = std::min(top, row), bottom = std::max(bottom, row);
            }
        }
    }
    if (!ahead || (right < 0 && !behind)) return;
    const View view(state.attitude);
    if (behind) left = top = 0, right = bottom = kSize - 1;
    for (int row = std::max(0, top - 3); row <= std::min(kSize - 1, bottom + 3); ++row) {
        for (int column = std::max(0, left - 3); column <= std::min(kSize - 1, right + 3); ++column) {
            std::uint8_t &part = picture_[static_cast<std::size_t>(row * kSize + column)];
            if (part == CLASS_OBSTACLE) continue;
            const double across = (2 * (column + 0.5 - memory.shift_across - ragged_[static_cast<std::size_t>(row)]) / kSize - 1) * tangent;
            const double down = (2 * (row + 0.5 - memory.shift_down - ragged_[static_cast<std::size_t>(column)]) / kSize - 1) * tangent * kAspect;
            if (seen(view.at(across, down))) part = CLASS_OBSTACLE;
        }
    }
}

void ForwardCamera::draw(const AircraftState &state, const std::vector<Obstacle> &obstacles, std::uint32_t now_ms) {
    const double tangent = std::tan(deg_to_rad(quality_.view / 2));
    const View view(state.attitude);
    for (int row = 0; row < kSize; ++row) {
        for (int column = 0; column < kSize; ++column) {
            const double across = (2 * (column + 0.5) / kSize - 1) * tangent, down = (2 * (row + 0.5) / kSize - 1) * tangent * kAspect;
            const bool below = view.at(across, down).z > 0;
            picture_[static_cast<std::size_t>(row * kSize + column)] = static_cast<std::uint8_t>(below ? CLASS_GROUND : CLASS_SKY);
        }
    }
    while (memory_.size() < obstacles.size()) {
        Memory memory;
        memory.luck = noise_.uniform(0.8, 1.25);
        memory_.push_back(memory);
    }
    for (double &shift : ragged_) shift = noise_(0.4 * quality_.edge);
    for (std::size_t i = 0; i < obstacles.size(); ++i) draw_obstacle(state, obstacles[i], memory_[i]);

    if (noise_.uniform(0, 1) < quality_.false_alarms / 60 / quality_.pictures) {
        spots_.push_back({now_ms + static_cast<std::uint32_t>(noise_.uniform(100, 700)), noise_.uniform(0, kSize),
                          noise_.uniform(0, kSize), noise_.uniform(1.5, 6)});
    }
    std::erase_if(spots_, [now_ms](const Spot &s) { return s.until_ms < now_ms; });
    for (const Spot &s : spots_) {
        for (int row = 0; row < kSize; ++row) {
            for (int column = 0; column < kSize; ++column) {
                if (std::hypot(column - s.across, row - s.down) < s.size) picture_[static_cast<std::size_t>(row * kSize + column)] = CLASS_OBSTACLE;
            }
        }
    }
}

void ForwardCamera::step(const AircraftState &state, const std::vector<Obstacle> &obstacles, std::uint32_t now_ms, Autopilot &autopilot) {
    if (now_ms >= next_ms_ && autopilot.estimator.aligned) {
        next_ms_ = std::max(next_ms_ + 1000 / quality_.pictures, static_cast<double>(now_ms));
        const Estimator &e = autopilot.estimator;
        if (fog_) {
            std::fill(picture_.begin(), picture_.end(), std::uint8_t{CLASS_SKY});
        } else {
            draw(state, obstacles, now_ms);
        }
        const float tangent = static_cast<float>(std::tan(deg_to_rad(quality_.view / 2)));
        const ClassPicture picture{picture_.data(), kSize, kSize, tangent, tangent * static_cast<float>(kAspect)};
        // The flight computer knows its height above the start, and assumes that the field is flat.
        const float height = estimator_height(&e) + static_cast<float>(kHandAboveGround + quality_.ground_error);
        const CameraPose pose{guide_position(&e), height, e.roll, e.pitch, e.yaw};
        ObstacleScan scan{};
        scan_picture(&picture, &pose, &scan);
        scan.taken_ms = now_ms;
        scan.can_see = !fog_;
        late_.push_back({now_ms + static_cast<std::uint32_t>(1000 * quality_.delay), scan});
    }
    while (!late_.empty() && now_ms >= late_.front().due_ms) {
        scan_ = late_.front().scan;
        late_.pop_front();
        autopilot_obstacles(&autopilot, &scan_);
    }
}
