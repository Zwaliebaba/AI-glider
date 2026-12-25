#pragma once
// Minimal vector and quaternion maths for the simulator.
#include <cmath>
#include <numbers>

namespace sim {

constexpr double deg(double degrees) { return degrees * std::numbers::pi / 180.0; }
constexpr double toDeg(double radians) { return radians * 180.0 / std::numbers::pi; }

struct Vec3 {
    double x = 0, y = 0, z = 0;

    constexpr Vec3 operator+(Vec3 o) const { return {x + o.x, y + o.y, z + o.z}; }
    constexpr Vec3 operator-(Vec3 o) const { return {x - o.x, y - o.y, z - o.z}; }
    constexpr Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    constexpr Vec3& operator+=(Vec3 o) { return *this = *this + o; }
};

constexpr double dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
constexpr Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double norm(Vec3 a) { return std::sqrt(dot(a, a)); }

// Unit quaternion rotating body axes into the north-east-down frame.
struct Quat {
    double w = 1, x = 0, y = 0, z = 0;

    static Quat fromEuler(double roll, double pitch, double yaw) {
        const double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
        const double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
        const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
        return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
    }

    Vec3 rotate(Vec3 v) const {
        const Vec3 u{x, y, z};
        const Vec3 t = cross(u, v) * 2.0;
        return v + t * w + cross(u, t);
    }
    Vec3 unrotate(Vec3 v) const { return Quat{w, -x, -y, -z}.rotate(v); }

    double roll() const { return std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)); }
    double pitch() const { return std::asin(std::fmax(-1.0, std::fmin(1.0, 2 * (w * y - z * x)))); }
    double yaw() const { return std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)); }

    Quat normalized() const {
        const double n = std::sqrt(w * w + x * x + y * y + z * z);
        return {w / n, x / n, y / n, z / n};
    }
};

}  // namespace sim
