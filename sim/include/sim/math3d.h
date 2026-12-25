// Minimal vector and quaternion maths for the simulator.
#ifndef SIM_MATH3D_H
#define SIM_MATH3D_H

#include <math.h>

#define SIM_PI 3.14159265358979323846

typedef struct {
    double x, y, z;
} Vec3;

// Unit quaternion rotating body axes into the north-east-down frame.
typedef struct {
    double w, x, y, z;
} Quat;

static inline double deg_to_rad(double degrees) { return degrees * SIM_PI / 180.0; }
static inline double rad_to_deg(double radians) { return radians * 180.0 / SIM_PI; }

static inline double clamp(double value, double low, double high) {
    return value < low ? low : value > high ? high : value;
}

static inline Vec3 vec3(double x, double y, double z) {
    Vec3 v = {x, y, z};
    return v;
}
static inline Vec3 vec3_add(Vec3 a, Vec3 b) { return vec3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline Vec3 vec3_sub(Vec3 a, Vec3 b) { return vec3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline Vec3 vec3_scale(Vec3 a, double s) { return vec3(a.x * s, a.y * s, a.z * s); }
static inline double vec3_dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline double vec3_norm(Vec3 a) { return sqrt(vec3_dot(a, a)); }
static inline Vec3 vec3_cross(Vec3 a, Vec3 b) {
    return vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}

static inline Quat quat_from_euler(double roll, double pitch, double yaw) {
    const double cr = cos(roll / 2), sr = sin(roll / 2);
    const double cp = cos(pitch / 2), sp = sin(pitch / 2);
    const double cy = cos(yaw / 2), sy = sin(yaw / 2);
    Quat q = {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
              cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
    return q;
}

static inline Quat quat_normalize(Quat q) {
    const double n = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    Quat r = {q.w / n, q.x / n, q.y / n, q.z / n};
    return r;
}

// Body to earth.
static inline Vec3 quat_rotate(Quat q, Vec3 v) {
    const Vec3 u = vec3(q.x, q.y, q.z);
    const Vec3 t = vec3_scale(vec3_cross(u, v), 2.0);
    return vec3_add(vec3_add(v, vec3_scale(t, q.w)), vec3_cross(u, t));
}

// Earth to body.
static inline Vec3 quat_unrotate(Quat q, Vec3 v) {
    Quat inverse = {q.w, -q.x, -q.y, -q.z};
    return quat_rotate(inverse, v);
}

static inline double quat_roll(Quat q) {
    return atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
}
static inline double quat_pitch(Quat q) {
    return asin(clamp(2 * (q.w * q.y - q.z * q.x), -1.0, 1.0));
}
static inline double quat_yaw(Quat q) {
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

#endif
