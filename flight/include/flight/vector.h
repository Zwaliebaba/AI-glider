// Vector and quaternion maths in single precision, as the processor on board 2 computes fastest.
// Frames: earth is north-east-down, body is forward-right-down.
#ifndef FLIGHT_VECTOR_H
#define FLIGHT_VECTOR_H

#include <math.h>

#define FLIGHT_PI 3.14159265f
#define FLIGHT_GRAVITY 9.81f
#define FLIGHT_AIR_DENSITY 1.225f

typedef struct {
    float x, y, z;
} Vec3f;

// Unit quaternion that rotates body axes into earth axes.
typedef struct {
    float w, x, y, z;
} Quatf;

// Rotation matrix, body to earth: earth[row] = sum of m[row][column] * body[column].
typedef struct {
    float m[3][3];
} Mat3f;

static inline float radians(float degrees) { return degrees * (FLIGHT_PI / 180.0f); }
static inline float degrees(float radian) { return radian * (180.0f / FLIGHT_PI); }

static inline float limit(float value, float low, float high) {
    return value < low ? low : value > high ? high : value;
}

// The same angle between -pi and pi.
static inline float wrap_angle(float angle) {
    while (angle > FLIGHT_PI) angle -= 2 * FLIGHT_PI;
    while (angle < -FLIGHT_PI) angle += 2 * FLIGHT_PI;
    return angle;
}

static inline Vec3f vec3f(float x, float y, float z) {
    const Vec3f v = {x, y, z};
    return v;
}
static inline Vec3f vec3f_add(Vec3f a, Vec3f b) { return vec3f(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline Vec3f vec3f_sub(Vec3f a, Vec3f b) { return vec3f(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline Vec3f vec3f_scale(Vec3f a, float s) { return vec3f(a.x * s, a.y * s, a.z * s); }
static inline float vec3f_norm(Vec3f a) { return sqrtf(a.x * a.x + a.y * a.y + a.z * a.z); }

static inline Quatf quatf_from_euler(float roll, float pitch, float yaw) {
    const float cr = cosf(roll / 2), sr = sinf(roll / 2);
    const float cp = cosf(pitch / 2), sp = sinf(pitch / 2);
    const float cy = cosf(yaw / 2), sy = sinf(yaw / 2);
    const Quatf q = {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
    return q;
}

// Turns q by a small rotation, given as an angle vector in body axes.
static inline Quatf quatf_turn(Quatf q, Vec3f angle) {
    const float x = angle.x / 2, y = angle.y / 2, z = angle.z / 2;
    const Quatf r = {q.w - q.x * x - q.y * y - q.z * z, q.x + q.w * x + q.y * z - q.z * y,
                     q.y + q.w * y - q.x * z + q.z * x, q.z + q.w * z + q.x * y - q.y * x};
    const float n = sqrtf(r.w * r.w + r.x * r.x + r.y * r.y + r.z * r.z);
    const Quatf unit = {r.w / n, r.x / n, r.y / n, r.z / n};
    return unit;
}

static inline Mat3f quatf_matrix(Quatf q) {
    const Mat3f r = {{{1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.w * q.z),
                       2 * (q.x * q.z + q.w * q.y)},
                      {2 * (q.x * q.y + q.w * q.z), 1 - 2 * (q.x * q.x + q.z * q.z),
                       2 * (q.y * q.z - q.w * q.x)},
                      {2 * (q.x * q.z - q.w * q.y), 2 * (q.y * q.z + q.w * q.x),
                       1 - 2 * (q.x * q.x + q.y * q.y)}}};
    return r;
}

static inline Vec3f to_earth(const Mat3f *r, Vec3f b) {
    return vec3f(r->m[0][0] * b.x + r->m[0][1] * b.y + r->m[0][2] * b.z,
                 r->m[1][0] * b.x + r->m[1][1] * b.y + r->m[1][2] * b.z,
                 r->m[2][0] * b.x + r->m[2][1] * b.y + r->m[2][2] * b.z);
}

static inline Vec3f to_body(const Mat3f *r, Vec3f e) {
    return vec3f(r->m[0][0] * e.x + r->m[1][0] * e.y + r->m[2][0] * e.z,
                 r->m[0][1] * e.x + r->m[1][1] * e.y + r->m[2][1] * e.z,
                 r->m[0][2] * e.x + r->m[1][2] * e.y + r->m[2][2] * e.z);
}

#endif
