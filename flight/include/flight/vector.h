// Vector and quaternion maths in single precision, as the processor on board 2 computes fastest.
// Frames: earth is north-east-down, body is forward-right-down.
#ifndef FLIGHT_VECTOR_H
#define FLIGHT_VECTOR_H

#include <math.h>

#define FLIGHT_PI 3.14159265f
#define FLIGHT_GRAVITY 9.81f
#define FLIGHT_AIR_DENSITY 1.225f

typedef struct
{
  float x, y, z;
} Vec3f;

// Unit quaternion that rotates body axes into earth axes.
typedef struct
{
  float w, x, y, z;
} Quatf;

// Rotation matrix, body to earth: earth[row] = sum of m[row][column] * body[column].
typedef struct
{
  float m[3][3];
} Mat3f;

static inline float Radians(float _degrees)
{
  return _degrees * (FLIGHT_PI / 180.0f);
}
static inline float Degrees(float _radian)
{
  return _radian * (180.0f / FLIGHT_PI);
}

static inline float Limit(float _value, float _low, float _high)
{
  return _value < _low ? _low : _value > _high ? _high : _value;
}

// The same angle between -pi and pi.
static inline float WrapAngle(float _angle)
{
  while (_angle > FLIGHT_PI)
    _angle -= 2 * FLIGHT_PI;
  while (_angle < -FLIGHT_PI)
    _angle += 2 * FLIGHT_PI;
  return _angle;
}

static inline Vec3f MakeVec3f(float _x, float _y, float _z)
{
  const Vec3f v = {_x, _y, _z};
  return v;
}
static inline Vec3f Vec3fAdd(Vec3f _a, Vec3f _b)
{
  return MakeVec3f(_a.x + _b.x, _a.y + _b.y, _a.z + _b.z);
}
static inline Vec3f Vec3fSub(Vec3f _a, Vec3f _b)
{
  return MakeVec3f(_a.x - _b.x, _a.y - _b.y, _a.z - _b.z);
}
static inline Vec3f Vec3fScale(Vec3f _a, float _s)
{
  return MakeVec3f(_a.x * _s, _a.y * _s, _a.z * _s);
}
static inline float Vec3fNorm(Vec3f _a)
{
  return sqrtf(_a.x * _a.x + _a.y * _a.y + _a.z * _a.z);
}

static inline Quatf QuatfFromEuler(float _roll, float _pitch, float _yaw)
{
  const float cr = cosf(_roll / 2), sr = sinf(_roll / 2);
  const float cp = cosf(_pitch / 2), sp = sinf(_pitch / 2);
  const float cy = cosf(_yaw / 2), sy = sinf(_yaw / 2);
  const Quatf q = {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
  return q;
}

// Turns q by a small rotation, given as an angle vector in body axes.
static inline Quatf QuatfTurn(Quatf _q, Vec3f _angle)
{
  const float x = _angle.x / 2, y = _angle.y / 2, z = _angle.z / 2;
  const Quatf r = {_q.w - _q.x * x - _q.y * y - _q.z * z, _q.x + _q.w * x + _q.y * z - _q.z * y, _q.y + _q.w * y - _q.x * z + _q.z * x,
                   _q.z + _q.w * z + _q.x * y - _q.y * x};
  const float n = sqrtf(r.w * r.w + r.x * r.x + r.y * r.y + r.z * r.z);
  const Quatf unit = {r.w / n, r.x / n, r.y / n, r.z / n};
  return unit;
}

static inline Mat3f QuatfMatrix(Quatf _q)
{
  const Mat3f r = {{{1 - 2 * (_q.y * _q.y + _q.z * _q.z), 2 * (_q.x * _q.y - _q.w * _q.z), 2 * (_q.x * _q.z + _q.w * _q.y)},
                    {2 * (_q.x * _q.y + _q.w * _q.z), 1 - 2 * (_q.x * _q.x + _q.z * _q.z), 2 * (_q.y * _q.z - _q.w * _q.x)},
                    {2 * (_q.x * _q.z - _q.w * _q.y), 2 * (_q.y * _q.z + _q.w * _q.x), 1 - 2 * (_q.x * _q.x + _q.y * _q.y)}}};
  return r;
}

static inline Vec3f ToEarth(const Mat3f* _r, Vec3f _b)
{
  return MakeVec3f(_r->m[0][0] * _b.x + _r->m[0][1] * _b.y + _r->m[0][2] * _b.z,
                   _r->m[1][0] * _b.x + _r->m[1][1] * _b.y + _r->m[1][2] * _b.z,
                   _r->m[2][0] * _b.x + _r->m[2][1] * _b.y + _r->m[2][2] * _b.z);
}

static inline Vec3f ToBody(const Mat3f* _r, Vec3f _e)
{
  return MakeVec3f(_r->m[0][0] * _e.x + _r->m[1][0] * _e.y + _r->m[2][0] * _e.z,
                   _r->m[0][1] * _e.x + _r->m[1][1] * _e.y + _r->m[2][1] * _e.z,
                   _r->m[0][2] * _e.x + _r->m[1][2] * _e.y + _r->m[2][2] * _e.z);
}

#endif
