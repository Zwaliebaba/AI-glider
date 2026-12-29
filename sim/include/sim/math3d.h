// Minimal vector and quaternion maths for the simulator.
#ifndef SIM_MATH3D_H
#define SIM_MATH3D_H

#include <math.h>

#define SIM_PI 3.14159265358979323846

typedef struct
{
  double x, y, z;
} Vec3;

// Unit quaternion rotating body axes into the north-east-down frame.
typedef struct
{
  double w, x, y, z;
} Quat;

static inline double DegToRad(double _degrees)
{
  return _degrees * SIM_PI / 180.0;
}
static inline double RadToDeg(double _radians)
{
  return _radians * 180.0 / SIM_PI;
}

static inline double Clamp(double _value, double _low, double _high)
{
  return _value < _low ? _low : _value > _high ? _high : _value;
}

static inline Vec3 MakeVec3(double _x, double _y, double _z)
{
  Vec3 v = {_x, _y, _z};
  return v;
}
static inline Vec3 Vec3Add(Vec3 _a, Vec3 _b)
{
  return MakeVec3(_a.x + _b.x, _a.y + _b.y, _a.z + _b.z);
}
static inline Vec3 Vec3Sub(Vec3 _a, Vec3 _b)
{
  return MakeVec3(_a.x - _b.x, _a.y - _b.y, _a.z - _b.z);
}
static inline Vec3 Vec3Scale(Vec3 _a, double _s)
{
  return MakeVec3(_a.x * _s, _a.y * _s, _a.z * _s);
}
static inline double Vec3Dot(Vec3 _a, Vec3 _b)
{
  return _a.x * _b.x + _a.y * _b.y + _a.z * _b.z;
}
static inline double Vec3Norm(Vec3 _a)
{
  return sqrt(Vec3Dot(_a, _a));
}
static inline Vec3 Vec3Cross(Vec3 _a, Vec3 _b)
{
  return MakeVec3(_a.y * _b.z - _a.z * _b.y, _a.z * _b.x - _a.x * _b.z, _a.x * _b.y - _a.y * _b.x);
}

static inline Quat QuatFromEuler(double _roll, double _pitch, double _yaw)
{
  const double cr = cos(_roll / 2), sr = sin(_roll / 2);
  const double cp = cos(_pitch / 2), sp = sin(_pitch / 2);
  const double cy = cos(_yaw / 2), sy = sin(_yaw / 2);
  Quat q = {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
  return q;
}

static inline Quat QuatNormalize(Quat _q)
{
  const double n = sqrt(_q.w * _q.w + _q.x * _q.x + _q.y * _q.y + _q.z * _q.z);
  Quat r = {_q.w / n, _q.x / n, _q.y / n, _q.z / n};
  return r;
}

// Body to earth.
static inline Vec3 QuatRotate(Quat _q, Vec3 _v)
{
  const Vec3 u = MakeVec3(_q.x, _q.y, _q.z);
  const Vec3 t = Vec3Scale(Vec3Cross(u, _v), 2.0);
  return Vec3Add(Vec3Add(_v, Vec3Scale(t, _q.w)), Vec3Cross(u, t));
}

// Earth to body.
static inline Vec3 QuatUnrotate(Quat _q, Vec3 _v)
{
  Quat inverse = {_q.w, -_q.x, -_q.y, -_q.z};
  return QuatRotate(inverse, _v);
}

static inline double QuatRoll(Quat _q)
{
  return atan2(2 * (_q.w * _q.x + _q.y * _q.z), 1 - 2 * (_q.x * _q.x + _q.y * _q.y));
}
static inline double QuatPitch(Quat _q)
{
  return asin(Clamp(2 * (_q.w * _q.y - _q.z * _q.x), -1.0, 1.0));
}
static inline double QuatYaw(Quat _q)
{
  return atan2(2 * (_q.w * _q.z + _q.x * _q.y), 1 - 2 * (_q.y * _q.y + _q.z * _q.z));
}

#endif
