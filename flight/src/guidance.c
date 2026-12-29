#include "flight/guidance.h"

static const float LOOK_AHEAD_S = 2.5f;    // aims at the point on the line this far ahead
static const float TURN_GAIN = 0.6f;       // rad/s of turn for each rad of wrong heading
static const float FASTER_IN_TURN = 1.15f; // the autopilot flies faster while it banks
static const float REACHED = 8;            // m

static float Length(GroundPoint _a)
{
  return sqrtf(_a.north * _a.north + _a.east * _a.east);
}

static GroundPoint Between(GroundPoint _from, GroundPoint _to)
{
  const GroundPoint d = {_to.north - _from.north, _to.east - _from.east};
  return d;
}

static float Dot(GroundPoint _a, GroundPoint _b)
{
  return _a.north * _b.north + _a.east * _b.east;
}

GroundPoint GuidePosition(const Estimator* _e)
{
  const GroundPoint at = {_e->state.position.x, _e->state.position.y};
  return at;
}

float GuideDistance(GroundPoint _from, GroundPoint _to)
{
  return Length(Between(_from, _to));
}

// How far a point lies on the inner side of border i.
static float InsideBorder(const Mission* _m, int _i, GroundPoint _at)
{
  const GroundPoint corner = _m->area[_i];
  const GroundPoint side = Between(corner, _m->area[(_i + 1) % _m->areaCount]);
  const GroundPoint d = Between(corner, _at);
  return (side.north * d.east - side.east * d.north) / Length(side);
}

float AreaRoom(const Mission* _m, GroundPoint _at)
{
  float room = INFINITY;
  for (int i = 0; i < _m->areaCount; ++i)
    room = fminf(room, InsideBorder(_m, i, _at));
  return room;
}

static bool WaypointValid(const Mission* _m, const Waypoint* _w, float _room, float _minHeight, float _maxHeight)
{
  // The room is the smallest of several, which hides a value that is not a number.
  if (!isfinite(_w->at.north) || !isfinite(_w->at.east))
    return false;
  return AreaRoom(_m, _w->at) >= _room && _w->height >= _minHeight && _w->height <= _maxHeight;
}

bool MissionValid(const Mission* _m, float _minHeight, float _maxHeight)
{
  if (_m->areaCount < 3 || _m->areaCount > AreaCorners)
    return false;
  if (_m->routeCount < 0 || _m->routeCount > RoutePoints)
    return false;
  for (int i = 0; i < _m->areaCount; ++i)
  {
    const int next = (i + 1) % _m->areaCount;
    if (!(GuideDistance(_m->area[i], _m->area[next]) >= 1))
      return false;
    for (int j = 0; j < _m->areaCount; ++j)
    {
      if (j != i && j != next && !(InsideBorder(_m, i, _m->area[j]) > 0))
        return false;
    }
  }
  const GroundPoint start = {0, 0};
  if (!(AreaRoom(_m, start) > 0))
    return false;
  for (int i = 0; i < _m->routeCount; ++i)
  {
    if (!WaypointValid(_m, &_m->route[i], ROUTE_TO_BORDER, _minHeight, _maxHeight))
      return false;
  }
  return WaypointValid(_m, &_m->home, HOME_RADIUS + ROUTE_TO_BORDER, _minHeight, _maxHeight);
}

static float SafeAirspeed(const Estimator* _e)
{
  return fmaxf(EstimatorAirspeedNow(_e), 4);
}

// Follows the flight step by step, wind included, for six seconds straight on or until a turn has
// brought the glider in the opposite direction. Returns the least room on the way.
static float RoomAhead(const Mission* _m, const Estimator* _e, float _bank, float _rollTime)
{
  const float dt = 0.25f;
  // Part of that is already there when it banks now.
  const float faster = fmaxf(FASTER_IN_TURN * sqrtf(cosf(Limit(_e->roll, -1, 1))), 1);
  const float airspeed = faster * SafeAirspeed(_e);
  const float rollStep = Radians(20) / _rollTime * dt;
  GroundPoint at = GuidePosition(_e);
  float roll = Limit(_e->roll, -1, 1), heading = _e->yaw, room = AreaRoom(_m, at);
  for (int i = 0; i < (_bank == 0 ? 24 : 48) && fabsf(heading - _e->yaw) < FLIGHT_PI; ++i)
  {
    roll += Limit(_bank - roll, -rollStep, rollStep);
    heading += FLIGHT_GRAVITY * tanf(roll) / airspeed * dt;
    at.north += (airspeed * cosf(heading) + _e->state.windNorth) * dt;
    at.east += (airspeed * sinf(heading) + _e->state.windEast) * dt;
    room = fminf(room, AreaRoom(_m, at));
  }
  return room;
}

WayOut GuideWayOut(const Mission* _m, const Estimator* _e, float _bank, float _rollTime)
{
  const WayOut right = {RoomAhead(_m, _e, _bank, _rollTime), _bank};
  const WayOut left = {RoomAhead(_m, _e, -_bank, _rollTime), -_bank};
  WayOut best = right.room > left.room ? right : left;
  best.room = fmaxf(best.room, RoomAhead(_m, _e, 0, _rollTime));
  return best;
}

float GuideHeading(const Estimator* _e, float _course)
{
  const float sideWind = _e->state.windEast * cosf(_course) - _e->state.windNorth * sinf(_course);
  return _course - asinf(Limit(sideWind / SafeAirspeed(_e), -0.9f, 0.9f));
}

// Points the nose so far into the wind that the glider moves along the course.
static float Steer(const Estimator* _e, float _course, float _turnRate, float _rollTime)
{
  const float airspeed = SafeAirspeed(_e);
  // The present turn goes on until the glider has rolled, so aim from where that ends.
  const float turning = FLIGHT_GRAVITY * tanf(Limit(_e->roll, -1, 1)) / airspeed;
  float error = WrapAngle(GuideHeading(_e, _course) - _e->yaw - (turning - _turnRate) * _rollTime);
  // Halfway around, noise could change the shortest side again and again. Keep turning.
  if (fabsf(error) > Radians(150) && fabsf(_e->roll) > Radians(5) && error * _e->roll < 0)
    error = -error;
  return atanf(airspeed * (TURN_GAIN * error + _turnRate) / FLIGHT_GRAVITY);
}

float GuideCourse(const Estimator* _e, GroundPoint _to)
{
  const GroundPoint d = Between(GuidePosition(_e), _to);
  return atan2f(d.east, d.north);
}

float GuideTo(const Estimator* _e, GroundPoint _to, float _rollTime)
{
  return Steer(_e, GuideCourse(_e, _to), 0, _rollTime);
}

GroundPoint GuideAim(const Estimator* _e, GroundPoint _from, GroundPoint _to)
{
  const GroundPoint leg = Between(_from, _to);
  const float size = Length(leg);
  if (size < 1)
    return _to;
  const float flown = Dot(Between(_from, GuidePosition(_e)), leg) / size;
  const float aim = (flown + LOOK_AHEAD_S * SafeAirspeed(_e)) / size;
  const GroundPoint ahead = {_from.north + aim * leg.north, _from.east + aim * leg.east};
  return ahead;
}

float GuideCircle(const Estimator* _e, GroundPoint _centre, float _radius, float _rollTime)
{
  const GroundPoint d = Between(_centre, GuidePosition(_e));
  const float outside = (Length(d) - _radius) / _radius;
  // Far away it flies at the centre, close by along the circle.
  const float course = atan2f(d.east, d.north) + FLIGHT_PI / 2 + atanf(2 * outside);
  const GroundPoint ground = {_e->state.velocity.x, _e->state.velocity.y};
  const float turnRate = fabsf(outside) < 0.5f ? Length(ground) / _radius : 0;
  return Steer(_e, course, turnRate, _rollTime);
}

bool GuideFaces(const Estimator* _e, GroundPoint _to, float _within)
{
  return fabsf(WrapAngle(GuideCourse(_e, _to) - atan2f(_e->state.velocity.y, _e->state.velocity.x))) < _within;
}

bool GuideLegDone(const Estimator* _e, GroundPoint _from, GroundPoint _to)
{
  const GroundPoint left = Between(GuidePosition(_e), _to);
  return Length(left) < REACHED || Dot(left, Between(_from, _to)) <= 0;
}
