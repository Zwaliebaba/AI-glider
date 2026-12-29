// Finds the bank that brings the glider somewhere: along a route, around a point, or back into
// the area where it may fly. Positions are metres north and east of the starting point.
#ifndef FLIGHT_GUIDANCE_H
#define FLIGHT_GUIDANCE_H

#include <stdbool.h>

#include "flight/estimator.h"

enum
{
  RoutePoints = 16,
  AreaCorners = 8
};

typedef struct
{
  float north, east; // m
} GroundPoint;

typedef struct
{
  GroundPoint at;
  float height; // m above the starting point
} Waypoint;

// Everything the pilot prepares before the flight.
typedef struct
{
  Waypoint route[RoutePoints];   // flown in this order, again and again
  int routeCount;                // may be zero
  GroundPoint area[AreaCorners]; // clockwise seen from above, without inward corners
  int areaCount;                 // at least three
  Waypoint home;                 // centre of the waiting circle; keep it away from people
} Mission;

#define HOME_RADIUS 30.0f     // m
#define ROUTE_TO_BORDER 50.0f // m, room to turn; the waiting circle needs as much

// Whether the area has a usable shape and everything else lies well inside it.
bool MissionValid(const Mission* _mission, float _minHeight, float _maxHeight);

// Metres to the nearest border. Negative outside the area.
float AreaRoom(const Mission* _mission, GroundPoint _at);

// The better of a left and a right turn, and the room if the glider turns now or flies straight on.
typedef struct
{
  float room; // m, the least in the next seconds. Negative: it will cross the border
  float bank; // rad
} WayOut;
WayOut GuideWayOut(const Mission* _mission, const Estimator* _e, float _bank, float _rollTime);

GroundPoint GuidePosition(const Estimator* _e);
float GuideDistance(GroundPoint _from, GroundPoint _to);

// The bank in rad, right wing down is positive. The caller limits it. The roll time is how long
// this glider needs to reach a bank.
float GuideTo(const Estimator* _e, GroundPoint _to, float _rollTime);
float GuideCircle(const Estimator* _e, GroundPoint _centre, float _radius, float _rollTime); // clockwise

// To follow a line, fly to this point. It moves along the line, ahead of the glider.
GroundPoint GuideAim(const Estimator* _e, GroundPoint _from, GroundPoint _to);

// The direction in rad to a point, over the ground.
float GuideCourse(const Estimator* _e, GroundPoint _to);

// The heading in rad that makes the glider move along this course over the ground, in the present wind.
float GuideHeading(const Estimator* _e, float _course);

// Whether the glider moves towards this point, give or take an angle in rad.
bool GuideFaces(const Estimator* _e, GroundPoint _to, float _within);

// Whether the glider has reached the end of this leg, or flown past it.
bool GuideLegDone(const Estimator* _e, GroundPoint _from, GroundPoint _to);

#endif
