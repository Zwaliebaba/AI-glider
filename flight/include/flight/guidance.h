// Finds the bank that brings the glider somewhere: along a route, around a point, or back into
// the area where it may fly. Positions are metres north and east of the starting point.
#ifndef FLIGHT_GUIDANCE_H
#define FLIGHT_GUIDANCE_H

#include <stdbool.h>

#include "flight/estimator.h"

enum { ROUTE_POINTS = 16, AREA_CORNERS = 8 };

typedef struct {
    float north, east;  // m
} GroundPoint;

typedef struct {
    GroundPoint at;
    float height;  // m above the starting point
} Waypoint;

// Everything the pilot prepares before the flight.
typedef struct {
    Waypoint route[ROUTE_POINTS];  // flown in this order, again and again
    int route_count;               // may be zero
    GroundPoint area[AREA_CORNERS];  // clockwise seen from above, without inward corners
    int area_count;                  // at least three
    Waypoint home;                   // centre of the waiting circle; keep it away from people
} Mission;

#define HOME_RADIUS 30.0f       // m
#define ROUTE_TO_BORDER 50.0f   // m, room to turn; the waiting circle needs as much

// Whether the area has a usable shape and everything else lies well inside it.
bool mission_valid(const Mission *mission, float min_height, float max_height);

// Metres to the nearest border. Negative outside the area.
float area_room(const Mission *mission, GroundPoint at);

// The better of a left and a right turn, and the room if the glider turns now or flies straight on.
typedef struct {
    float room;  // m, the least in the next seconds. Negative: it will cross the border
    float bank;  // rad
} WayOut;
WayOut guide_way_out(const Mission *mission, const Estimator *e, float bank, float roll_time);

GroundPoint guide_position(const Estimator *e);
float guide_distance(GroundPoint from, GroundPoint to);

// The bank in rad, right wing down is positive. The caller limits it. The roll time is how long
// this glider needs to reach a bank.
float guide_to(const Estimator *e, GroundPoint to, float roll_time);
float guide_circle(const Estimator *e, GroundPoint centre, float radius, float roll_time);  // clockwise

// To follow a line, fly to this point. It moves along the line, ahead of the glider.
GroundPoint guide_aim(const Estimator *e, GroundPoint from, GroundPoint to);

// The direction in rad to a point, over the ground.
float guide_course(const Estimator *e, GroundPoint to);

// The heading in rad that makes the glider move along this course over the ground, in the present wind.
float guide_heading(const Estimator *e, float course);

// Whether the glider moves towards this point, give or take an angle in rad.
bool guide_faces(const Estimator *e, GroundPoint to, float within);

// Whether the glider has reached the end of this leg, or flown past it.
bool guide_leg_done(const Estimator *e, GroundPoint from, GroundPoint to);

#endif
