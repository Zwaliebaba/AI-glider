// Remembers where obstacles stand and finds a way around them.
//
// The vision computer reports, for each direction, how far away the nearest obstacle at our height
// is. A turn quickly takes an obstacle out of the picture, so the reports go into a map that moves
// along with the glider. A path is then tried on that map before it is flown.
#ifndef FLIGHT_OBSTACLES_H
#define FLIGHT_OBSTACLES_H

#include <stdbool.h>
#include <stdint.h>

#include "flight/control.h"
#include "flight/guidance.h"

enum { SCAN_SECTORS = 40, MAP_CELLS = 72 };

#define SCAN_RANGE 60.0f  // m, the camera does not look for anything further away
#define MAP_CELL 2.0f     // m

// rad. In a steeper turn the glider flies into a part that the camera has not shown yet. It only does
// that to get out of the way of an obstacle.
#define CAMERA_BANK (17 * FLIGHT_PI / 180)

typedef enum {
    SECTOR_UNKNOWN,  // outside the picture
    SECTOR_FREE,     // nothing as high as the glider within the scan range
    SECTOR_BLOCKED
} SectorState;

typedef struct {
    uint8_t state;   // SectorState
    float from, to;  // m, the obstacle starts somewhere between these
    bool foot_seen;  // otherwise its foot is below the picture, and it may be even closer
} Sector;

// What the vision computer sends for each picture. The sectors run from left to right.
typedef struct {
    uint32_t taken_ms;
    bool can_see;    // false in fog, dusk or low sun
    GroundPoint at;  // where the glider was
    float first_bearing, sector_width;  // rad; the bearing is the left edge of the first sector
    Sector sector[SCAN_SECTORS];
} ObstacleScan;

typedef struct {
    int8_t cell[MAP_CELLS][MAP_CELLS];  // above zero: probably an obstacle, below zero: probably free
    int north, east;                    // lowest cell inside the map, counted from the starting point
    bool started;
    uint32_t seen_ms;  // when the last useful picture was taken
} ObstacleMap;

void obstacles_init(ObstacleMap *map);
void obstacles_scan(ObstacleMap *map, const ObstacleScan *scan);

// Whether the camera has ever worked, and whether it has during the last second.
bool obstacles_camera(const ObstacleMap *map);
bool obstacles_can_see(const ObstacleMap *map, uint32_t now_ms);

// Metres from this point to the nearest obstacle, or a large number.
float obstacles_room(const ObstacleMap *map, GroundPoint at);

// The path the autopilot would fly without obstacles.
typedef struct {
    bool straight;  // turn to the course and then fly straight on. Otherwise keep the bank
    float course;   // rad, over the ground
    float bank;     // rad, also says which way round it turns to the course
    bool now;       // must turn now, because of the border
} WantedPath;

typedef struct {
    bool needed;      // the wanted path is blocked
    float bank;       // rad, what to fly instead
    float free_time;  // s until the chosen path comes too close to an obstacle
    float seen_time;  // s until it leaves the part that the camera has seen
} Detour;

// The mission may be null. Its border counts as an obstacle, but trees count for more. Before is the
// answer of the previous call.
Detour obstacles_detour(const ObstacleMap *map, const Mission *mission, const Estimator *e,
                        const ControlConfig *config, const WantedPath *wanted, const Detour *before);

#endif
