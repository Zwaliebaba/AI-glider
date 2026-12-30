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

enum
{
  ScanSectors = 40,
  MapCells = 72
};

#define SCAN_RANGE 60.0f // m, the camera does not look for anything further away
#define MAP_CELL 2.0f    // m

// rad. In a steeper turn the glider flies into a part that the camera has not shown yet. It only does
// that to get out of the way of an obstacle.
#define CAMERA_BANK (17 * FLIGHT_PI / 180)

typedef enum
{
  SectorUnknown, // outside the picture
  SectorFree,    // nothing as high as the glider within the scan range
  SectorBlocked
} SectorState;

typedef struct
{
  uint8_t state;  // SectorState
  float from, to; // m, the obstacle starts somewhere between these
  bool footSeen;  // otherwise its foot is below the picture, and it may be even closer
} Sector;

// What the vision computer sends for each picture. The sectors run from left to right.
typedef struct
{
  uint32_t takenMs;
  bool canSee;                     // false in fog, dusk or low sun
  GroundPoint at;                  // where the glider was
  float firstBearing, sectorWidth; // rad; the bearing is the left edge of the first sector
  Sector sector[ScanSectors];
} ObstacleScan;

typedef struct
{
  int8_t cell[MapCells][MapCells]; // above zero: probably an obstacle, below zero: probably free
  int north, east;                 // lowest cell inside the map, counted from the starting point
  bool started;
  uint32_t seenMs; // when the last useful picture was taken
} ObstacleMap;

void ObstaclesInit(ObstacleMap* _map);
void ObstaclesScan(ObstacleMap* _map, const ObstacleScan* _scan);

// Whether the camera has ever worked, and whether it has during the last second.
bool ObstaclesCamera(const ObstacleMap* _map);
bool ObstaclesCanSee(const ObstacleMap* _map, uint32_t _nowMs);

// Metres from this point to the nearest obstacle, or a large number.
float ObstaclesRoom(const ObstacleMap* _map, GroundPoint _at);

// The path the autopilot would fly without obstacles.
typedef struct
{
  bool straight; // turn to the course and then fly straight on. Otherwise keep the bank
  float course;  // rad, over the ground
  float bank;    // rad, also says which way round it turns to the course
  bool now;      // must turn now, because of the border
} WantedPath;

typedef struct
{
  bool needed;    // the wanted path is blocked
  float bank;     // rad, what to fly instead
  float freeTime; // s until the chosen path comes too close to an obstacle
  float seenTime; // s until it leaves the part that the camera has seen
} Detour;

enum
{
  DetourPathsPerStep = 11 // the 51 choices then take five steps
};

// How the glider flies when a path begins.
typedef struct
{
  GroundPoint at;
  float yaw, roll;           // rad
  float airspeed;            // m/s
  float windNorth, windEast; // m/s
  float rollRate;            // rad/s
} PathStart;

// Trying every way around takes longer than one control step may last, so that is spread over several.
// Meanwhile new pictures change the map, so the search keeps its own copy: all choices are then judged alike.
typedef struct
{
  bool busy;
  int next; // choice
  ObstacleMap map;
  PathStart start;
  float heading;             // rad, of the wanted path
  float maxBank, bankBefore; // rad
  float lowest;              // cost of the best choice until now, and what it was:
  float turn, bank;          // rad
  float freeTime, seenTime;  // s
} DetourSearch;

// Tries the wanted path. Returns true with the answer if that path will do. Otherwise it starts a search, and
// the detour keeps the previous answer until DetourContinue has finished. The mission may be null. Its border
// counts as an obstacle, but trees count for more.
bool DetourStart(DetourSearch* _s, const ObstacleMap* _map, const Mission* _mission, const Estimator* _e, const ControlConfig* _config,
                 const WantedPath* _wanted, Detour* _detour);

// Tries a few ways around. Call it once in every control step while the search is busy. Returns true when it
// has the answer.
bool DetourContinue(DetourSearch* _s, const Mission* _mission, const Estimator* _e, Detour* _detour);

#endif
