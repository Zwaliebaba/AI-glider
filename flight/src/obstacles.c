#include "flight/obstacles.h"

#include <string.h>

// The numbers below were chosen by flying in simulated woods (simulator/tests/obstacle_study.cpp).
static const int HIT = 24, SURE = 100;    // how much one picture changes a cell, and the most it can hold
static const int MISS = 10, MISS_FAR = 3; // far away the camera overlooks more
static const int BLOCKED = 40;            // two pictures that agree
static const float FAR = 30;              // m
static const float HERE = 5;              // m, so close around the glider there is nothing
static const float LEAST_DEPTH = 3;       // m that an obstacle at least fills
static const uint32_t BLIND_AFTER_MS = 1000;

static const float DT = 0.25f;                       // s
static const float LOOK_AHEAD = 7;                   // s
static const float ESCAPE = 3;                       // s, an obstacle closer than this leaves no time to choose
static const float SEEN_AHEAD = 4;                   // s, prefers paths of which the camera has seen this much
static const float SEEN_LEAST = 3;                   // s, looks for another path if it has seen less than this
static const float WIDEST = 0.5f;                    // share of the bank in a turn into what the camera has not seen
static const float ROOM = 3.5f;                      // m from the glider to the middle of an obstacle's cell
static const float WISHED_ROOM = 6;                  // m, if there is a choice
static const float BORDER_ROOM = 5;                  // m
static const float UNSEEN_COST = 4, CHANGE_COST = 1; // a path that ends at a tree costs 1 to 13
static const float FASTER_IN_TURN = 1.15f;           // the autopilot flies faster in a turn
static const float TURN_STEP = 15 * FLIGHT_PI / 180;
enum
{
  Turns = 12
}; // to each side

void ObstaclesInit(ObstacleMap* _map)
{
  memset(_map, 0, sizeof *_map);
}

static int CellOf(float _metres)
{
  return (int)floorf(_metres / MAP_CELL);
}

static int Around(int _cell)
{
  const int rest = _cell % MapCells;
  return rest < 0 ? rest + MapCells : rest;
}

static bool Inside(const ObstacleMap* _map, int _north, int _east)
{
  return _north >= _map->north && _north < _map->north + MapCells && _east >= _map->east && _east < _map->east + MapCells;
}

// Keeps the glider in the middle. Cells keep their place in memory; the ones that enter are emptied.
static void MoveMap(ObstacleMap* _map, GroundPoint _to)
{
  const int north = CellOf(_to.north) - MapCells / 2, east = CellOf(_to.east) - MapCells / 2;
  const int oldNorth = _map->north, oldEast = _map->east;
  if (_map->started && north == oldNorth && east == oldEast)
    return;
  for (int i = north; i < north + MapCells; ++i)
  {
    for (int j = east; j < east + MapCells; ++j)
    {
      const bool known = _map->started && i >= oldNorth && i < oldNorth + MapCells && j >= oldEast && j < oldEast + MapCells;
      if (!known)
        _map->cell[Around(i)][Around(j)] = 0;
    }
  }
  _map->north = north;
  _map->east = east;
}

// The sector in which a cell lies, or -1. Also returns how far away its middle is.
static int SectorOf(const ObstacleScan* _scan, GroundPoint _ahead, int _north, int _east, float* _range)
{
  const float dn = ((float)_north + 0.5f) * MAP_CELL - _scan->at.north, de = ((float)_east + 0.5f) * MAP_CELL - _scan->at.east;
  *_range = sqrtf(dn * dn + de * de);
  if (*_range > SCAN_RANGE || dn * _ahead.north + de * _ahead.east < 0)
    return -1;
  const float turned = WrapAngle(atan2f(de, dn) - _scan->firstBearing);
  const int sector = (int)floorf(turned / _scan->sectorWidth);
  return sector < ScanSectors ? sector : -1;
}

static float EndOf(const Sector* _s)
{
  return fmaxf(_s->to, _s->from + LEAST_DEPTH);
}

// How much one picture changes what the map holds about a cell in this sector.
static int ChangeOf(const Sector* _s, float _range, int _value, bool _known)
{
  if (_s->state == SectorUnknown)
    return 0;
  if (_s->state == SectorBlocked && _range > _s->from - MAP_CELL / 2)
  {
    if (_range > EndOf(_s) + MAP_CELL / 2)
      return 0;
    // Without its foot the distance is only a guess. An obstacle that is on the map stays where it is.
    return _s->footSeen || !_known || _value > 0 ? HIT : 0;
  }
  if (_s->state == SectorBlocked && !_s->footSeen)
    return 0;
  if (_range < FAR)
    return -MISS;
  // Not finding anything far away does not prove that it is free.
  return _value > 0 ? -MISS_FAR : 0;
}

void ObstaclesScan(ObstacleMap* _map, const ObstacleScan* _scan)
{
  if (!isfinite(_scan->at.north) || !isfinite(_scan->at.east))
    return;
  if (!_scan->canSee)
    return;
  MoveMap(_map, _scan->at);
  _map->started = true;
  _map->seenMs = _scan->takenMs;
  bool known[ScanSectors] = {false}; // whether the map already holds what this sector shows
  float range;
  const float middle = _scan->firstBearing + _scan->sectorWidth * ScanSectors / 2;
  const GroundPoint ahead = {cosf(middle), sinf(middle)};
  for (int i = _map->north; i < _map->north + MapCells; ++i)
  {
    for (int j = _map->east; j < _map->east + MapCells; ++j)
    {
      if (_map->cell[Around(i)][Around(j)] < BLOCKED)
        continue;
      const int sector = SectorOf(_scan, ahead, i, j, &range);
      if (sector >= 0 && range < EndOf(&_scan->sector[sector]))
        known[sector] = true;
    }
  }
  for (int i = _map->north; i < _map->north + MapCells; ++i)
  {
    for (int j = _map->east; j < _map->east + MapCells; ++j)
    {
      int8_t* cell = &_map->cell[Around(i)][Around(j)];
      const int sector = SectorOf(_scan, ahead, i, j, &range);
      // Where the glider flies there is no obstacle.
      if (range < HERE && *cell == 0)
        *cell = (int8_t)-MISS;
      if (sector < 0)
        continue;
      const int value = *cell + ChangeOf(&_scan->sector[sector], range, *cell, known[sector]);
      *cell = (int8_t)(value > SURE ? SURE : value < -SURE / 2 ? -SURE / 2 : value);
    }
  }
}

bool ObstaclesCamera(const ObstacleMap* _map)
{
  return _map->started;
}

bool ObstaclesCanSee(const ObstacleMap* _map, uint32_t _nowMs)
{
  return _map->started && _nowMs - _map->seenMs < BLIND_AFTER_MS;
}

float ObstaclesRoom(const ObstacleMap* _map, GroundPoint _at)
{
  const int reach = (int)(WISHED_ROOM / MAP_CELL) + 1;
  const int north = CellOf(_at.north), east = CellOf(_at.east);
  float nearest = 1e6f;
  if (!_map->started)
    return nearest;
  for (int i = north - reach; i <= north + reach; ++i)
  {
    for (int j = east - reach; j <= east + reach; ++j)
    {
      if (!Inside(_map, i, j) || _map->cell[Around(i)][Around(j)] < BLOCKED)
        continue;
      const float dn = ((float)i + 0.5f) * MAP_CELL - _at.north, de = ((float)j + 0.5f) * MAP_CELL - _at.east;
      nearest = fminf(nearest, dn * dn + de * de);
    }
  }
  return nearest < 1e6f ? sqrtf(nearest) : nearest;
}

static bool Seen(const ObstacleMap* _map, GroundPoint _at)
{
  const int north = CellOf(_at.north), east = CellOf(_at.east);
  return Inside(_map, north, east) && _map->cell[Around(north)][Around(east)] != 0;
}

typedef struct
{
  float freeTime;   // s until it is too close to an obstacle
  float borderTime; // s until it leaves the area
  float closeTime;  // s that it is too close, of the next seconds
  float seenTime;   // s until it enters a part that the camera has not seen
  float room;       // m, the least on the way
} Path;

// The bank for a turn of this angle, which rolls level in time.
static float BankForTurn(float _turn, float _roll, float _airspeed, float _rollRate, float _maxBank)
{
  const float whileRolling = FLIGHT_GRAVITY * tanf(_roll) / _airspeed * fabsf(_roll) / _rollRate / 2;
  return Limit(2 * (_turn - whileRolling), -_maxBank, _maxBank);
}

static float SpeedInTurn(const Estimator* _e)
{
  const float faster = fmaxf(FASTER_IN_TURN * sqrtf(cosf(Limit(_e->roll, -1, 1))), 1);
  return faster * fmaxf(EstimatorAirspeedNow(_e), 4);
}

static float RollRateOf(float _rollTime)
{
  return Radians(20) / _rollTime;
}

// Follows the flight step by step. Either turns by an angle and flies straight on, or keeps a bank.
static Path FlyPath(const ObstacleMap* _map, const Mission* _mission, const Estimator* _e, float _rollTime, float _bank, bool _stops,
                    float _turn)
{
  const float airspeed = SpeedInTurn(_e), rollRate = RollRateOf(_rollTime);
  GroundPoint at = GuidePosition(_e);
  float roll = Limit(_e->roll, -1, 1), turned = 0;
  Path path = {LOOK_AHEAD, LOOK_AHEAD, 0, LOOK_AHEAD, WISHED_ROOM};
  // Already too close: any way that leads away is a good one.
  const float least = fminf(ROOM, ObstaclesRoom(_map, at) - 0.3f);
  // Outside the area every way that leads back is a good one.
  const float border = _mission ? fminf(BORDER_ROOM, AreaRoom(_mission, at) - 0.3f) : 0;
  for (float time = DT; time <= LOOK_AHEAD; time += DT)
  {
    const float goal = _stops ? BankForTurn(_turn - turned, roll, airspeed, rollRate, _bank) : _bank;
    roll += Limit(goal - roll, -rollRate * DT, rollRate * DT);
    turned += FLIGHT_GRAVITY * tanf(roll) / airspeed * DT;
    at.north += (airspeed * cosf(_e->yaw + turned) + _e->state.windNorth) * DT;
    at.east += (airspeed * sinf(_e->yaw + turned) + _e->state.windEast) * DT;
    const float room = ObstaclesRoom(_map, at);
    path.room = fminf(path.room, room);
    if (_mission && path.borderTime >= LOOK_AHEAD && AreaRoom(_mission, at) < border)
      path.borderTime = time;
    if (path.seenTime >= LOOK_AHEAD && !Seen(_map, at))
      path.seenTime = time;
    if (room < least && path.freeTime >= LOOK_AHEAD)
      path.freeTime = time;
    if (room < ROOM)
      path.closeTime += DT;
    if (path.freeTime < LOOK_AHEAD && time > ESCAPE)
      break;
  }
  return path;
}

static float Cost(const Path* _path)
{
  float total = 0.6f * (WISHED_ROOM - _path->room) / (WISHED_ROOM - ROOM);
  if (_path->freeTime < LOOK_AHEAD)
    total += 1 + 12 * (1 - _path->freeTime / LOOK_AHEAD);
  // With no way out, the one that gets away soonest.
  if (_path->freeTime < ESCAPE)
    total += 5 * _path->closeTime;
  if (_path->seenTime < SEEN_AHEAD)
    total += UNSEEN_COST * (1 - _path->seenTime / SEEN_AHEAD);
  if (_path->borderTime < LOOK_AHEAD)
    total += 1 + 4 * (1 - _path->borderTime / LOOK_AHEAD);
  return total;
}

Detour ObstaclesDetour(const ObstacleMap* _map, const Mission* _mission, const Estimator* _e, const ControlConfig* _config,
                       const WantedPath* _wanted, const Detour* _before)
{
  const float rollTime = _config->rollTime, maxBank = _config->maxBank;
  float heading = _e->yaw;
  Path direct;
  if (_wanted->straight)
  {
    heading = GuideHeading(_e, _wanted->course);
    float turn = WrapAngle(heading - _e->yaw);
    if (fabsf(turn) > Radians(60) && turn * _wanted->bank < 0)
      turn += turn < 0 ? 2 * FLIGHT_PI : -2 * FLIGHT_PI;
    direct = FlyPath(_map, _mission, _e, rollTime, fminf(CAMERA_BANK, maxBank), true, turn);
  }
  else
  {
    direct = FlyPath(_map, _mission, _e, rollTime, _wanted->bank, false, 0);
  }
  Detour best = {false, _wanted->bank, direct.freeTime, direct.seenTime};
  if (direct.freeTime >= LOOK_AHEAD && direct.seenTime >= SEEN_LEAST)
    return best;
  if (_wanted->now && direct.freeTime >= LOOK_AHEAD)
  {
    // Nothing in the way, but it would turn faster than the camera can show what is there. The same
    // turn, only wider. Another way could keep it from ever turning around.
    const float share = Limit(direct.seenTime / SEEN_LEAST, WIDEST, 1);
    const float steepest = share * fminf(CAMERA_BANK, maxBank);
    best.bank = Limit(_wanted->bank, -steepest, steepest);
    return best;
  }
  float lowest = 1e9f, bestTurn = 0, bestBank = maxBank;
  for (int i = -2 * Turns - 1; i <= 2 * Turns + 1; ++i)
  {
    // Every turn is tried gently and steeply.
    const bool steep = i % 2 != 0;
    const float turn = (float)(i / 2) * TURN_STEP, bank = steep ? maxBank : fminf(CAMERA_BANK, maxBank);
    const Path path = FlyPath(_map, _mission, _e, rollTime, bank, true, turn);
    float total = Cost(&path) + 2 * fabsf(WrapAngle(_e->yaw + turn - heading)) / FLIGHT_PI;
    // Changing its mind halfway costs more than either way.
    if (_before->bank * turn < 0)
      total += CHANGE_COST * fabsf(_before->bank) / maxBank;
    if (total < lowest)
    {
      lowest = total;
      bestTurn = turn;
      bestBank = bank;
      best.freeTime = path.freeTime;
      best.seenTime = path.seenTime;
    }
  }
  best.needed = true;
  best.bank = BankForTurn(bestTurn, Limit(_e->roll, -1, 1), SpeedInTurn(_e), RollRateOf(rollTime), bestBank);
  return best;
}
