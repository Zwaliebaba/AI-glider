#include "flight/obstacles.h"

#include <string.h>

// The numbers below were chosen by flying in simulated woods (simulator/tests/obstacle_study.cpp).
static const int HIT = 24, SURE = 100;     // how much one picture changes a cell, and the most it can hold
static const int MISS = 10, MISS_FAR = 3;  // far away the camera overlooks more
static const int BLOCKED = 40;             // two pictures that agree
static const float FAR = 30;               // m
static const float HERE = 5;               // m, so close around the glider there is nothing
static const float LEAST_DEPTH = 3;        // m that an obstacle at least fills
static const uint32_t BLIND_AFTER_MS = 1000;

static const float DT = 0.25f;                        // s
static const float LOOK_AHEAD = 7;                    // s
static const float ESCAPE = 3;                        // s, an obstacle closer than this leaves no time to choose
static const float SEEN_AHEAD = 4;                    // s, prefers paths of which the camera has seen this much
static const float SEEN_LEAST = 3;                    // s, looks for another path if it has seen less than this
static const float WIDEST = 0.5f;                     // share of the bank in a turn into what the camera has not seen
static const float ROOM = 3.5f;                       // m from the glider to the middle of an obstacle's cell
static const float WISHED_ROOM = 6;                   // m, if there is a choice
static const float BORDER_ROOM = 5;                   // m
static const float UNSEEN_COST = 4, CHANGE_COST = 1;  // a path that ends at a tree costs 1 to 13
static const float FASTER_IN_TURN = 1.15f;            // the autopilot flies faster in a turn
static const float TURN_STEP = 15 * FLIGHT_PI / 180;
enum { TURNS = 12 };  // to each side

void obstacles_init(ObstacleMap *map) { memset(map, 0, sizeof *map); }

static int cell_of(float metres) { return (int)floorf(metres / MAP_CELL); }

static int around(int cell) {
    const int rest = cell % MAP_CELLS;
    return rest < 0 ? rest + MAP_CELLS : rest;
}

static bool inside(const ObstacleMap *map, int north, int east) {
    return north >= map->north && north < map->north + MAP_CELLS && east >= map->east && east < map->east + MAP_CELLS;
}

// Keeps the glider in the middle. Cells keep their place in memory; the ones that enter are emptied.
static void move_map(ObstacleMap *map, GroundPoint to) {
    const int north = cell_of(to.north) - MAP_CELLS / 2, east = cell_of(to.east) - MAP_CELLS / 2;
    const int old_north = map->north, old_east = map->east;
    if (map->started && north == old_north && east == old_east) return;
    for (int i = north; i < north + MAP_CELLS; ++i) {
        for (int j = east; j < east + MAP_CELLS; ++j) {
            const bool known = map->started && i >= old_north && i < old_north + MAP_CELLS && j >= old_east && j < old_east + MAP_CELLS;
            if (!known) map->cell[around(i)][around(j)] = 0;
        }
    }
    map->north = north;
    map->east = east;
}

// The sector in which a cell lies, or -1. Also returns how far away its middle is.
static int sector_of(const ObstacleScan *scan, GroundPoint ahead, int north, int east, float *range) {
    const float dn = ((float)north + 0.5f) * MAP_CELL - scan->at.north, de = ((float)east + 0.5f) * MAP_CELL - scan->at.east;
    *range = sqrtf(dn * dn + de * de);
    if (*range > SCAN_RANGE || dn * ahead.north + de * ahead.east < 0) return -1;
    const float turned = wrap_angle(atan2f(de, dn) - scan->first_bearing);
    const int sector = (int)floorf(turned / scan->sector_width);
    return sector < SCAN_SECTORS ? sector : -1;
}

static float end_of(const Sector *s) { return fmaxf(s->to, s->from + LEAST_DEPTH); }

// How much one picture changes what the map holds about a cell in this sector.
static int change_of(const Sector *s, float range, int value, bool known) {
    if (s->state == SECTOR_UNKNOWN) return 0;
    if (s->state == SECTOR_BLOCKED && range > s->from - MAP_CELL / 2) {
        if (range > end_of(s) + MAP_CELL / 2) return 0;
        // Without its foot the distance is only a guess. An obstacle that is on the map stays where it is.
        return s->foot_seen || !known || value > 0 ? HIT : 0;
    }
    if (s->state == SECTOR_BLOCKED && !s->foot_seen) return 0;
    if (range < FAR) return -MISS;
    // Not finding anything far away does not prove that it is free.
    return value > 0 ? -MISS_FAR : 0;
}

void obstacles_scan(ObstacleMap *map, const ObstacleScan *scan) {
    if (!isfinite(scan->at.north) || !isfinite(scan->at.east)) return;
    if (!scan->can_see) return;
    move_map(map, scan->at);
    map->started = true;
    map->seen_ms = scan->taken_ms;
    bool known[SCAN_SECTORS] = {false};  // whether the map already holds what this sector shows
    float range;
    const float middle = scan->first_bearing + scan->sector_width * SCAN_SECTORS / 2;
    const GroundPoint ahead = {cosf(middle), sinf(middle)};
    for (int i = map->north; i < map->north + MAP_CELLS; ++i) {
        for (int j = map->east; j < map->east + MAP_CELLS; ++j) {
            if (map->cell[around(i)][around(j)] < BLOCKED) continue;
            const int sector = sector_of(scan, ahead, i, j, &range);
            if (sector >= 0 && range < end_of(&scan->sector[sector])) known[sector] = true;
        }
    }
    for (int i = map->north; i < map->north + MAP_CELLS; ++i) {
        for (int j = map->east; j < map->east + MAP_CELLS; ++j) {
            int8_t *cell = &map->cell[around(i)][around(j)];
            const int sector = sector_of(scan, ahead, i, j, &range);
            // Where the glider flies there is no obstacle.
            if (range < HERE && *cell == 0) *cell = (int8_t)-MISS;
            if (sector < 0) continue;
            const int value = *cell + change_of(&scan->sector[sector], range, *cell, known[sector]);
            *cell = (int8_t)(value > SURE ? SURE : value < -SURE / 2 ? -SURE / 2 : value);
        }
    }
}

bool obstacles_camera(const ObstacleMap *map) { return map->started; }

bool obstacles_can_see(const ObstacleMap *map, uint32_t now_ms) {
    return map->started && now_ms - map->seen_ms < BLIND_AFTER_MS;
}

float obstacles_room(const ObstacleMap *map, GroundPoint at) {
    const int reach = (int)(WISHED_ROOM / MAP_CELL) + 1;
    const int north = cell_of(at.north), east = cell_of(at.east);
    float nearest = 1e6f;
    if (!map->started) return nearest;
    for (int i = north - reach; i <= north + reach; ++i) {
        for (int j = east - reach; j <= east + reach; ++j) {
            if (!inside(map, i, j) || map->cell[around(i)][around(j)] < BLOCKED) continue;
            const float dn = ((float)i + 0.5f) * MAP_CELL - at.north, de = ((float)j + 0.5f) * MAP_CELL - at.east;
            nearest = fminf(nearest, dn * dn + de * de);
        }
    }
    return nearest < 1e6f ? sqrtf(nearest) : nearest;
}

static bool seen(const ObstacleMap *map, GroundPoint at) {
    const int north = cell_of(at.north), east = cell_of(at.east);
    return inside(map, north, east) && map->cell[around(north)][around(east)] != 0;
}

typedef struct {
    float free_time;    // s until it is too close to an obstacle
    float border_time;  // s until it leaves the area
    float close_time;   // s that it is too close, of the next seconds
    float seen_time;    // s until it enters a part that the camera has not seen
    float room;         // m, the least on the way
} Path;

// The bank for a turn of this angle, which rolls level in time.
static float bank_for_turn(float turn, float roll, float airspeed, float roll_rate, float max_bank) {
    const float while_rolling = FLIGHT_GRAVITY * tanf(roll) / airspeed * fabsf(roll) / roll_rate / 2;
    return limit(2 * (turn - while_rolling), -max_bank, max_bank);
}

static float speed_in_turn(const Estimator *e) {
    const float faster = fmaxf(FASTER_IN_TURN * sqrtf(cosf(limit(e->roll, -1, 1))), 1);
    return faster * fmaxf(estimator_airspeed_now(e), 4);
}

static float roll_rate_of(float roll_time) { return radians(20) / roll_time; }

// Follows the flight step by step. Either turns by an angle and flies straight on, or keeps a bank.
static Path fly_path(const ObstacleMap *map, const Mission *mission, const Estimator *e, float roll_time, float bank,
                     bool stops, float turn) {
    const float airspeed = speed_in_turn(e), roll_rate = roll_rate_of(roll_time);
    GroundPoint at = guide_position(e);
    float roll = limit(e->roll, -1, 1), turned = 0;
    Path path = {LOOK_AHEAD, LOOK_AHEAD, 0, LOOK_AHEAD, WISHED_ROOM};
    // Already too close: any way that leads away is a good one.
    const float least = fminf(ROOM, obstacles_room(map, at) - 0.3f);
    // Outside the area every way that leads back is a good one.
    const float border = mission ? fminf(BORDER_ROOM, area_room(mission, at) - 0.3f) : 0;
    for (float time = DT; time <= LOOK_AHEAD; time += DT) {
        const float goal = stops ? bank_for_turn(turn - turned, roll, airspeed, roll_rate, bank) : bank;
        roll += limit(goal - roll, -roll_rate * DT, roll_rate * DT);
        turned += FLIGHT_GRAVITY * tanf(roll) / airspeed * DT;
        at.north += (airspeed * cosf(e->yaw + turned) + e->state.wind_north) * DT;
        at.east += (airspeed * sinf(e->yaw + turned) + e->state.wind_east) * DT;
        const float room = obstacles_room(map, at);
        path.room = fminf(path.room, room);
        if (mission && path.border_time >= LOOK_AHEAD && area_room(mission, at) < border) path.border_time = time;
        if (path.seen_time >= LOOK_AHEAD && !seen(map, at)) path.seen_time = time;
        if (room < least && path.free_time >= LOOK_AHEAD) path.free_time = time;
        if (room < ROOM) path.close_time += DT;
        if (path.free_time < LOOK_AHEAD && time > ESCAPE) break;
    }
    return path;
}

static float cost(const Path *path) {
    float total = 0.6f * (WISHED_ROOM - path->room) / (WISHED_ROOM - ROOM);
    if (path->free_time < LOOK_AHEAD) total += 1 + 12 * (1 - path->free_time / LOOK_AHEAD);
    // With no way out, the one that gets away soonest.
    if (path->free_time < ESCAPE) total += 5 * path->close_time;
    if (path->seen_time < SEEN_AHEAD) total += UNSEEN_COST * (1 - path->seen_time / SEEN_AHEAD);
    if (path->border_time < LOOK_AHEAD) total += 1 + 4 * (1 - path->border_time / LOOK_AHEAD);
    return total;
}

Detour obstacles_detour(const ObstacleMap *map, const Mission *mission, const Estimator *e,
                        const ControlConfig *config, const WantedPath *wanted, const Detour *before) {
    const float roll_time = config->roll_time, max_bank = config->max_bank;
    float heading = e->yaw;
    Path direct;
    if (wanted->straight) {
        heading = guide_heading(e, wanted->course);
        float turn = wrap_angle(heading - e->yaw);
        if (fabsf(turn) > radians(60) && turn * wanted->bank < 0) turn += turn < 0 ? 2 * FLIGHT_PI : -2 * FLIGHT_PI;
        direct = fly_path(map, mission, e, roll_time, fminf(CAMERA_BANK, max_bank), true, turn);
    } else {
        direct = fly_path(map, mission, e, roll_time, wanted->bank, false, 0);
    }
    Detour best = {false, wanted->bank, direct.free_time, direct.seen_time};
    if (direct.free_time >= LOOK_AHEAD && direct.seen_time >= SEEN_LEAST) return best;
    if (wanted->now && direct.free_time >= LOOK_AHEAD) {
        // Nothing in the way, but it would turn faster than the camera can show what is there. The same
        // turn, only wider. Another way could keep it from ever turning around.
        const float share = limit(direct.seen_time / SEEN_LEAST, WIDEST, 1);
        const float steepest = share * fminf(CAMERA_BANK, max_bank);
        best.bank = limit(wanted->bank, -steepest, steepest);
        return best;
    }
    float lowest = 1e9f, best_turn = 0, best_bank = max_bank;
    for (int i = -2 * TURNS - 1; i <= 2 * TURNS + 1; ++i) {
        // Every turn is tried gently and steeply.
        const bool steep = i % 2 != 0;
        const float turn = (float)(i / 2) * TURN_STEP, bank = steep ? max_bank : fminf(CAMERA_BANK, max_bank);
        const Path path = fly_path(map, mission, e, roll_time, bank, true, turn);
        float total = cost(&path) + 2 * fabsf(wrap_angle(e->yaw + turn - heading)) / FLIGHT_PI;
        // Changing its mind halfway costs more than either way.
        if (before->bank * turn < 0) total += CHANGE_COST * fabsf(before->bank) / max_bank;
        if (total < lowest) {
            lowest = total;
            best_turn = turn;
            best_bank = bank;
            best.free_time = path.free_time;
            best.seen_time = path.seen_time;
        }
    }
    best.needed = true;
    best.bank = bank_for_turn(best_turn, limit(e->roll, -1, 1), speed_in_turn(e), roll_rate_of(roll_time), best_bank);
    return best;
}
