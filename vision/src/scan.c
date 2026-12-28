#include "vision/scan.h"

#include "flight/vector.h"

// Slopes are heights divided by level distances: 0 is the horizon and 1 is 45 degrees up.
static const float STEP = 0.014f;  // between looks, up and down
static const float HIGHEST = 0.55f, LOWEST = -0.85f;
static const float FURTHEST_FOOT = -0.07f;  // closer to the horizon the distance means nothing
static const float HIDDEN_FOOT = 0.6f;      // it may be this much closer if its foot is below the picture
static const float PASS_ABOVE = 3;          // m, anything that stays this far below the glider is no obstacle
static const float CROWN = 2.5f;            // m, how high above the ground leaves may start
static const float CROWN_RADIUS = 5;        // m, how far leaves may reach from their trunk

enum {
    LOOKS = 2,  // per sector, side by side
    DIRECTIONS = SCAN_SECTORS * LOOKS,
    PIECES = 6  // more obstacles above each other than this are not kept
};

// The class at this slope above a level direction, or -1 outside the picture. Body axes.
static int look(const ClassPicture *p, Vec3f ahead, Vec3f up, float slope) {
    const Vec3f body = vec3f_add(ahead, vec3f_scale(up, slope));
    if (body.x < 0.1f) return -1;
    const float across = body.y / body.x / p->half_width, down = body.z / body.x / p->half_height;
    if (fabsf(across) >= 1 || fabsf(down) >= 1) return -1;
    const int column = (int)((across + 1) / 2 * (float)p->width), row = (int)((down + 1) / 2 * (float)p->height);
    return p->classes[row * p->width + column];
}

// An obstacle between two slopes. Its foot may lie below the edge of the picture.
static Sector place(float top, float bottom, bool foot_seen, float height) {
    Sector s = {SECTOR_FREE, SCAN_RANGE, SCAN_RANGE, foot_seen};
    if (bottom > FURTHEST_FOOT) return s;
    const float down = -bottom;
    // Between the foot of a trunk and the lowest leaves.
    s.to = height / down;
    s.from = foot_seen ? fmaxf(height - CROWN, 1) / down : HIDDEN_FOOT * s.to;
    if (s.from > SCAN_RANGE || s.to * top < -PASS_ABOVE) return s;
    s.state = SECTOR_BLOCKED;
    return s;
}

// A piece of obstacle in one direction, between two slopes.
typedef struct {
    float top, bottom;
} Piece;

typedef struct {
    Sector sector;  // the nearest obstacle
    int nearest;    // its piece
    int count;
    Piece piece[PIECES];
} Direction;

static void add_piece(Direction *d, Piece piece, bool foot_seen, float height) {
    if (d->count == PIECES) return;
    const Sector s = place(piece.top, piece.bottom, foot_seen, height);
    if (s.state == SECTOR_BLOCKED && s.to <= d->sector.to) {
        d->sector = s;
        d->nearest = d->count;
    }
    d->piece[d->count++] = piece;
}

static void scan_direction(const ClassPicture *p, const Mat3f *attitude, float bearing, float height, Direction *d) {
    d->sector = (Sector){SECTOR_UNKNOWN, SCAN_RANGE, SCAN_RANGE, true};
    d->nearest = d->count = 0;
    const Vec3f ahead = to_body(attitude, vec3f(cosf(bearing), sinf(bearing), 0));
    const Vec3f up = to_body(attitude, vec3f(0, 0, -1));
    Piece piece = {0, 0};
    bool inside = false;
    for (float slope = HIGHEST; slope > LOWEST; slope -= STEP) {
        const int class = look(p, ahead, up, slope);
        if (class == CLASS_OBSTACLE) {
            if (!inside) piece.top = slope;
            piece.bottom = slope - STEP / 2;
            inside = true;
        } else if (inside) {
            add_piece(d, piece, class >= 0, height);
            inside = false;
        }
        // The direction in which it flies must be in the picture, or this says nothing.
        if (class >= 0 && d->sector.state == SECTOR_UNKNOWN && fabsf(slope) < STEP) d->sector.state = SECTOR_FREE;
    }
    if (inside) add_piece(d, piece, false, height);
}

// The piece in this direction that touches the one beside it, or -1.
static int touching(const Direction *d, const Piece *beside) {
    int best = -1;
    float most = 0;
    for (int i = 0; i < d->count; ++i) {
        const float shared = fminf(d->piece[i].top, beside->top) - fmaxf(d->piece[i].bottom, beside->bottom);
        if (shared <= most) continue;
        most = shared;
        best = i;
    }
    return best;
}

// Beside a trunk only the leaves are in the way. They end high above the ground, so on their own they seem much
// further away than they are. Whatever hangs together with a trunk is taken to be as close as the trunk.
static void spread_crown(const Direction *directions, int trunk, float width, Sector *sectors) {
    const Direction *from = &directions[trunk];
    const float reach = CROWN_RADIUS / from->sector.to;
    for (int side = -1; side <= 1; side += 2) {
        const Piece *beside = &from->piece[from->nearest];
        for (int i = trunk + side; i >= 0 && i < DIRECTIONS && fabsf((float)(i - trunk)) * width < reach; i += side) {
            const int next = touching(&directions[i], beside);
            if (next < 0) break;
            beside = &directions[i].piece[next];
            if (beside->top * from->sector.to < -PASS_ABOVE) break;
            if (sectors[i].to > from->sector.to) sectors[i] = from->sector;
        }
    }
}

void scan_picture(const ClassPicture *picture, const CameraPose *pose, ObstacleScan *scan) {
    const Mat3f attitude = quatf_matrix(quatf_from_euler(pose->roll, pose->pitch, pose->yaw));
    const float half = atanf(picture->half_width);
    scan->can_see = true;
    scan->at = pose->at;
    scan->first_bearing = pose->yaw - half;
    scan->sector_width = 2 * half / (float)SCAN_SECTORS;
    const float width = scan->sector_width / (float)LOOKS;
    Direction directions[DIRECTIONS];
    Sector sectors[DIRECTIONS];
    for (int i = 0; i < DIRECTIONS; ++i) {
        const float bearing = scan->first_bearing + ((float)i + 0.5f) * width;
        scan_direction(picture, &attitude, bearing, pose->height, &directions[i]);
        sectors[i] = directions[i].sector;
    }
    for (int i = 0; i < DIRECTIONS; ++i) {
        if (directions[i].sector.state == SECTOR_BLOCKED) spread_crown(directions, i, width, sectors);
    }
    for (int i = 0; i < SCAN_SECTORS; ++i) {
        Sector found = {SECTOR_UNKNOWN, SCAN_RANGE, SCAN_RANGE, true};
        for (int j = 0; j < LOOKS; ++j) {
            const Sector s = sectors[i * LOOKS + j];
            if (s.state > found.state || (s.state == found.state && s.from < found.from)) found = s;
        }
        scan->sector[i] = found;
    }
}
