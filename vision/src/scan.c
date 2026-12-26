#include "vision/scan.h"

#include "flight/vector.h"

// Slopes are heights divided by level distances: 0 is the horizon and 1 is 45 degrees up.
static const float STEP = 0.014f;  // between looks, up and down
static const float HIGHEST = 0.55f, LOWEST = -0.85f;
static const float FURTHEST_FOOT = -0.07f;  // closer to the horizon the distance means nothing
static const float HIDDEN_FOOT = 0.6f;      // it may be this much closer if its foot is below the picture
static const float PASS_ABOVE = 3;          // m, anything that stays this far below the glider is no obstacle
static const float CROWN = 2.5f;            // m, how high above the ground leaves may start
static const int LOOKS = 2;                 // per sector, side by side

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

static Sector scan_direction(const ClassPicture *p, const Mat3f *attitude, float bearing, float height) {
    Sector nearest = {SECTOR_UNKNOWN, SCAN_RANGE, SCAN_RANGE, true};
    const Vec3f ahead = to_body(attitude, vec3f(cosf(bearing), sinf(bearing), 0));
    const Vec3f up = to_body(attitude, vec3f(0, 0, -1));
    float top = 0, bottom = 0;
    bool inside = false;
    for (float slope = HIGHEST; slope > LOWEST; slope -= STEP) {
        const int class = look(p, ahead, up, slope);
        if (class == CLASS_OBSTACLE) {
            if (!inside) top = slope;
            bottom = slope - STEP / 2;
            inside = true;
        } else if (inside) {
            const Sector s = place(top, bottom, class >= 0, height);
            if (s.state == SECTOR_BLOCKED && s.to <= nearest.to) nearest = s;
            inside = false;
        }
        // The direction in which it flies must be in the picture, or this says nothing.
        if (class >= 0 && nearest.state == SECTOR_UNKNOWN && fabsf(slope) < STEP) nearest.state = SECTOR_FREE;
    }
    if (inside) {
        const Sector s = place(top, bottom, false, height);
        if (s.state == SECTOR_BLOCKED && s.to <= nearest.to) nearest = s;
    }
    return nearest;
}

void scan_picture(const ClassPicture *picture, const CameraPose *pose, ObstacleScan *scan) {
    const Mat3f attitude = quatf_matrix(quatf_from_euler(pose->roll, pose->pitch, pose->yaw));
    const float half = atanf(picture->half_width);
    scan->can_see = true;
    scan->at = pose->at;
    scan->first_bearing = pose->yaw - half;
    scan->sector_width = 2 * half / (float)SCAN_SECTORS;
    for (int i = 0; i < SCAN_SECTORS; ++i) {
        Sector found = {SECTOR_UNKNOWN, SCAN_RANGE, SCAN_RANGE, true};
        for (int j = 0; j < LOOKS; ++j) {
            const float part = ((float)j + 0.5f) / (float)LOOKS;
            const float bearing = scan->first_bearing + ((float)i + part) * scan->sector_width;
            const Sector s = scan_direction(picture, &attitude, bearing, pose->height);
            if (s.state > found.state || (s.state == found.state && s.from < found.from)) found = s;
        }
        scan->sector[i] = found;
    }
}
