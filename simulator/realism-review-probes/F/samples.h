// Reads the sample files written by params.py and turns a row into the structures of the model.
#ifndef SAMPLES_F_H
#define SAMPLES_F_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "columns.h"
#include "extras_F.h"

enum { MAX_ROWS = 2100 };

typedef struct {
    char label[48];
    double v[COL_COUNT];
} SampleRow;

static int samples_read(const char *path, SampleRow *rows, int limit) {
    FILE *f = fopen(path, "r");
    if (!f) {
        fprintf(stderr, "cannot open %s\n", path);
        exit(2);
    }
    static char line[4096];
    int count = 0;
    if (!fgets(line, sizeof line, f)) exit(2);  // header
    while (count < limit && fgets(line, sizeof line, f)) {
        char *cursor = line;
        char *comma = strchr(cursor, ',');
        if (!comma) continue;
        *comma = 0;
        strncpy(rows[count].label, cursor, sizeof rows[count].label - 1);
        rows[count].label[sizeof rows[count].label - 1] = 0;
        cursor = comma + 1;
        for (int i = 0; i < COL_COUNT; ++i) {
            char *end;
            rows[count].v[i] = strtod(cursor, &end);
            if (end == cursor) {
                fprintf(stderr, "%s: row %d has too few columns\n", path, count);
                exit(2);
            }
            cursor = *end == ',' ? end + 1 : end;
        }
        ++count;
    }
    fclose(f);
    return count;
}

static AircraftConfig samples_config(const SampleRow *r) {
    const double *v = r->v;
    AircraftConfig c;
    memset(&c, 0, sizeof c);
    c.mass = v[COL_MASS];
    c.inertia = vec3(v[COL_IXX], v[COL_IYY], v[COL_IZZ]);
    c.span = v[COL_SPAN];
    c.chord = v[COL_CHORD];
    c.inner_dihedral = deg_to_rad(v[COL_INNER_DIHEDRAL_DEG]);
    c.outer_dihedral = deg_to_rad(v[COL_OUTER_DIHEDRAL_DEG]);
    c.wing_incidence = deg_to_rad(v[COL_WING_INCIDENCE_DEG]);
    c.wing_ahead_of_cg = v[COL_WING_AHEAD_OF_CG];
    c.max_lift = v[COL_MAX_LIFT];
    c.wing_profile_drag = v[COL_WING_PROFILE_DRAG];
    c.body_drag_area = v[COL_BODY_DRAG_AREA];
    c.aileron_effectiveness = v[COL_AILERON_EFFECTIVENESS];
    c.tail_arm = v[COL_TAIL_ARM];
    c.horizontal_tail_area = v[COL_HTAIL_AREA];
    c.vertical_tail_area = v[COL_VTAIL_AREA];
    c.tail_incidence = deg_to_rad(v[COL_TAIL_INCIDENCE_DEG]);
    c.control_effectiveness = v[COL_CONTROL_EFFECTIVENESS];
    c.max_deflection = deg_to_rad(v[COL_MAX_DEFLECTION_DEG]);
    c.static_thrust = v[COL_STATIC_THRUST];
    c.zero_thrust_speed = v[COL_ZERO_THRUST_SPEED];
    c.propeller_diameter = v[COL_PROPELLER_DIAMETER];
    c.drive_efficiency = v[COL_DRIVE_EFFICIENCY];
    c.avionics_power = v[COL_AVIONICS_POWER];
    return c;
}

static ModelExtras samples_extras(const SampleRow *r) {
    const double *v = r->v;
    ModelExtras x = model_extras_default();
    x.wing_zero_lift = deg_to_rad(v[COL_WING_ZERO_LIFT_DEG]);
    x.oswald = v[COL_OSWALD];
    x.wing_cm = v[COL_WING_CM];
    x.wing_slope_factor = v[COL_WING_SLOPE_FACTOR];
    x.htail_slope_factor = v[COL_HTAIL_SLOPE_FACTOR];
    x.vtail_slope_factor = v[COL_VTAIL_SLOPE_FACTOR];
    x.downwash_factor = v[COL_DOWNWASH_FACTOR];
    x.tail_max_lift = v[COL_TAIL_MAX_LIFT];
    x.tail_cd0 = v[COL_TAIL_CD0];
    x.re_exponent = v[COL_RE_EXPONENT];
    x.stall_blend = deg_to_rad(v[COL_STALL_BLEND_DEG]);
    x.plate_gain = v[COL_PLATE_GAIN];
    return x;
}

#endif
