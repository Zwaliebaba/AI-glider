// Review probe (specialist C). Extension of the flight model's interface so that a wind that is
// not uniform over the aircraft can be tried. Not part of the repository.
#ifndef C_WIND_FIELD_H
#define C_WIND_FIELD_H

#include "sim/aircraft.h"

typedef struct {
    Vec3 wind;        // earth frame, at the centre of gravity (wing, body, thrust)
    Vec3 wind_tail;   // earth frame, at the tail: the gust the wing met l_t/V earlier
    Vec3 gust_rates;  // body frame, rad/s: rotation of the air seen by the wing panels (p_g)
} WindField;

// As aircraft_step(), but the tail panels and the wing panels may see different air.
void aircraft_step_field(Aircraft *aircraft, const Controls *controls, const WindField *field,
                         double dt);

// Ground effect on the wing's induced drag, off by default.
// factor = (16 h/b)^2 / (1 + (16 h/b)^2), h = height of the wing above the ground.
extern int sim_patch_ground_effect;
extern double sim_patch_wing_above_cg;  // m, wing height above the centre of gravity

#endif
