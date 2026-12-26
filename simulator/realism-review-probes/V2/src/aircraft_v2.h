#pragma once
#include "sim/aircraft.h"
void v2_aircraft_step(Aircraft *aircraft, const Controls *controls, Vec3 wind, double gust_roll, double dt);
