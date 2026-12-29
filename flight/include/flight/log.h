// What the flight log holds. The simulator writes it as text; board 2 will store the same fields
// in its flash memory, so one analysis works for both.
#ifndef FLIGHT_LOG_H
#define FLIGHT_LOG_H

#include "flight/autopilot.h"

enum
{
  FLIGHT_LOG_PERIOD_MS = 50
};

// Receives one field: its name with the unit, its value and how many decimals make sense.
typedef void (*LogField)(void* context, const char* name, float value, int decimals);

// Passes every field on, always in the same order.
void flight_log(const Autopilot* a, LogField field, void* context);

#endif
