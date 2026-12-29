// What the flight log holds. The simulator writes it as text; board 2 will store the same fields
// in its flash memory, so one analysis works for both.
#ifndef FLIGHT_LOG_H
#define FLIGHT_LOG_H

#include "flight/autopilot.h"

enum
{
  FlightLogPeriodMs = 50
};

// Receives one field: its name with the unit, its value and how many decimals make sense.
// NOLINTNEXTLINE(bugprone-reserved-identifier): these are parameters, not global names.
typedef void (*LogField)(void* _context, const char* _name, float _value, int _decimals);

// Passes every field on, always in the same order.
void FlightLog(const Autopilot* _a, LogField _field, void* _context);

#endif
