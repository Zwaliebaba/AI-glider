// Live flight data for the pilot: battery, height, airspeed and flight mode go to the radio
// receiver, which sends them to the transmitter.
//
// Only reads the state of the supervisor and never changes it, so nothing here can affect control.
#ifndef SUPERVISOR_TELEMETRY_H
#define SUPERVISOR_TELEMETRY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "supervisor/crsf.h"
#include "supervisor/supervisor.h"

enum
{
  TelemetryPeriodMs = 100, // between two frames; each frame carries one kind of value
  TelemetryStaleMs = 500,  // older values of the flight computer are not sent
  // Types of the telemetry frames, from the CRSF specification of TBS.
  CrsfTypeBattery = 0x08,
  CrsfTypeHeight = 0x09,
  CrsfTypeAirspeed = 0x0A,
  CrsfTypeFlightMode = 0x21
};

// What the autopilot does while it flies.
typedef enum
{
  ReportedNothing,
  ReportedHold,
  ReportedRoute,
  ReportedHome,
  ReportedTurnBack,
  ReportedNoPosition,
  ReportedDescend
} ReportedTask;

// What only the flight computer knows. It travels in channels 7 to 10 of its frame to the
// supervisor, which steering does not use.
typedef struct
{
  bool cellKnown, heightKnown, airspeedKnown;
  int32_t cellMv;      // one cell of the flight battery, 10 to 20470 in steps of 10
  int32_t heightDm;    // 0.1 m above the starting point, -998 to 3094 in steps of 2
  int32_t airspeedDms; // 0.1 m/s, 0 to 2046
  ReportedTask task;
} FlightReport;

void TelemetryPackReport(const FlightReport* _report, uint16_t _raw[CrsfChannels]);
FlightReport TelemetryUnpackReport(const uint16_t _raw[CrsfChannels]);

typedef struct
{
  FlightReport report;
  bool received; // and not too old
  uint16_t counter;
  uint32_t receivedMs, sentMs;
  uint8_t next;
} Telemetry;

void TelemetryInit(Telemetry* _t, uint32_t _nowMs);

// Every frame from the flight computer, also while it is not ready to fly.
void TelemetryAutopilotFrame(Telemetry* _t, const CrsfFrame* _frame, uint32_t _nowMs);

// Builds the next frame for the receiver. Returns its bytes on the wire, 0 while it is too early.
// A value that is not known is left out, so the transmitter reports it as lost.
size_t TelemetryNextFrame(Telemetry* _t, const Supervisor* _s, uint32_t _nowMs, uint8_t _out[CrsfMaxFrame]);

#endif
