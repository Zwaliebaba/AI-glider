// The program of the flight computer: takes sensor readings, flies, and talks to the supervisor.
//
// Hardware drivers and the simulator use the same functions. The pilot switches it on with the
// auto switch; the supervisor decides whether its commands reach the servos.
#ifndef FLIGHT_AUTOPILOT_H
#define FLIGHT_AUTOPILOT_H

#include <stdbool.h>
#include <stdint.h>

#include "flight/control.h"
#include "flight/estimator.h"
#include "flight/guidance.h"
#include "flight/obstacles.h"
#include "supervisor/supervisor.h"

typedef enum
{
  AutopilotReady,
  AutopilotAligning,    // the glider must lie still for two seconds
  AutopilotSensorFault, // too little works to start, or to know attitude, height or speed
  AutopilotTooLow,      // the pilot must first climb above AUTOPILOT_MIN_HEIGHT
  AutopilotLanded
} AutopilotStatus;

enum
{
  AutopilotStatusChannel = 14
}; // of the supervisor's frame, counted from 0

#define AUTOPILOT_MIN_HEIGHT 10.0f // m above the starting point

#define AUTOPILOT_BLIND_HEIGHT 40.0f // m. Few trees and houses are higher; without a camera picture it climbs to here

#define AUTOPILOT_MAX_HEIGHT 110.0f // m, below the legal 120 m

// What it does while it flies.
typedef enum
{
  TaskHold,       // keeps bank and height; the sticks move them
  TaskRoute,      // flies along the waypoints
  TaskHome,       // flies home and circles there
  TaskTurnBack,   // turns away from the border of the flight area
  TaskNoPosition, // circles, because it does not know where it is
  TaskDescend     // circles down with the motor off
} AutopilotTask;

typedef struct
{
  Estimator estimator;
  Controller controller;
  ControlTarget target;
  ControlOutput output;
  AutopilotStatus status;

  Mission mission;
  bool hasMission;
  AutopilotTask task;
  AutopilotTask chosen; // by the switch on channel 7
  bool sticksTookOver;  // from the route or the way home, until that switch moves
  int nextPoint;
  int retriedPoint; // it turned back on the way there once, -1 if not
  GroundPoint legStart;
  float turnBackBank; // rad

  // Only with a camera. Without one it does not know about obstacles.
  ObstacleMap obstacles;
  WantedPath wanted;
  Detour detour;
  DetourSearch search;
  uint32_t detourMs; // when it last began to work that out
  bool blind;        // the camera sees nothing, and the glider flies low

  // After a radio loss, until the pilot moves a stick or switch.
  bool lost;
  uint32_t lostMs;
  bool atHome;
  uint32_t atHomeMs;
  bool descending;

  // From the supervisor.
  CrsfParser parser;
  uint16_t pilotRaw[CrsfChannels];
  bool flying; // this program has control
  bool motorAvailable;

  float cellVoltage; // V, smoothed, 0 before the first reading
  uint32_t cellGoodMs;
  bool batteryEmpty; // the motor stays off until the next start
  bool radio;

  uint16_t centreRaw[2]; // where the roll and pitch stick rested after it got control
  uint32_t movedMs;      // when one of them last moved before that
  bool sticksCount;      // from then on they steer
  uint32_t stillMs;      // since when the glider lies still
  uint16_t counter;
} Autopilot;

void AutopilotInit(Autopilot* _a, const ControlConfig* _config);

// Sets the route, the flight area and home. Refuses a mission that is not valid, and then keeps
// the old one. Without a mission it only holds bank and height, without borders.
bool AutopilotSetMission(Autopilot* _a, const Mission* _mission);

// Runs one step: estimate, decide, steer. Call every EstimatorPeriodMs. If the inertial sensor
// stops, this stops too, and the supervisor notices that within 0.1 seconds.
void AutopilotImu(Autopilot* _a, const ImuSample* _sample, uint32_t _nowMs);

// One byte from the supervisor. The other sensors go straight to the estimator.
void AutopilotSupervisorByte(Autopilot* _a, uint8_t _byte);

// The voltage of one cell of the flight battery, about 50 times per second. Without it the autopilot takes
// the battery as full.
void AutopilotBattery(Autopilot* _a, float _cellVoltage);

// What the vision computer found in one picture, about 20 times per second. From the first one on the
// autopilot flies around obstacles, and climbs when the pictures stop.
void AutopilotObstacles(Autopilot* _a, const ObstacleScan* _scan);

// The frame for the supervisor. Send it 100 times per second.
void AutopilotFrame(Autopilot* _a, uint8_t _out[CrsfChannelsFrame]);

#endif
