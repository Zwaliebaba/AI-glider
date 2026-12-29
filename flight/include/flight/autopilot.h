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
  AUTOPILOT_READY,
  AUTOPILOT_ALIGNING,     // the glider must lie still for two seconds
  AUTOPILOT_SENSOR_FAULT, // too little works to start, or to know attitude, height or speed
  AUTOPILOT_TOO_LOW,      // the pilot must first climb above AUTOPILOT_MIN_HEIGHT
  AUTOPILOT_LANDED
} AutopilotStatus;

enum
{
  AUTOPILOT_STATUS_CHANNEL = 14
}; // of the supervisor's frame, counted from 0

#define AUTOPILOT_MIN_HEIGHT 10.0f // m above the starting point

#define AUTOPILOT_BLIND_HEIGHT 40.0f // m. Few trees and houses are higher; without a camera picture it climbs to here

#define AUTOPILOT_MAX_HEIGHT 110.0f // m, below the legal 120 m

// What it does while it flies.
typedef enum
{
  TASK_HOLD,        // keeps bank and height; the sticks move them
  TASK_ROUTE,       // flies along the waypoints
  TASK_HOME,        // flies home and circles there
  TASK_TURN_BACK,   // turns away from the border of the flight area
  TASK_NO_POSITION, // circles, because it does not know where it is
  TASK_DESCEND      // circles down with the motor off
} AutopilotTask;

typedef struct
{
  Estimator estimator;
  Controller controller;
  ControlTarget target;
  ControlOutput output;
  AutopilotStatus status;

  Mission mission;
  bool has_mission;
  AutopilotTask task;
  AutopilotTask chosen;  // by the switch on channel 7
  bool sticks_took_over; // from the route or the way home, until that switch moves
  int next_point;
  int retried_point; // it turned back on the way there once, -1 if not
  GroundPoint leg_start;
  float turn_back_bank; // rad

  // Only with a camera. Without one it does not know about obstacles.
  ObstacleMap obstacles;
  WantedPath wanted;
  Detour detour;
  uint32_t detour_ms; // when it was last worked out
  bool blind;         // the camera sees nothing, and the glider flies low

  // After a radio loss, until the pilot moves a stick or switch.
  bool lost;
  uint32_t lost_ms;
  bool at_home;
  uint32_t at_home_ms;
  bool descending;

  // From the supervisor.
  CrsfParser parser;
  uint16_t pilot_raw[CRSF_CHANNELS];
  bool flying; // this program has control
  bool motor_available;

  float cell_voltage; // V, smoothed, 0 before the first reading
  uint32_t cell_good_ms;
  bool battery_empty; // the motor stays off until the next start
  bool radio;

  uint16_t centre_raw[2]; // where the roll and pitch stick rested after it got control
  uint32_t moved_ms;      // when one of them last moved before that
  bool sticks_count;      // from then on they steer
  uint32_t still_ms;      // since when the glider lies still
  uint16_t counter;
} Autopilot;

void autopilot_init(Autopilot* a, const ControlConfig* config);

// Sets the route, the flight area and home. Refuses a mission that is not valid, and then keeps
// the old one. Without a mission it only holds bank and height, without borders.
bool autopilot_set_mission(Autopilot* a, const Mission* mission);

// Runs one step: estimate, decide, steer. Call every ESTIMATOR_PERIOD_MS. If the inertial sensor
// stops, this stops too, and the supervisor notices that within 0.1 seconds.
void autopilot_imu(Autopilot* a, const ImuSample* sample, uint32_t now_ms);

// One byte from the supervisor. The other sensors go straight to the estimator.
void autopilot_supervisor_byte(Autopilot* a, uint8_t byte);

// The voltage of one cell of the flight battery, about 50 times per second. Without it the autopilot takes
// the battery as full.
void autopilot_battery(Autopilot* a, float cell_voltage);

// What the vision computer found in one picture, about 20 times per second. From the first one on the
// autopilot flies around obstacles, and climbs when the pictures stop.
void autopilot_obstacles(Autopilot* a, const ObstacleScan* scan);

// The frame for the supervisor. Send it 100 times per second.
void autopilot_frame(Autopilot* a, uint8_t out[CRSF_CHANNELS_FRAME]);

#endif
