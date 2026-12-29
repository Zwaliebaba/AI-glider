// Holds bank, height and airspeed with the control surfaces and the motor.
//
// Speed is held with the nose and height with the motor. A glider whose motor stops then sinks
// at a safe speed by itself, instead of pulling the nose up until it stalls. In rising air a stopped
// motor is not enough to come down; then it flies faster, because a fast glider sinks more.
#ifndef FLIGHT_CONTROL_H
#define FLIGHT_CONTROL_H

#include <stdbool.h>

#include "flight/estimator.h"

// Everything that differs between gliders. Surface values are fractions of full travel.
typedef struct
{
  float cruiseSpeed; // m/s
  float maxBank;     // rad
  float maxClimb;    // m/s
  float rollTime;    // s, from asking for a bank until the glider has it

  float cruiseThrottle;   // 0..1, for level flight
  float throttlePerClimb; // extra throttle for each m/s of climb

  float elevatorPerRate; // for each rad/s of missing pitch rate, at cruise speed
  float aileronPerRate;  // for each rad/s of missing roll rate; zero without ailerons
  float rudderPerRoll;   // the same with the rudder, which banks a glider without ailerons
  float rudderPerYaw;    // for each rad/s of missing yaw rate
} ControlConfig;

ControlConfig Control50cmConfig(void);
ControlConfig ControlEasystarConfig(void);

typedef struct
{
  float bank;   // rad, right wing down is positive
  float height; // m above the starting point
  float speed;  // m/s
} ControlTarget;

// -1..1: roll right, nose up, yaw right. Throttle 0..1.
typedef struct
{
  float aileron, elevator, rudder, throttle;
} ControlOutput;

typedef struct
{
  ControlConfig config;
  float pitchSum, elevatorSum, rollSum, throttleSum; // what lasting errors have taught
  float pitchTarget;                                 // rad
  float speedFiltered, speedRate;
  float hurry;            // 0..1, extra speed to come down through rising air
  float throttleFiltered; // 0..1
  float sinkFiltered;     // m/s, corrected for changes of speed
  float unpowered;        // 0..1, how surely the motor does not pull
} Controller;

void ControlInit(Controller* _c, const ControlConfig* _config);

// Start from the present flight, without a jump.
void ControlEngage(Controller* _c, const Estimator* _e);

// Call every EstimatorPeriodMs. Without a motor only bank and speed are held.
ControlOutput ControlUpdate(Controller* _c, const Estimator* _e, const ControlTarget* _target, bool _motorAvailable);

#endif
