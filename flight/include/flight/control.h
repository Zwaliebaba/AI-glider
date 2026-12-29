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
  float cruise_speed; // m/s
  float max_bank;     // rad
  float max_climb;    // m/s
  float roll_time;    // s, from asking for a bank until the glider has it

  float glide_nose; // rad below level, glides 10% faster than cruise speed

  // The airspeed that follows from the nose and the motor in steady flight, from half throttle up.
  float full_speed;         // m/s, at full throttle and a full battery with a level nose
  float speed_per_throttle; // m/s less for each 1.0 of throttle less
  float speed_per_nose;     // m/s more for each rad of nose down

  float cruise_throttle;    // 0..1, for level flight
  float throttle_per_climb; // extra throttle for each m/s of climb

  float elevator_per_rate; // for each rad/s of missing pitch rate, at cruise speed
  float aileron_per_rate;  // for each rad/s of missing roll rate; zero without ailerons
  float rudder_per_roll;   // the same with the rudder, which banks a glider without ailerons
  float rudder_per_yaw;    // for each rad/s of missing yaw rate
} ControlConfig;

ControlConfig control_50cm_config(void);
ControlConfig control_easystar_config(void);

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
  float pitch_sum, elevator_sum, roll_sum, throttle_sum; // what lasting errors have taught
  float pitch_target;                                    // rad
  float speed_filtered, speed_rate;
  float hurry;             // 0..1, extra speed to come down through rising air
  float throttle_filtered; // 0..1
  float sink_filtered;     // m/s, corrected for changes of speed
  float unpowered;         // 0..1, how surely the motor does not pull
  float nose_filtered;     // rad
  float expected_speed;    // m/s, from the nose and the motor
  float expected_s;        // s, for how long that has been true
} Controller;

void control_init(Controller* c, const ControlConfig* config);

// Start from the present flight, without a jump.
void control_engage(Controller* c, const Estimator* e);

// Call every ESTIMATOR_PERIOD_MS. The power is how fast full throttle turns the motor now, as a share of
// a full battery: 1 if that is not known, 0 if the motor may not run. Then only bank and speed are held.
ControlOutput control_update(Controller* c, const Estimator* e, const ControlTarget* target, float power);

// Whether the nose and the motor tell the airspeed now. Rising and sinking air changes it little.
bool control_expects_speed(const Controller* c);

// Whether the motor surely pulls. After a while of sinking at full throttle that is in doubt.
bool control_surely_powered(const Controller* c);

// Whether the airspeed tube may be judged by the expected speed.
bool control_checks_tube(const Controller* c);

#endif
