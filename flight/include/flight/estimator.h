// Estimates attitude, position, speed and wind from the sensors.
//
// An error-state Kalman filter. The inertial sensor moves the estimate forward 200 times per
// second. Every other sensor then corrects it a little, in proportion to how much it is trusted.
// A reading that cannot be true is ignored, and each sensor may fail on its own.
#ifndef FLIGHT_ESTIMATOR_H
#define FLIGHT_ESTIMATOR_H

#include <stdbool.h>
#include <stdint.h>

#include "flight/vector.h"

enum
{
  ESTIMATOR_PERIOD_MS = 5, // between inertial samples
  ESTIMATOR_STATES = 17,
  ESTIMATOR_HISTORY = 64 // samples, 0.32 s
};

typedef struct
{
  Vec3f gyro;  // rad/s, body axes
  Vec3f accel; // m/s^2 without gravity's own pull: at rest it reads 9.81 upwards
} ImuSample;

// The driver converts latitude and longitude to metres from the starting point.
typedef struct
{
  float north, east, height; // m
  Vec3f velocity;            // m/s, earth axes
} GnssFix;

typedef enum
{
  SENSOR_GNSS,
  SENSOR_BAROMETER,
  SENSOR_AIRSPEED,
  SENSOR_COMPASS,
  SENSOR_COUNT
} Sensor;

typedef struct
{
  bool seen;
  bool failed;          // disagreed too long; ignored until it agrees again
  uint32_t used_ms;     // last reading that was believed
  uint32_t received_ms; // last new reading
  uint32_t repeats;     // how often the latest reading came again, exactly the same
} SensorHealth;

typedef struct
{
  Vec3f position; // m from the starting point, earth axes; height is -z
  Vec3f velocity; // m/s, earth axes
  Quatf attitude;
  Vec3f gyro_bias, accel_bias;
  float wind_north, wind_east; // m/s, the direction the air moves to
} EstimatorState;

typedef struct
{
  EstimatorState state;
  Vec3f rates;            // rad/s, body axes, without bias
  Vec3f air;              // m/s, movement through the air in body axes
  float roll, pitch, yaw; // rad

  float covariance[ESTIMATOR_STATES][ESTIMATOR_STATES];
  bool aligned; // found its starting attitude while lying still
  uint32_t now_ms;
  SensorHealth sensor[SENSOR_COUNT];

  // While the airspeed tube counts as failed: since when, and the last time it did not agree.
  uint32_t tube_failed_ms, tube_wrong_ms;
  float tube_wrong_yaw;
  float tube_difference; // m/s, measured minus expected, smoothed
  float tube_error;      // share of the expected speed that is missing from the reading, smoothed
  bool tube_turned;      // since then

  // Collected before the start.
  Sensor missing; // keeps the start waiting although the glider lies still, or SENSOR_COUNT
  uint32_t align_samples;
  Vec3f gyro_sum, accel_sum, compass;
  float pressure_sum;
  uint32_t pressure_samples;
  float start_pressure; // Pa

  // Satellite fixes arrive late, so they are compared with where the glider was then.
  Vec3f past_position[ESTIMATOR_HISTORY], past_velocity[ESTIMATOR_HISTORY];
  uint32_t past_count;

  // The latest readings, also those that were not believed. For the flight log.
  GnssFix last_fix;
  float last_pressure, last_airspeed; // Pa
  ImuSample last_sample;
  uint32_t repeated_samples;
} Estimator;

void estimator_init(Estimator* e);

// Call every ESTIMATOR_PERIOD_MS. Alignment needs two seconds of lying still, with a working
// compass and barometer. Without one of them it keeps trying and names it in missing.
void estimator_imu(Estimator* e, const ImuSample* sample, uint32_t now_ms);

void estimator_gnss(Estimator* e, const GnssFix* fix);
void estimator_barometer(Estimator* e, float pressure); // Pa, absolute
void estimator_airspeed(Estimator* e, float pressure);  // Pa, tube minus static
// Compares the tube with the airspeed that follows from the nose and the motor, in m/s. Notices a tube that
// reads far too low or too high. Call it in every step while that speed is known.
void estimator_check_tube(Estimator* e, float speed);

// The same speed stands in for a tube that failed. Call it in every step while the motor surely pulls.
void estimator_expected_speed(Estimator* e, float speed);
void estimator_compass(Estimator* e, Vec3f field); // body axes, any unit

// Whether the sensor delivered a believable reading during the last two seconds.
// A sensor that keeps repeating exactly the same number counts as silent.
bool estimator_sensor_ok(const Estimator* e, Sensor sensor);

// Whether attitude, height and airspeed are good enough to fly on.
bool estimator_healthy(const Estimator* e);

float estimator_height(const Estimator* e);       // m above the starting point
float estimator_airspeed_now(const Estimator* e); // m/s

#endif
