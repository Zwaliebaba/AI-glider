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
  EstimatorPeriodMs = 5, // between inertial samples
  EstimatorStates = 17,
  EstimatorHistory = 64 // samples, 0.32 s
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
  SensorGnss,
  SensorBarometer,
  SensorAirspeed,
  SensorCompass,
  SensorCount
} Sensor;

typedef struct
{
  bool seen;
  bool failed;         // disagreed too long; ignored until it agrees again
  uint32_t usedMs;     // last reading that was believed
  uint32_t receivedMs; // last new reading
  uint32_t repeats;    // how often the latest reading came again, exactly the same
} SensorHealth;

typedef struct
{
  Vec3f position; // m from the starting point, earth axes; height is -z
  Vec3f velocity; // m/s, earth axes
  Quatf attitude;
  Vec3f gyroBias, accelBias;
  float windNorth, windEast; // m/s, the direction the air moves to
} EstimatorState;

typedef struct
{
  EstimatorState state;
  Vec3f rates;            // rad/s, body axes, without bias
  Vec3f air;              // m/s, movement through the air in body axes
  float roll, pitch, yaw; // rad

  float covariance[EstimatorStates][EstimatorStates];
  bool aligned; // found its starting attitude while lying still
  uint32_t nowMs;
  SensorHealth sensor[SensorCount];

  // While the airspeed tube counts as failed: since when, and the last time it did not agree.
  uint32_t tubeFailedMs, tubeWrongMs;
  float tubeWrongYaw;
  float tubeDifference; // m/s, measured minus expected, smoothed
  float tubeError;      // share of the expected speed that is missing from the reading, smoothed
  bool tubeTurned;      // since then

  // Collected before the start.
  Sensor missing; // keeps the start waiting although the glider lies still, or SensorCount
  uint32_t alignSamples;
  Vec3f gyroSum, accelSum, compass;
  float pressureSum;
  uint32_t pressureSamples;
  float startPressure; // Pa

  // Satellite fixes arrive late, so they are compared with where the glider was then.
  Vec3f pastPosition[EstimatorHistory], pastVelocity[EstimatorHistory];
  uint32_t pastCount;

  // The latest readings, also those that were not believed. For the flight log.
  GnssFix lastFix;
  float lastPressure, lastAirspeed; // Pa
  ImuSample lastSample;
  uint32_t repeatedSamples;
} Estimator;

void EstimatorInit(Estimator* _e);

// Call every EstimatorPeriodMs. Alignment needs two seconds of lying still, with a working
// compass and barometer. Without one of them it keeps trying and names it in missing.
void EstimatorImu(Estimator* _e, const ImuSample* _sample, uint32_t _nowMs);

void EstimatorGnss(Estimator* _e, const GnssFix* _fix);
void EstimatorBarometer(Estimator* _e, float _pressure); // Pa, absolute
void EstimatorAirspeed(Estimator* _e, float _pressure);  // Pa, tube minus static
void EstimatorCompass(Estimator* _e, Vec3f _field);      // body axes, any unit

// Compares the tube with the airspeed that follows from the nose and the motor, in m/s. Notices a tube that
// reads far too low or too high. Call it in every step while that speed is known.
void EstimatorCheckTube(Estimator* _e, float _speed);

// The same speed stands in for a tube that failed. Call it in every step while the motor surely pulls.
void EstimatorExpectedSpeed(Estimator* _e, float _speed);

// Whether the sensor delivered a believable reading during the last two seconds.
// A sensor that keeps repeating exactly the same number counts as silent.
bool EstimatorSensorOk(const Estimator* _e, Sensor _sensor);

// Whether attitude, height and airspeed are good enough to fly on.
bool EstimatorHealthy(const Estimator* _e);

float EstimatorHeight(const Estimator* _e);      // m above the starting point
float EstimatorAirspeedNow(const Estimator* _e); // m/s

#endif
