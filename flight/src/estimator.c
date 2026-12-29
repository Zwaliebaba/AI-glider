#include "flight/estimator.h"

#include <string.h>

// Order of the error states. Attitude errors are small rotations in body axes.
enum
{
  Position = 0,
  Velocity = 3,
  Attitude = 6,
  GyroBias = 9,
  AccelBias = 12,
  Wind = 15
};
enum
{
  N = EstimatorStates
};

enum
{
  AlignSamples = 400,
  SideslipSamples = 4,
  SensorTimeoutMs = 2000,
  FailedAfterMs = 2000, // of continuous disagreement
  TubeAgreesMs = 5000,  // before a failed tube counts again
  WindKnownMs = 8000,   // after the tube failed
  FrozenSamples = 10,   // real sensors never repeat a reading this often
  GnssDelayMs = 120,
  SilentMs = 200 // before the start, for sensors that report 50 times per second
};

static const float STEP = EstimatorPeriodMs / 1000.0f;
static const float MAGNETIC_DECLINATION = 2.5f * FLIGHT_PI / 180.0f; // the Netherlands, east

// How fast each state wanders between corrections, per square root of a second.
static const float GYRO_NOISE = 0.003f;     // rad
static const float ACCEL_NOISE = 0.10f;     // m/s
static const float GYRO_BIAS_WALK = 1e-4f;  // rad/s
static const float ACCEL_BIAS_WALK = 2e-3f; // m/s^2
static const float WIND_WALK = 0.15f;       // m/s

// Typical error of each reading.
static const float GNSS_POSITION_ERROR = 2.5f;  // m
static const float GNSS_HEIGHT_ERROR = 5.0f;    // m
static const float GNSS_VELOCITY_ERROR = 0.25f; // m/s
static const float GNSS_CLIMB_ERROR = 0.5f;     // m/s
static const float BAROMETER_ERROR = 0.5f;      // m
static const float AIRSPEED_ERROR = 0.5f;       // m/s
static const float SIDESLIP_ERROR = 1.0f;       // m/s
// Lying in the hand the tube reads almost nothing, also when the wind comes from behind. Taken as
// "no wind", that made the filter reject the true speed after a downwind throw.
static const float TUBE_STARTS_AT = 3.0f, SURELY_FLYING = 4.0f; // m/s
// In the air it never flies that slowly, so there a tube that reads almost nothing is blocked. Without
// this, a gust that made the estimate too slow kept a blocked tube in use.
static const float NOT_IN_THE_HAND = 10.0f; // m above the starting point
// A failed tube must agree this closely with the satellites and the wind before it counts again.
static const float TUBE_AGREES = 0.8f;     // m/s
static const float TUBE_SMOOTHING = 0.01f; // per reading, so over two seconds
static const float TUBE_TURN = 90 * FLIGHT_PI / 180;
// The speed that follows from the nose and the motor is off by the same amount for a long time, so it may
// only pull the wind slowly, over about 20 seconds.
static const float EXPECTED_SPEED_ERROR = 40.0f; // m/s, in every step
static const float TUBE_WRONG = 0.2f;            // share of that speed
static const float TUBE_ERROR_SMOOTHING = 4.0f;  // s
static const float WIND_LOST = 3.0f;             // m/s
static const float COMPASS_ERROR = 10.0f * FLIGHT_PI / 180.0f;

static const float BELIEVABLE = 5.0f; // times the expected difference

void EstimatorInit(Estimator* _e)
{
  memset(_e, 0, sizeof *_e);
  _e->state.attitude.w = 1;
  _e->missing = SensorCount;
}

float EstimatorHeight(const Estimator* _e)
{
  return -_e->state.position.z;
}
float EstimatorAirspeedNow(const Estimator* _e)
{
  return Vec3fNorm(_e->air);
}

bool EstimatorSensorOk(const Estimator* _e, Sensor _sensor)
{
  const SensorHealth* h = &_e->sensor[_sensor];
  return h->seen && !h->failed && _e->nowMs - h->usedMs <= SensorTimeoutMs;
}

bool EstimatorHealthy(const Estimator* _e)
{
  if (!_e->aligned || _e->repeatedSamples >= FrozenSamples)
    return false;
  // Speed through the air or over the ground keeps the attitude right during turns.
  if (!EstimatorSensorOk(_e, SensorAirspeed) && !EstimatorSensorOk(_e, SensorGnss))
    return false;
  if (!EstimatorSensorOk(_e, SensorBarometer) && !EstimatorSensorOk(_e, SensorGnss))
    return false;
  const float tiltError = _e->covariance[Attitude][Attitude] + _e->covariance[Attitude + 1][Attitude + 1];
  return tiltError < Radians(10) * Radians(10);
}

static void Refresh(Estimator* _e)
{
  const EstimatorState* s = &_e->state;
  const Mat3f r = QuatfMatrix(s->attitude);
  _e->air = ToBody(&r, Vec3fSub(s->velocity, MakeVec3f(s->windNorth, s->windEast, 0)));
  _e->roll = atan2f(r.m[2][1], r.m[2][2]);
  _e->pitch = asinf(Limit(-r.m[2][0], -1, 1));
  _e->yaw = atan2f(r.m[1][0], r.m[0][0]);
}

static bool SensorSilent(const Estimator* _e, Sensor _sensor)
{
  return !_e->sensor[_sensor].seen || _e->nowMs - _e->sensor[_sensor].receivedMs > SilentMs;
}

static void RestartAlignment(Estimator* _e)
{
  _e->alignSamples = _e->pressureSamples = 0;
  _e->gyroSum = _e->accelSum = MakeVec3f(0, 0, 0);
  _e->pressureSum = 0;
}

static void Align(Estimator* _e, const ImuSample* _sample)
{
  // Movement restarts the count: attitude and gyro bias can only be read while lying still.
  const float samples = (float)_e->alignSamples;
  const Vec3f mean = Vec3fScale(_e->accelSum, 1 / (samples > 0 ? samples : 1));
  if (Vec3fNorm(_sample->gyro) > Radians(6) || (_e->alignSamples > 0 && Vec3fNorm(Vec3fSub(_sample->accel, mean)) > 3))
  {
    RestartAlignment(_e);
    return;
  }
  _e->gyroSum = Vec3fAdd(_e->gyroSum, _sample->gyro);
  _e->accelSum = Vec3fAdd(_e->accelSum, _sample->accel);
  if (++_e->alignSamples < AlignSamples)
    return;
  _e->missing = SensorSilent(_e, SensorCompass) ? SensorCompass : SensorSilent(_e, SensorBarometer) ? SensorBarometer : SensorCount;
  if (_e->missing != SensorCount)
  {
    RestartAlignment(_e);
    return;
  }

  const float count = (float)_e->alignSamples;
  const Vec3f up = Vec3fScale(_e->accelSum, 1 / count);
  const float roll = atan2f(-up.y, -up.z);
  const float pitch = atan2f(up.x, sqrtf(up.y * up.y + up.z * up.z));
  const Mat3f level = QuatfMatrix(QuatfFromEuler(roll, pitch, 0));
  const Vec3f field = ToEarth(&level, _e->compass);
  const float yaw = MAGNETIC_DECLINATION - atan2f(field.y, field.x);
  _e->state.attitude = QuatfFromEuler(roll, pitch, yaw);
  _e->state.gyroBias = Vec3fScale(_e->gyroSum, 1 / count);
  _e->startPressure = _e->pressureSum / (float)_e->pressureSamples;

  const float startError[N] = {3, 3, 1, 0.3f, 0.3f, 0.3f, 0.05f, 0.05f, 0.2f, 0.003f, 0.003f, 0.003f, 0.3f, 0.3f, 0.3f, 3, 3};
  memset(_e->covariance, 0, sizeof _e->covariance);
  for (int i = 0; i < N; ++i)
    _e->covariance[i][i] = startError[i] * startError[i];
  _e->aligned = true;
}

// Moves the uncertainty forward: P = F P F' + Q, with F the effect of one step on each error.
static void PredictCovariance(Estimator* _e, const Mat3f* _r, Vec3f _accel, Vec3f _rates)
{
  float f[N][N] = {{0}};
  for (int i = 0; i < N; ++i)
    f[i][i] = 1;
  const float a[3][3] = {{0, -_accel.z, _accel.y}, {_accel.z, 0, -_accel.x}, {-_accel.y, _accel.x, 0}};
  const float w[3][3] = {{0, -_rates.z, _rates.y}, {_rates.z, 0, -_rates.x}, {-_rates.y, _rates.x, 0}};
  for (int i = 0; i < 3; ++i)
  {
    f[Position + i][Velocity + i] = STEP;
    f[Attitude + i][GyroBias + i] = -STEP;
    for (int j = 0; j < 3; ++j)
    {
      float tilt = 0;
      for (int k = 0; k < 3; ++k)
        tilt += _r->m[i][k] * a[k][j];
      f[Velocity + i][Attitude + j] = -tilt * STEP;
      f[Velocity + i][AccelBias + j] = -_r->m[i][j] * STEP;
      f[Attitude + i][Attitude + j] -= w[i][j] * STEP;
    }
  }
  // Most entries of F are zero; skipping them saves four fifths of the work.
  float fp[N][N] = {{0}}, next[N][N] = {{0}};
  for (int i = 0; i < N; ++i)
  {
    for (int k = 0; k < N; ++k)
    {
      const float factor = f[i][k];
      if (factor == 0)
        continue;
      for (int j = 0; j < N; ++j)
        fp[i][j] += factor * _e->covariance[k][j];
    }
  }
  for (int j = 0; j < N; ++j)
  {
    for (int k = 0; k < N; ++k)
    {
      const float factor = f[j][k];
      if (factor == 0)
        continue;
      for (int i = 0; i < N; ++i)
        next[i][j] += fp[i][k] * factor;
    }
  }
  const float walk[N] = {0,
                         0,
                         0,
                         ACCEL_NOISE,
                         ACCEL_NOISE,
                         ACCEL_NOISE,
                         GYRO_NOISE,
                         GYRO_NOISE,
                         GYRO_NOISE,
                         GYRO_BIAS_WALK,
                         GYRO_BIAS_WALK,
                         GYRO_BIAS_WALK,
                         ACCEL_BIAS_WALK,
                         ACCEL_BIAS_WALK,
                         ACCEL_BIAS_WALK,
                         WIND_WALK,
                         WIND_WALK};
  for (int i = 0; i < N; ++i)
    next[i][i] += walk[i] * walk[i] * STEP;
  // The matrix is symmetric in theory. Rounding breaks that a little, and the difference then
  // grows until the filter fails after two minutes, so both halves are averaged every time.
  for (int i = 0; i < N; ++i)
  {
    for (int j = 0; j < N; ++j)
      _e->covariance[i][j] = 0.5f * (next[i][j] + next[j][i]);
  }
}

// Corrects the state with one number. `slope` tells how that number changes with each error
// state. Returns false if the reading is too far off to be true.
static bool Correct(Estimator* _e, const float _slope[N], float _difference, float _error)
{
  float gain[N];
  float expected = _error * _error;
  for (int i = 0; i < N; ++i)
  {
    gain[i] = 0;
    for (int j = 0; j < N; ++j)
      gain[i] += _e->covariance[i][j] * _slope[j];
    expected += _slope[i] * gain[i];
  }
  if (_difference * _difference > BELIEVABLE * BELIEVABLE * expected)
    return false;

  float change[N];
  for (int i = 0; i < N; ++i)
    change[i] = gain[i] / expected * _difference;
  for (int i = 0; i < N; ++i)
  {
    for (int j = 0; j < N; ++j)
      _e->covariance[i][j] -= gain[i] * gain[j] / expected;
    // Rounding must never make a variance negative.
    if (_e->covariance[i][i] < 1e-10f)
      _e->covariance[i][i] = 1e-10f;
  }

  EstimatorState* s = &_e->state;
  s->position = Vec3fAdd(s->position, MakeVec3f(change[0], change[1], change[2]));
  s->velocity = Vec3fAdd(s->velocity, MakeVec3f(change[3], change[4], change[5]));
  s->attitude = QuatfTurn(s->attitude, MakeVec3f(change[6], change[7], change[8]));
  s->gyroBias = Vec3fAdd(s->gyroBias, MakeVec3f(change[9], change[10], change[11]));
  s->accelBias = Vec3fAdd(s->accelBias, MakeVec3f(change[12], change[13], change[14]));
  s->windNorth += change[15];
  s->windEast += change[16];
  Refresh(_e);
  return true;
}

static bool CorrectOne(Estimator* _e, int _state, float _difference, float _error)
{
  float slope[N] = {0};
  slope[_state] = 1;
  return Correct(_e, slope, _difference, _error);
}

// A glider flies nearly straight into its own airflow. That is not a sensor, but it helps to find
// heading and wind. Only with the airspeed tube: without it nothing else corrects the wind, and small
// lasting errors in this assumption slowly bent it by several m/s.
static void AssumeNoSideslip(Estimator* _e)
{
  if (_e->air.x < SURELY_FLYING || !EstimatorSensorOk(_e, SensorAirspeed))
    return;
  const Mat3f now = QuatfMatrix(_e->state.attitude);
  float sideways[N] = {0};
  for (int i = 0; i < 3; ++i)
    sideways[Velocity + i] = now.m[i][1];
  sideways[Attitude] = _e->air.z;
  sideways[Attitude + 2] = -_e->air.x;
  sideways[Wind] = -now.m[0][1];
  sideways[Wind + 1] = -now.m[1][1];
  Correct(_e, sideways, -_e->air.y, SIDESLIP_ERROR);
}

void EstimatorImu(Estimator* _e, const ImuSample* _sample, uint32_t _nowMs)
{
  _e->nowMs = _nowMs;
  const bool repeated = memcmp(_sample, &_e->lastSample, sizeof *_sample) == 0;
  _e->repeatedSamples = repeated ? _e->repeatedSamples + 1 : 0;
  _e->lastSample = *_sample;
  if (!_e->aligned)
  {
    Align(_e, _sample);
    Refresh(_e);
    return;
  }

  EstimatorState* s = &_e->state;
  const Vec3f rates = Vec3fSub(_sample->gyro, s->gyroBias);
  const Vec3f accel = Vec3fSub(_sample->accel, s->accelBias);
  const Mat3f r = QuatfMatrix(s->attitude);
  PredictCovariance(_e, &r, accel, rates);

  Vec3f acceleration = ToEarth(&r, accel);
  acceleration.z += FLIGHT_GRAVITY;
  s->position = Vec3fAdd(s->position, Vec3fScale(s->velocity, STEP));
  s->velocity = Vec3fAdd(s->velocity, Vec3fScale(acceleration, STEP));
  s->attitude = QuatfTurn(s->attitude, Vec3fScale(rates, STEP));
  _e->rates = rates;

  const uint32_t slot = _e->pastCount++ % EstimatorHistory;
  _e->pastPosition[slot] = s->position;
  _e->pastVelocity[slot] = s->velocity;
  Refresh(_e);
  if (_e->pastCount % SideslipSamples == 0)
    AssumeNoSideslip(_e);
}

// True if the reading may be used.
static bool Received(Estimator* _e, Sensor _sensor, bool _same)
{
  SensorHealth* h = &_e->sensor[_sensor];
  h->repeats = _same ? h->repeats + 1 : 0;
  if (h->repeats >= FrozenSamples)
    return false;
  if (!h->seen)
    h->usedMs = _e->nowMs;
  h->seen = true;
  h->receivedMs = _e->nowMs;
  return _e->aligned;
}

static void Judge(Estimator* _e, Sensor _sensor, bool _believed)
{
  if (_believed)
    _e->sensor[_sensor].usedMs = _e->nowMs;
}

void EstimatorGnss(Estimator* _e, const GnssFix* _fix)
{
  const bool same = memcmp(_fix, &_e->lastFix, sizeof *_fix) == 0;
  _e->lastFix = *_fix;
  const bool silent = _e->nowMs - _e->sensor[SensorGnss].receivedMs > SensorTimeoutMs;
  if (!Received(_e, SensorGnss, same))
    return;
  const uint32_t delay = GnssDelayMs / EstimatorPeriodMs;
  if (_e->pastCount <= delay)
    return;
  const uint32_t slot = (_e->pastCount - 1 - delay) % EstimatorHistory;
  const Vec3f position = _e->pastPosition[slot], velocity = _e->pastVelocity[slot];

  // After a long gap, or if both keep disagreeing, start again from the satellites' position.
  if (silent || _e->nowMs - _e->sensor[SensorGnss].usedMs > FailedAfterMs)
  {
    for (int i = 0; i < N; ++i)
    {
      for (int j = 0; j < 2; ++j)
        _e->covariance[Position + j][i] = _e->covariance[i][Position + j] = 0;
    }
    for (int j = 0; j < 2; ++j)
      _e->covariance[Position + j][Position + j] = GNSS_POSITION_ERROR * GNSS_POSITION_ERROR;
    _e->state.position.x += _fix->north - position.x;
    _e->state.position.y += _fix->east - position.y;
  }
  else
  {
    CorrectOne(_e, Position, _fix->north - position.x, GNSS_POSITION_ERROR);
    CorrectOne(_e, Position + 1, _fix->east - position.y, GNSS_POSITION_ERROR);
  }
  CorrectOne(_e, Position + 2, -_fix->height - position.z, GNSS_HEIGHT_ERROR);
  const bool north = CorrectOne(_e, Velocity, _fix->velocity.x - velocity.x, GNSS_VELOCITY_ERROR);
  const bool east = CorrectOne(_e, Velocity + 1, _fix->velocity.y - velocity.y, GNSS_VELOCITY_ERROR);
  CorrectOne(_e, Velocity + 2, _fix->velocity.z - velocity.z, GNSS_CLIMB_ERROR);
  Judge(_e, SensorGnss, north && east);
}

void EstimatorBarometer(Estimator* _e, float _pressure)
{
  const bool same = _pressure == _e->lastPressure;
  _e->lastPressure = _pressure;
  if (!_e->aligned)
  {
    _e->pressureSum += _pressure;
    ++_e->pressureSamples;
  }
  if (!Received(_e, SensorBarometer, same))
    return;
  const float height = (_e->startPressure - _pressure) / (FLIGHT_AIR_DENSITY * FLIGHT_GRAVITY);
  Judge(_e, SensorBarometer, CorrectOne(_e, Position + 2, -height - _e->state.position.z, BAROMETER_ERROR));
}

static bool CorrectForwardSpeed(Estimator* _e, float _speed, float _error)
{
  const Mat3f r = QuatfMatrix(_e->state.attitude);
  const Vec3f air = _e->air;
  // The tube points forward, so it measures the forward part of the movement through the air.
  float slope[N] = {0};
  for (int i = 0; i < 3; ++i)
    slope[Velocity + i] = r.m[i][0];
  slope[Attitude + 1] = -air.z;
  slope[Attitude + 2] = air.y;
  slope[Wind] = -r.m[0][0];
  slope[Wind + 1] = -r.m[1][0];
  return Correct(_e, slope, _speed - air.x, _error);
}

// From here on the tube is ignored. The wind may be wrong already.
static void TubeFailed(Estimator* _e)
{
  _e->sensor[SensorAirspeed].failed = true;
  _e->tubeFailedMs = _e->tubeWrongMs = _e->nowMs;
  _e->tubeWrongYaw = _e->yaw;
  _e->tubeDifference = _e->tubeError = 0;
  _e->tubeTurned = false;
}

void EstimatorExpectedSpeed(Estimator* _e, float _speed)
{
  if (_e->aligned && !EstimatorSensorOk(_e, SensorAirspeed))
    CorrectForwardSpeed(_e, _speed, EXPECTED_SPEED_ERROR);
}

void EstimatorCheckTube(Estimator* _e, float _speed)
{
  if (!_e->aligned || !EstimatorSensorOk(_e, SensorAirspeed))
    return;
  _e->tubeError += ((_speed - _e->air.x) / _speed - _e->tubeError) * STEP / TUBE_ERROR_SMOOTHING;
  if (fabsf(_e->tubeError) < TUBE_WRONG)
    return;
  TubeFailed(_e);
  // The wrong reading went into the wind, so that has to be found again.
  for (int i = Wind; i < N; ++i)
    _e->covariance[i][i] += WIND_LOST * WIND_LOST;
}

// A blockage can come loose in flight, but a tube that is still half blocked must not count: its
// reading would slowly bend the wind. So it must agree for a while with the speed that follows from
// the satellites and the wind. Without the tube the wind is soon a guess, and on a straight line a
// wrong wind can hide a wrong tube. After a turn it no longer can, because the wind then comes from
// another side.
static bool TubeRecovered(Estimator* _e, float _measured)
{
  SensorHealth* h = &_e->sensor[SensorAirspeed];
  const bool comparable = EstimatorSensorOk(_e, SensorGnss) && _measured >= TUBE_STARTS_AT;
  // Smooths gusts, which the estimate only follows later.
  _e->tubeDifference = comparable ? _e->tubeDifference + TUBE_SMOOTHING * (_measured - _e->air.x - _e->tubeDifference) : 0;
  if (!comparable || fabsf(_e->tubeDifference) > TUBE_AGREES)
  {
    _e->tubeWrongMs = _e->nowMs;
    _e->tubeWrongYaw = _e->yaw;
    _e->tubeTurned = false;
    return false;
  }
  if (fabsf(WrapAngle(_e->yaw - _e->tubeWrongYaw)) > TUBE_TURN)
    _e->tubeTurned = true;
  if (_e->nowMs - _e->tubeWrongMs < TubeAgreesMs)
    return false;
  if (!_e->tubeTurned && _e->nowMs - _e->tubeFailedMs > WindKnownMs)
    return false;
  h->failed = false;
  h->usedMs = _e->nowMs;
  _e->tubeError = 0;
  return true;
}

void EstimatorAirspeed(Estimator* _e, float _pressure)
{
  const bool same = _pressure == _e->lastAirspeed;
  _e->lastAirspeed = _pressure;
  const bool usable = Received(_e, SensorAirspeed, same);
  const float measured = usable ? sqrtf(2 * fmaxf(_pressure, 0) / FLIGHT_AIR_DENSITY) : 0;
  if (_e->sensor[SensorAirspeed].failed && !TubeRecovered(_e, measured))
    return;
  if (!usable)
    return;
  const bool blocked = measured < TUBE_STARTS_AT && EstimatorHeight(_e) > NOT_IN_THE_HAND;
  if (!blocked && measured < TUBE_STARTS_AT && _e->air.x < SURELY_FLYING)
  {
    Judge(_e, SensorAirspeed, true);
    return;
  }
  Judge(_e, SensorAirspeed, !blocked && CorrectForwardSpeed(_e, measured, AIRSPEED_ERROR));
  SensorHealth* h = &_e->sensor[SensorAirspeed];
  if (_e->nowMs - h->usedMs > FailedAfterMs)
  {
    TubeFailed(_e);
  }
}

void EstimatorCompass(Estimator* _e, Vec3f _field)
{
  const bool same = memcmp(&_field, &_e->compass, sizeof _field) == 0;
  _e->compass = _field;
  if (!Received(_e, SensorCompass, same))
    return;
  const Mat3f r = QuatfMatrix(_e->state.attitude);
  const Vec3f earth = ToEarth(&r, _field);
  // Only the direction is used: the field dips steeply here and says little about bank.
  const float difference = WrapAngle(MAGNETIC_DECLINATION - atan2f(earth.y, earth.x));
  float slope[N] = {0};
  for (int i = 0; i < 3; ++i)
    slope[Attitude + i] = r.m[2][i];
  Judge(_e, SensorCompass, Correct(_e, slope, difference, COMPASS_ERROR));
}
