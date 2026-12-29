#include "flight/estimator.h"

#include <string.h>

// Order of the error states. Attitude errors are small rotations in body axes.
enum
{
  POSITION = 0,
  VELOCITY = 3,
  ATTITUDE = 6,
  GYRO_BIAS = 9,
  ACCEL_BIAS = 12,
  WIND = 15
};
enum
{
  N = ESTIMATOR_STATES
};

enum
{
  ALIGN_SAMPLES = 400,
  SIDESLIP_SAMPLES = 4,
  SENSOR_TIMEOUT_MS = 2000,
  FAILED_AFTER_MS = 2000, // of continuous disagreement
  TUBE_AGREES_MS = 5000,  // before a failed tube counts again
  WIND_KNOWN_MS = 8000,   // after the tube failed
  FROZEN_SAMPLES = 10,    // real sensors never repeat a reading this often
  GNSS_DELAY_MS = 120,
  SILENT_MS = 200 // before the start, for sensors that report 50 times per second
};

static const float STEP = ESTIMATOR_PERIOD_MS / 1000.0f;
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

void estimator_init(Estimator* e)
{
  memset(e, 0, sizeof *e);
  e->state.attitude.w = 1;
  e->missing = SENSOR_COUNT;
}

float estimator_height(const Estimator* e)
{
  return -e->state.position.z;
}
float estimator_airspeed_now(const Estimator* e)
{
  return vec3f_norm(e->air);
}

bool estimator_sensor_ok(const Estimator* e, Sensor sensor)
{
  const SensorHealth* h = &e->sensor[sensor];
  return h->seen && !h->failed && e->now_ms - h->used_ms <= SENSOR_TIMEOUT_MS;
}

bool estimator_healthy(const Estimator* e)
{
  if (!e->aligned || e->repeated_samples >= FROZEN_SAMPLES)
    return false;
  // Speed through the air or over the ground keeps the attitude right during turns.
  if (!estimator_sensor_ok(e, SENSOR_AIRSPEED) && !estimator_sensor_ok(e, SENSOR_GNSS))
    return false;
  if (!estimator_sensor_ok(e, SENSOR_BAROMETER) && !estimator_sensor_ok(e, SENSOR_GNSS))
    return false;
  const float tilt_error = e->covariance[ATTITUDE][ATTITUDE] + e->covariance[ATTITUDE + 1][ATTITUDE + 1];
  return tilt_error < radians(10) * radians(10);
}

static void refresh(Estimator* e)
{
  const EstimatorState* s = &e->state;
  const Mat3f r = quatf_matrix(s->attitude);
  e->air = to_body(&r, vec3f_sub(s->velocity, vec3f(s->wind_north, s->wind_east, 0)));
  e->roll = atan2f(r.m[2][1], r.m[2][2]);
  e->pitch = asinf(limit(-r.m[2][0], -1, 1));
  e->yaw = atan2f(r.m[1][0], r.m[0][0]);
}

static bool sensor_silent(const Estimator* e, Sensor sensor)
{
  return !e->sensor[sensor].seen || e->now_ms - e->sensor[sensor].received_ms > SILENT_MS;
}

static void restart_alignment(Estimator* e)
{
  e->align_samples = e->pressure_samples = 0;
  e->gyro_sum = e->accel_sum = vec3f(0, 0, 0);
  e->pressure_sum = 0;
}

static void align(Estimator* e, const ImuSample* sample)
{
  // Movement restarts the count: attitude and gyro bias can only be read while lying still.
  const float samples = (float)e->align_samples;
  const Vec3f mean = vec3f_scale(e->accel_sum, 1 / (samples > 0 ? samples : 1));
  if (vec3f_norm(sample->gyro) > radians(6) || (e->align_samples > 0 && vec3f_norm(vec3f_sub(sample->accel, mean)) > 3))
  {
    restart_alignment(e);
    return;
  }
  e->gyro_sum = vec3f_add(e->gyro_sum, sample->gyro);
  e->accel_sum = vec3f_add(e->accel_sum, sample->accel);
  if (++e->align_samples < ALIGN_SAMPLES)
    return;
  e->missing = sensor_silent(e, SENSOR_COMPASS) ? SENSOR_COMPASS : sensor_silent(e, SENSOR_BAROMETER) ? SENSOR_BAROMETER : SENSOR_COUNT;
  if (e->missing != SENSOR_COUNT)
  {
    restart_alignment(e);
    return;
  }

  const float count = (float)e->align_samples;
  const Vec3f up = vec3f_scale(e->accel_sum, 1 / count);
  const float roll = atan2f(-up.y, -up.z);
  const float pitch = atan2f(up.x, sqrtf(up.y * up.y + up.z * up.z));
  const Mat3f level = quatf_matrix(quatf_from_euler(roll, pitch, 0));
  const Vec3f field = to_earth(&level, e->compass);
  const float yaw = MAGNETIC_DECLINATION - atan2f(field.y, field.x);
  e->state.attitude = quatf_from_euler(roll, pitch, yaw);
  e->state.gyro_bias = vec3f_scale(e->gyro_sum, 1 / count);
  e->start_pressure = e->pressure_sum / (float)e->pressure_samples;

  const float start_error[N] = {3, 3, 1, 0.3f, 0.3f, 0.3f, 0.05f, 0.05f, 0.2f, 0.003f, 0.003f, 0.003f, 0.3f, 0.3f, 0.3f, 3, 3};
  memset(e->covariance, 0, sizeof e->covariance);
  for (int i = 0; i < N; ++i)
    e->covariance[i][i] = start_error[i] * start_error[i];
  e->aligned = true;
}

// Moves the uncertainty forward: P = F P F' + Q, with F the effect of one step on each error.
static void predict_covariance(Estimator* e, const Mat3f* r, Vec3f accel, Vec3f rates)
{
  float f[N][N] = {{0}};
  for (int i = 0; i < N; ++i)
    f[i][i] = 1;
  const float a[3][3] = {{0, -accel.z, accel.y}, {accel.z, 0, -accel.x}, {-accel.y, accel.x, 0}};
  const float w[3][3] = {{0, -rates.z, rates.y}, {rates.z, 0, -rates.x}, {-rates.y, rates.x, 0}};
  for (int i = 0; i < 3; ++i)
  {
    f[POSITION + i][VELOCITY + i] = STEP;
    f[ATTITUDE + i][GYRO_BIAS + i] = -STEP;
    for (int j = 0; j < 3; ++j)
    {
      float tilt = 0;
      for (int k = 0; k < 3; ++k)
        tilt += r->m[i][k] * a[k][j];
      f[VELOCITY + i][ATTITUDE + j] = -tilt * STEP;
      f[VELOCITY + i][ACCEL_BIAS + j] = -r->m[i][j] * STEP;
      f[ATTITUDE + i][ATTITUDE + j] -= w[i][j] * STEP;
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
        fp[i][j] += factor * e->covariance[k][j];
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
      e->covariance[i][j] = 0.5f * (next[i][j] + next[j][i]);
  }
}

// Corrects the state with one number. `slope` tells how that number changes with each error
// state. Returns false if the reading is too far off to be true.
static bool correct(Estimator* e, const float slope[N], float difference, float error)
{
  float gain[N];
  float expected = error * error;
  for (int i = 0; i < N; ++i)
  {
    gain[i] = 0;
    for (int j = 0; j < N; ++j)
      gain[i] += e->covariance[i][j] * slope[j];
    expected += slope[i] * gain[i];
  }
  if (difference * difference > BELIEVABLE * BELIEVABLE * expected)
    return false;

  float change[N];
  for (int i = 0; i < N; ++i)
    change[i] = gain[i] / expected * difference;
  for (int i = 0; i < N; ++i)
  {
    for (int j = 0; j < N; ++j)
      e->covariance[i][j] -= gain[i] * gain[j] / expected;
    // Rounding must never make a variance negative.
    if (e->covariance[i][i] < 1e-10f)
      e->covariance[i][i] = 1e-10f;
  }

  EstimatorState* s = &e->state;
  s->position = vec3f_add(s->position, vec3f(change[0], change[1], change[2]));
  s->velocity = vec3f_add(s->velocity, vec3f(change[3], change[4], change[5]));
  s->attitude = quatf_turn(s->attitude, vec3f(change[6], change[7], change[8]));
  s->gyro_bias = vec3f_add(s->gyro_bias, vec3f(change[9], change[10], change[11]));
  s->accel_bias = vec3f_add(s->accel_bias, vec3f(change[12], change[13], change[14]));
  s->wind_north += change[15];
  s->wind_east += change[16];
  refresh(e);
  return true;
}

static bool correct_one(Estimator* e, int state, float difference, float error)
{
  float slope[N] = {0};
  slope[state] = 1;
  return correct(e, slope, difference, error);
}

// A glider flies nearly straight into its own airflow. That is not a sensor, but it helps to find
// heading and wind. Only with the airspeed tube: without it nothing else corrects the wind, and small
// lasting errors in this assumption slowly bent it by several m/s.
static void assume_no_sideslip(Estimator* e)
{
  if (e->air.x < SURELY_FLYING || !estimator_sensor_ok(e, SENSOR_AIRSPEED))
    return;
  const Mat3f now = quatf_matrix(e->state.attitude);
  float sideways[N] = {0};
  for (int i = 0; i < 3; ++i)
    sideways[VELOCITY + i] = now.m[i][1];
  sideways[ATTITUDE] = e->air.z;
  sideways[ATTITUDE + 2] = -e->air.x;
  sideways[WIND] = -now.m[0][1];
  sideways[WIND + 1] = -now.m[1][1];
  correct(e, sideways, -e->air.y, SIDESLIP_ERROR);
}

void estimator_imu(Estimator* e, const ImuSample* sample, uint32_t now_ms)
{
  e->now_ms = now_ms;
  const bool repeated = memcmp(sample, &e->last_sample, sizeof *sample) == 0;
  e->repeated_samples = repeated ? e->repeated_samples + 1 : 0;
  e->last_sample = *sample;
  if (!e->aligned)
  {
    align(e, sample);
    refresh(e);
    return;
  }

  EstimatorState* s = &e->state;
  const Vec3f rates = vec3f_sub(sample->gyro, s->gyro_bias);
  const Vec3f accel = vec3f_sub(sample->accel, s->accel_bias);
  const Mat3f r = quatf_matrix(s->attitude);
  predict_covariance(e, &r, accel, rates);

  Vec3f acceleration = to_earth(&r, accel);
  acceleration.z += FLIGHT_GRAVITY;
  s->position = vec3f_add(s->position, vec3f_scale(s->velocity, STEP));
  s->velocity = vec3f_add(s->velocity, vec3f_scale(acceleration, STEP));
  s->attitude = quatf_turn(s->attitude, vec3f_scale(rates, STEP));
  e->rates = rates;

  const uint32_t slot = e->past_count++ % ESTIMATOR_HISTORY;
  e->past_position[slot] = s->position;
  e->past_velocity[slot] = s->velocity;
  refresh(e);
  if (e->past_count % SIDESLIP_SAMPLES == 0)
    assume_no_sideslip(e);
}

// True if the reading may be used.
static bool received(Estimator* e, Sensor sensor, bool same)
{
  SensorHealth* h = &e->sensor[sensor];
  h->repeats = same ? h->repeats + 1 : 0;
  if (h->repeats >= FROZEN_SAMPLES)
    return false;
  if (!h->seen)
    h->used_ms = e->now_ms;
  h->seen = true;
  h->received_ms = e->now_ms;
  return e->aligned;
}

static void judge(Estimator* e, Sensor sensor, bool believed)
{
  if (believed)
    e->sensor[sensor].used_ms = e->now_ms;
}

void estimator_gnss(Estimator* e, const GnssFix* fix)
{
  const bool same = memcmp(fix, &e->last_fix, sizeof *fix) == 0;
  e->last_fix = *fix;
  const bool silent = e->now_ms - e->sensor[SENSOR_GNSS].received_ms > SENSOR_TIMEOUT_MS;
  if (!received(e, SENSOR_GNSS, same))
    return;
  const uint32_t delay = GNSS_DELAY_MS / ESTIMATOR_PERIOD_MS;
  if (e->past_count <= delay)
    return;
  const uint32_t slot = (e->past_count - 1 - delay) % ESTIMATOR_HISTORY;
  const Vec3f position = e->past_position[slot], velocity = e->past_velocity[slot];

  // After a long gap, or if both keep disagreeing, start again from the satellites' position.
  if (silent || e->now_ms - e->sensor[SENSOR_GNSS].used_ms > FAILED_AFTER_MS)
  {
    for (int i = 0; i < N; ++i)
    {
      for (int j = 0; j < 2; ++j)
        e->covariance[POSITION + j][i] = e->covariance[i][POSITION + j] = 0;
    }
    for (int j = 0; j < 2; ++j)
      e->covariance[POSITION + j][POSITION + j] = GNSS_POSITION_ERROR * GNSS_POSITION_ERROR;
    e->state.position.x += fix->north - position.x;
    e->state.position.y += fix->east - position.y;
  }
  else
  {
    correct_one(e, POSITION, fix->north - position.x, GNSS_POSITION_ERROR);
    correct_one(e, POSITION + 1, fix->east - position.y, GNSS_POSITION_ERROR);
  }
  correct_one(e, POSITION + 2, -fix->height - position.z, GNSS_HEIGHT_ERROR);
  const bool north = correct_one(e, VELOCITY, fix->velocity.x - velocity.x, GNSS_VELOCITY_ERROR);
  const bool east = correct_one(e, VELOCITY + 1, fix->velocity.y - velocity.y, GNSS_VELOCITY_ERROR);
  correct_one(e, VELOCITY + 2, fix->velocity.z - velocity.z, GNSS_CLIMB_ERROR);
  judge(e, SENSOR_GNSS, north && east);
}

void estimator_barometer(Estimator* e, float pressure)
{
  const bool same = pressure == e->last_pressure;
  e->last_pressure = pressure;
  if (!e->aligned)
  {
    e->pressure_sum += pressure;
    ++e->pressure_samples;
  }
  if (!received(e, SENSOR_BAROMETER, same))
    return;
  const float height = (e->start_pressure - pressure) / (FLIGHT_AIR_DENSITY * FLIGHT_GRAVITY);
  judge(e, SENSOR_BAROMETER, correct_one(e, POSITION + 2, -height - e->state.position.z, BAROMETER_ERROR));
}

static bool correct_forward_speed(Estimator* e, float speed, float error)
{
  const Mat3f r = quatf_matrix(e->state.attitude);
  const Vec3f air = e->air;
  // The tube points forward, so it measures the forward part of the movement through the air.
  float slope[N] = {0};
  for (int i = 0; i < 3; ++i)
    slope[VELOCITY + i] = r.m[i][0];
  slope[ATTITUDE + 1] = -air.z;
  slope[ATTITUDE + 2] = air.y;
  slope[WIND] = -r.m[0][0];
  slope[WIND + 1] = -r.m[1][0];
  return correct(e, slope, speed - air.x, error);
}

// From here on the tube is ignored. The wind may be wrong already.
static void tube_failed(Estimator* e)
{
  e->sensor[SENSOR_AIRSPEED].failed = true;
  e->tube_failed_ms = e->tube_wrong_ms = e->now_ms;
  e->tube_wrong_yaw = e->yaw;
  e->tube_difference = e->tube_error = 0;
  e->tube_turned = false;
}

void estimator_expected_speed(Estimator* e, float speed)
{
  if (e->aligned && !estimator_sensor_ok(e, SENSOR_AIRSPEED))
    correct_forward_speed(e, speed, EXPECTED_SPEED_ERROR);
}

void estimator_check_tube(Estimator* e, float speed)
{
  if (!e->aligned || !estimator_sensor_ok(e, SENSOR_AIRSPEED))
    return;
  e->tube_error += ((speed - e->air.x) / speed - e->tube_error) * STEP / TUBE_ERROR_SMOOTHING;
  if (fabsf(e->tube_error) < TUBE_WRONG)
    return;
  tube_failed(e);
  // The wrong reading went into the wind, so that has to be found again.
  for (int i = WIND; i < N; ++i)
    e->covariance[i][i] += WIND_LOST * WIND_LOST;
}

// A blockage can come loose in flight, but a tube that is still half blocked must not count: its
// reading would slowly bend the wind. So it must agree for a while with the speed that follows from
// the satellites and the wind. Without the tube the wind is soon a guess, and on a straight line a
// wrong wind can hide a wrong tube. After a turn it no longer can, because the wind then comes from
// another side.
static bool tube_recovered(Estimator* e, float measured)
{
  SensorHealth* h = &e->sensor[SENSOR_AIRSPEED];
  const bool comparable = estimator_sensor_ok(e, SENSOR_GNSS) && measured >= TUBE_STARTS_AT;
  // Smooths gusts, which the estimate only follows later.
  e->tube_difference = comparable ? e->tube_difference + TUBE_SMOOTHING * (measured - e->air.x - e->tube_difference) : 0;
  if (!comparable || fabsf(e->tube_difference) > TUBE_AGREES)
  {
    e->tube_wrong_ms = e->now_ms;
    e->tube_wrong_yaw = e->yaw;
    e->tube_turned = false;
    return false;
  }
  if (fabsf(wrap_angle(e->yaw - e->tube_wrong_yaw)) > TUBE_TURN)
    e->tube_turned = true;
  if (e->now_ms - e->tube_wrong_ms < TUBE_AGREES_MS)
    return false;
  if (!e->tube_turned && e->now_ms - e->tube_failed_ms > WIND_KNOWN_MS)
    return false;
  h->failed = false;
  h->used_ms = e->now_ms;
  e->tube_error = 0;
  return true;
}

void estimator_airspeed(Estimator* e, float pressure)
{
  const bool same = pressure == e->last_airspeed;
  e->last_airspeed = pressure;
  const bool usable = received(e, SENSOR_AIRSPEED, same);
  const float measured = usable ? sqrtf(2 * fmaxf(pressure, 0) / FLIGHT_AIR_DENSITY) : 0;
  if (e->sensor[SENSOR_AIRSPEED].failed && !tube_recovered(e, measured))
    return;
  if (!usable)
    return;
  const bool blocked = measured < TUBE_STARTS_AT && estimator_height(e) > NOT_IN_THE_HAND;
  if (!blocked && measured < TUBE_STARTS_AT && e->air.x < SURELY_FLYING)
  {
    judge(e, SENSOR_AIRSPEED, true);
    return;
  }
  judge(e, SENSOR_AIRSPEED, !blocked && correct_forward_speed(e, measured, AIRSPEED_ERROR));
  SensorHealth* h = &e->sensor[SENSOR_AIRSPEED];
  if (e->now_ms - h->used_ms > FAILED_AFTER_MS)
  {
    tube_failed(e);
  }
}

void estimator_compass(Estimator* e, Vec3f field)
{
  const bool same = memcmp(&field, &e->compass, sizeof field) == 0;
  e->compass = field;
  if (!received(e, SENSOR_COMPASS, same))
    return;
  const Mat3f r = quatf_matrix(e->state.attitude);
  const Vec3f earth = to_earth(&r, field);
  // Only the direction is used: the field dips steeply here and says little about bank.
  const float difference = wrap_angle(MAGNETIC_DECLINATION - atan2f(earth.y, earth.x));
  float slope[N] = {0};
  for (int i = 0; i < 3; ++i)
    slope[ATTITUDE + i] = r.m[2][i];
  judge(e, SENSOR_COMPASS, correct(e, slope, difference, COMPASS_ERROR));
}
