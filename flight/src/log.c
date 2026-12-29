#include "flight/log.h"

void FlightLog(const Autopilot* _a, LogField _field, void* _context)
{
  static const char* const CHANNELS[8] = {"stick_roll_us", "stick_pitch_us", "stick_throttle_us", "stick_yaw_us",
                                          "switch_arm_us", "switch_auto_us", "channel_7_us",      "channel_8_us"};
  static const char* const SENSORS[SensorCount] = {"gnss_ok", "barometer_ok", "airspeed_ok", "compass_ok"};
  const Estimator* e = &_a->estimator;
  const EstimatorState* s = &e->state;

  // From the supervisor. While its mode is not 2 the outputs below do not reach the servos.
  for (int i = 0; i < 8; ++i)
    _field(_context, CHANNELS[i], (float)CrsfRawToUs(_a->pilotRaw[i]), 0);
  _field(_context, "supervisor_status", (float)_a->pilotRaw[AutopilotStatusChannel], 0);

  _field(_context, "autopilot_status", (float)_a->status, 0);
  _field(_context, "aligned", e->aligned ? 1.0f : 0.0f, 0);
  for (int i = 0; i < SensorCount; ++i)
    _field(_context, SENSORS[i], EstimatorSensorOk(e, (Sensor)i) ? 1.0f : 0.0f, 0);

  _field(_context, "gyro_x_deg_s", Degrees(e->lastSample.gyro.x), 1);
  _field(_context, "gyro_y_deg_s", Degrees(e->lastSample.gyro.y), 1);
  _field(_context, "gyro_z_deg_s", Degrees(e->lastSample.gyro.z), 1);
  _field(_context, "accel_x_m_s2", e->lastSample.accel.x, 2);
  _field(_context, "accel_y_m_s2", e->lastSample.accel.y, 2);
  _field(_context, "accel_z_m_s2", e->lastSample.accel.z, 2);
  _field(_context, "gnss_north_m", e->lastFix.north, 1);
  _field(_context, "gnss_east_m", e->lastFix.east, 1);
  _field(_context, "gnss_height_m", e->lastFix.height, 1);
  _field(_context, "gnss_v_north_m_s", e->lastFix.velocity.x, 2);
  _field(_context, "gnss_v_east_m_s", e->lastFix.velocity.y, 2);
  _field(_context, "gnss_v_down_m_s", e->lastFix.velocity.z, 2);
  _field(_context, "pressure_pa", e->lastPressure, 0);
  _field(_context, "airspeed_pa", e->lastAirspeed, 1);
  _field(_context, "compass_x", e->compass.x, 2);
  _field(_context, "compass_y", e->compass.y, 2);
  _field(_context, "compass_z", e->compass.z, 2);

  _field(_context, "est_north_m", s->position.x, 1);
  _field(_context, "est_east_m", s->position.y, 1);
  _field(_context, "est_height_m", EstimatorHeight(e), 2);
  _field(_context, "est_v_north_m_s", s->velocity.x, 2);
  _field(_context, "est_v_east_m_s", s->velocity.y, 2);
  _field(_context, "est_v_down_m_s", s->velocity.z, 2);
  _field(_context, "est_roll_deg", Degrees(e->roll), 1);
  _field(_context, "est_pitch_deg", Degrees(e->pitch), 1);
  _field(_context, "est_yaw_deg", Degrees(e->yaw), 1);
  _field(_context, "est_airspeed_m_s", EstimatorAirspeedNow(e), 2);
  _field(_context, "est_wind_north_m_s", s->windNorth, 2);
  _field(_context, "est_wind_east_m_s", s->windEast, 2);

  _field(_context, "cell_v", _a->cellVoltage, 2);
  _field(_context, "battery_empty", _a->batteryEmpty ? 1.0f : 0.0f, 0);
  _field(_context, "expected_speed_m_s", ControlExpectsSpeed(&_a->controller) ? _a->controller.expectedSpeed : 0, 2);

  _field(_context, "task", (float)_a->task, 0);
  _field(_context, "next_point", (float)_a->nextPoint, 0);
  _field(_context, "camera_sees", ObstaclesCanSee(&_a->obstacles, e->nowMs) ? 1.0f : 0.0f, 0);
  _field(_context, "detour", _a->detour.needed ? 1.0f : 0.0f, 0);
  _field(_context, "free_time_s", _a->detour.freeTime, 2);
  _field(_context, "obstacle_m", fminf(ObstaclesRoom(&_a->obstacles, GuidePosition(e)), 99), 1);
  _field(_context, "target_bank_deg", Degrees(_a->target.bank), 1);
  _field(_context, "target_height_m", _a->target.height, 2);
  _field(_context, "target_speed_m_s", _a->target.speed, 2);
  _field(_context, "hurry", _a->controller.hurry, 2);
  _field(_context, "target_pitch_deg", Degrees(_a->controller.pitchTarget), 1);
  _field(_context, "out_aileron", _a->output.aileron, 3);
  _field(_context, "out_elevator", _a->output.elevator, 3);
  _field(_context, "out_rudder", _a->output.rudder, 3);
  _field(_context, "out_throttle", _a->output.throttle, 3);
}
