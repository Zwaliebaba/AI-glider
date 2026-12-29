#include "flight/log.h"

void flight_log(const Autopilot* a, LogField field, void* context)
{
  static const char* const channels[8] = {"stick_roll_us", "stick_pitch_us", "stick_throttle_us", "stick_yaw_us",
                                          "switch_arm_us", "switch_auto_us", "channel_7_us",      "channel_8_us"};
  static const char* const sensors[SENSOR_COUNT] = {"gnss_ok", "barometer_ok", "airspeed_ok", "compass_ok"};
  const Estimator* e = &a->estimator;
  const EstimatorState* s = &e->state;

  // From the supervisor. While its mode is not 2 the outputs below do not reach the servos.
  for (int i = 0; i < 8; ++i)
    field(context, channels[i], (float)crsf_raw_to_us(a->pilot_raw[i]), 0);
  field(context, "supervisor_status", (float)a->pilot_raw[AUTOPILOT_STATUS_CHANNEL], 0);

  field(context, "autopilot_status", (float)a->status, 0);
  field(context, "aligned", e->aligned ? 1.0f : 0.0f, 0);
  for (int i = 0; i < SENSOR_COUNT; ++i)
    field(context, sensors[i], estimator_sensor_ok(e, (Sensor)i) ? 1.0f : 0.0f, 0);

  field(context, "gyro_x_deg_s", degrees(e->last_sample.gyro.x), 1);
  field(context, "gyro_y_deg_s", degrees(e->last_sample.gyro.y), 1);
  field(context, "gyro_z_deg_s", degrees(e->last_sample.gyro.z), 1);
  field(context, "accel_x_m_s2", e->last_sample.accel.x, 2);
  field(context, "accel_y_m_s2", e->last_sample.accel.y, 2);
  field(context, "accel_z_m_s2", e->last_sample.accel.z, 2);
  field(context, "gnss_north_m", e->last_fix.north, 1);
  field(context, "gnss_east_m", e->last_fix.east, 1);
  field(context, "gnss_height_m", e->last_fix.height, 1);
  field(context, "gnss_v_north_m_s", e->last_fix.velocity.x, 2);
  field(context, "gnss_v_east_m_s", e->last_fix.velocity.y, 2);
  field(context, "gnss_v_down_m_s", e->last_fix.velocity.z, 2);
  field(context, "pressure_pa", e->last_pressure, 0);
  field(context, "airspeed_pa", e->last_airspeed, 1);
  field(context, "compass_x", e->compass.x, 2);
  field(context, "compass_y", e->compass.y, 2);
  field(context, "compass_z", e->compass.z, 2);

  field(context, "est_north_m", s->position.x, 1);
  field(context, "est_east_m", s->position.y, 1);
  field(context, "est_height_m", estimator_height(e), 2);
  field(context, "est_v_north_m_s", s->velocity.x, 2);
  field(context, "est_v_east_m_s", s->velocity.y, 2);
  field(context, "est_v_down_m_s", s->velocity.z, 2);
  field(context, "est_roll_deg", degrees(e->roll), 1);
  field(context, "est_pitch_deg", degrees(e->pitch), 1);
  field(context, "est_yaw_deg", degrees(e->yaw), 1);
  field(context, "est_airspeed_m_s", estimator_airspeed_now(e), 2);
  field(context, "est_wind_north_m_s", s->wind_north, 2);
  field(context, "est_wind_east_m_s", s->wind_east, 2);

  field(context, "cell_v", a->cell_voltage, 2);
  field(context, "battery_empty", a->battery_empty ? 1.0f : 0.0f, 0);
  field(context, "expected_speed_m_s", control_expects_speed(&a->controller) ? a->controller.expected_speed : 0, 2);

  field(context, "task", (float)a->task, 0);
  field(context, "next_point", (float)a->next_point, 0);
  field(context, "camera_sees", obstacles_can_see(&a->obstacles, e->now_ms) ? 1.0f : 0.0f, 0);
  field(context, "detour", a->detour.needed ? 1.0f : 0.0f, 0);
  field(context, "free_time_s", a->detour.free_time, 2);
  field(context, "obstacle_m", fminf(obstacles_room(&a->obstacles, guide_position(e)), 99), 1);
  field(context, "target_bank_deg", degrees(a->target.bank), 1);
  field(context, "target_height_m", a->target.height, 2);
  field(context, "target_speed_m_s", a->target.speed, 2);
  field(context, "hurry", a->controller.hurry, 2);
  field(context, "target_pitch_deg", degrees(a->controller.pitch_target), 1);
  field(context, "out_aileron", a->output.aileron, 3);
  field(context, "out_elevator", a->output.elevator, 3);
  field(context, "out_rudder", a->output.rudder, 3);
  field(context, "out_throttle", a->output.throttle, 3);
}
