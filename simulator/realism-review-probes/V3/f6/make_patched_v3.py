#!/usr/bin/env python3
"""Builds specialist F's private, patched copies of aircraft.c, flight.cpp and sensors.cpp.

Reads the repository (never writes to it) and writes aircraft_F.c, flight_F.cpp and sensors_F.cpp
beside this script, together with unified diffs against the originals. Every replacement must
match exactly once, so a changed repository makes this script fail instead of silently
patching the wrong place.
"""
import difflib
import pathlib
import sys

REPO = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else "/work/AI-glider")
HERE = pathlib.Path('/work/realism-review/V3/f6')


def patch(source: str, target: str, edits: list[tuple[str, str]]) -> None:
    original = (REPO / source).read_text()
    text = original
    for old, new in edits:
        if text.count(old) != 1:
            raise SystemExit(f"{source}: expected exactly one match for:\n{old}\n(found {text.count(old)})")
        text = text.replace(old, new)
    (HERE / target).write_text(text)
    diff = difflib.unified_diff(original.splitlines(True), text.splitlines(True), source, target)
    (HERE / (target + ".diff")).write_text("".join(diff))


patch("sim/src/aircraft.c", "aircraft_F.c", [
    ('#include <string.h>\n',
     '#include <string.h>\n\n#include "extras_F.h"\n\n'
     'ModelExtras model_extras_default(void) {\n'
     '    const ModelExtras x = {.wing_zero_lift = -4 * SIM_PI / 180, .oswald = 0.85, .wing_cm = -0.08,\n'
     '                           .wing_slope_factor = 1, .htail_slope_factor = 1, .vtail_slope_factor = 1,\n'
     '                           .downwash_factor = 1, .tail_max_lift = 0.8, .tail_cd0 = 0.025,\n'
     '                           .re_exponent = 0.5, .stall_blend = 3 * SIM_PI / 180, .plate_cap = 0.8,\n'
     '                           .plate_gain = 1.1};\n'
     '    return x;\n'
     '}\n'
     'ModelExtras g_extras = {.wing_zero_lift = -4 * SIM_PI / 180, .oswald = 0.85, .wing_cm = -0.08,\n'
     '                        .wing_slope_factor = 1, .htail_slope_factor = 1, .vtail_slope_factor = 1,\n'
     '                        .downwash_factor = 1, .tail_max_lift = 0.8, .tail_cd0 = 0.025,\n'
     '                        .re_exponent = 0.5, .stall_blend = 3 * SIM_PI / 180, .plate_cap = 0.8,\n'
     '                           .plate_gain = 1.1};\n'),
    # tail panels: lift slope factor, C_Lmax and profile drag
    ('static Panel tail_panel(PanelKind kind, double area, double aspect_ratio, Vec3 position, Vec3 up,\n'
     '                        double incidence) {',
     'static Panel tail_panel(PanelKind kind, double area, double aspect_ratio, Vec3 position, Vec3 up,\n'
     '                        double incidence, double slope_factor) {'),
    ('        .section = {.lift_slope = finite_lift_slope(aspect_ratio),\n'
     '                    .max_lift = 0.8,\n'
     '                    .profile_drag = 0.025,',
     '        .section = {.lift_slope = finite_lift_slope(aspect_ratio) * slope_factor,\n'
     '                    .max_lift = g_extras.tail_max_lift,\n'
     '                    .profile_drag = g_extras.tail_cd0,'),
    ('                         vec3(0, 0, -1), c->tail_incidence);',
     '                         vec3(0, 0, -1), c->tail_incidence, g_extras.htail_slope_factor);'),
    ('                       vec3(0, 1, 0), 0);',
     '                       vec3(0, 1, 0), 0, g_extras.vtail_slope_factor);'),
    # wing section
    ('        .lift_slope = finite_lift_slope(aspect_ratio),\n'
     '        .zero_lift_angle = deg_to_rad(-4),',
     '        .lift_slope = finite_lift_slope(aspect_ratio) * g_extras.wing_slope_factor,\n'
     '        .zero_lift_angle = g_extras.wing_zero_lift,'),
    ('        .induced_factor = 1 / (SIM_PI * aspect_ratio * 0.85),\n'
     '        .pitching_moment = -0.08,',
     '        .induced_factor = 1 / (SIM_PI * aspect_ratio * g_extras.oswald),\n'
     '        .pitching_moment = g_extras.wing_cm,'),
    # section coefficients
    ('    const double plate = clamp(1.1 * sin(2 * alpha), -0.8, 0.8);\n'
     '    const double excess = (fabs(linear) - s->max_lift) / (s->lift_slope * deg_to_rad(3));',
     '    const double plate = clamp(g_extras.plate_gain * sin(2 * alpha), -g_extras.plate_cap, g_extras.plate_cap);\n'
     '    const double excess = (fabs(linear) - s->max_lift) / (s->lift_slope * g_extras.stall_blend);'),
    ('    k.drag = s->profile_drag * sqrt(50e3 / fmax(reynolds, 10e3)) +',
     '    const double re_ratio = 50e3 / fmax(reynolds, 10e3);\n'
     '    k.drag = s->profile_drag * (g_extras.re_exponent == 0.5 ? sqrt(re_ratio) : pow(re_ratio, g_extras.re_exponent)) +'),
    ('            const double downwash = 2 * wing_lift / (SIM_PI * c->span / c->chord);',
     '            const double downwash = g_extras.downwash_factor * (2 * wing_lift / (SIM_PI * c->span / c->chord));'),
    # export the derivative
    ('static AircraftState advance(AircraftState s, const Derivative *d, double h) {',
     'void aircraft_derivative_F(const Aircraft *aircraft, const AircraftState *s, const Controls *controls,\n'
     '                           Vec3 wind, double out[6]) {\n'
     '    const Derivative d = derivative(aircraft, s, controls, wind);\n'
     '    out[0] = d.acceleration.x, out[1] = d.acceleration.y, out[2] = d.acceleration.z;\n'
     '    out[3] = d.angular_acceleration.x, out[4] = d.angular_acceleration.y, out[5] = d.angular_acceleration.z;\n'
     '}\n\n'
     'static AircraftState advance(AircraftState s, const Derivative *d, double h) {'),
])

patch("simulator/src/flight.cpp", "flight_F.cpp", [
    ('#include <algorithm>\n',
     '#include <algorithm>\n\n#include "extras_F.h"\n\n'
     'WorldExtras world_extras_default(void) {\n'
     '    WorldExtras w{};\n'
     '    w.servo_lag = 0.04, w.launch_speed = 7.5, w.gust_scale = 1, w.gust_tau = 2.0;\n'
     '    w.imu_noise_scale = 1, w.imu_offset_scale = 1, w.gnss_delay_ms = 120, w.gnss_scale = 1;\n'
     '    w.baro_scale = 1, w.airspeed_scale = 1, w.compass_scale = 1;\n'
     '    return w;\n'
     '}\n'
     'WorldExtras g_world = world_extras_default();\n'),
    ('    return airframe == Airframe::Span50 ? aircraft_50cm_config() : aircraft_easystar_config();',
     '    const int index = airframe == Airframe::Span50 ? 0 : 1;\n'
     '    if (g_world.use_config[index]) return g_world.config[index];\n'
     '    return airframe == Airframe::Span50 ? aircraft_50cm_config() : aircraft_easystar_config();'),
    ('quat_rotate(aircraft_.state.attitude, vec3(kLaunchSpeed, 0, 0))',
     'quat_rotate(aircraft_.state.attitude, vec3(g_world.launch_speed, 0, 0))'),
    ('    const double fade = kStep / 2.0, kick = std::sqrt(2 * fade) * mean_wind_;',
     '    const double fade = kStep / g_world.gust_tau, kick = std::sqrt(2 * fade) * mean_wind_ * g_world.gust_scale;'),
    ('    const double share = kStep / kServoLag;',
     '    const double share = kStep / g_world.servo_lag;'),
])

patch("simulator/src/sensors.cpp", "sensors_F.cpp", [
    ('#include <cmath>\n', '#include <cmath>\n\n#include "extras_F.h"\n'),
    ('    gyro_offset_ = noise3(deg_to_rad(0.5));\n'
     '    accel_offset_ = noise3(0.15);\n'
     '    compass_offset_ = noise3(0.02);\n'
     '    airspeed_scale_ = 1 + noise(0.03);\n'
     '    airspeed_offset_ = noise(0.3);',
     '    gyro_offset_ = noise3(deg_to_rad(0.5) * g_world.imu_offset_scale);\n'
     '    accel_offset_ = noise3(0.15 * g_world.imu_offset_scale);\n'
     '    compass_offset_ = noise3(0.02 * g_world.compass_scale);\n'
     '    airspeed_scale_ = 1 + noise(0.03 * g_world.airspeed_scale);\n'
     '    airspeed_offset_ = noise(0.3 * g_world.airspeed_scale);'),
    ('vec3_add(accel_offset_, noise3(0.05 + 0.5 * throttle)));',
     'vec3_add(accel_offset_, noise3((0.05 + 0.5 * throttle) * g_world.imu_noise_scale)));'),
    ('vec3_add(gyro_offset_, noise3(deg_to_rad(0.1 + 0.6 * throttle))));',
     'vec3_add(gyro_offset_, noise3(deg_to_rad(0.1 + 0.6 * throttle) * g_world.imu_noise_scale)));'),
    ('        const double fade = 0.1 / 60, kick = std::sqrt(2 * fade);',
     '        const double fade = 0.1 / 60, kick = std::sqrt(2 * fade) * g_world.gnss_scale;'),
    ('vec3_add(gnss_wander_, noise3(0.2)));',
     'vec3_add(gnss_wander_, noise3(0.2 * g_world.gnss_scale)));'),
    ('vec3(noise(0.08), noise(0.08), noise(0.15)));',
     'vec3(noise(0.08 * g_world.gnss_scale), noise(0.08 * g_world.gnss_scale), noise(0.15 * g_world.gnss_scale)));'),
    ('        fixes_.push_back({now + kGnssDelayMs, fix});',
     '        fixes_.push_back({now + static_cast<std::uint32_t>(g_world.gnss_delay_ms), fix});'),
    ('    pressure_wander_ += -pressure_wander_ * fade + noise(8 * std::sqrt(2 * fade));',
     '    pressure_wander_ += -pressure_wander_ * fade + noise(8 * std::sqrt(2 * fade) * g_world.baro_scale);'),
    ('+ pressure_wander_ + noise(1.5);', '+ pressure_wander_ + noise(1.5 * g_world.baro_scale);'),
    ('dynamic * airspeed_scale_ + airspeed_offset_ + noise(0.5)));',
     'dynamic * airspeed_scale_ + airspeed_offset_ + noise(0.5 * g_world.airspeed_scale)));'),
    ('vec3_add(vec3(0.03 * throttle, 0, 0.03 * throttle), noise3(0.01)));',
     'vec3_add(vec3(0.03 * throttle * g_world.compass_scale, 0, 0.03 * throttle * g_world.compass_scale),\n'
     '                                             noise3(0.01 * g_world.compass_scale)));'),
])
print("patched copies written to", HERE)
