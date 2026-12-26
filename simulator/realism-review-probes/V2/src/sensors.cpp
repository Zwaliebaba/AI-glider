#include "sensors.h"

#include <algorithm>
#include <cmath>

#include "hooks.h"

namespace {

constexpr double kStep = 0.001;                      // s
constexpr std::uint32_t kGnssPeriodMs = 100, kGnssDelayMs = 120, kSlowPeriodMs = 20;
constexpr double kPressure = 101325;                 // Pa on the ground
constexpr double kAccelRange = 16 * SIM_GRAVITY;
// The Earth's field in the Netherlands points 67 degrees down and 2.5 degrees east of north.
constexpr double kDip = 67, kDeclination = 2.5;

Vec3f narrow(Vec3 v) { return vec3f(static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)); }

}  // namespace

Sensors::Sensors(unsigned seed) : random_(seed) {
    gyro_offset_ = noise3(deg_to_rad(0.5));
    accel_offset_ = noise3(0.15);
    compass_offset_ = noise3(0.02);
    airspeed_scale_ = 1 + noise(0.03);
    airspeed_offset_ = noise(0.3);
}

void Sensors::step(const AircraftState &s, Vec3 start, Vec3 wind, double throttle, std::uint32_t now,
                   Autopilot &autopilot) {
    Estimator &estimator = autopilot.estimator;

    // The inertial sensor feels every push, also that of the throwing hand. The motor shakes it.
    const Vec3 acceleration = vec3_scale(vec3_sub(s.velocity, last_velocity_), 1 / kStep);
    last_velocity_ = s.velocity;
    Vec3 felt = quat_unrotate(s.attitude, vec3_sub(acceleration, vec3(0, 0, SIM_GRAVITY)));
    felt = vec3(clamp(felt.x, -kAccelRange, kAccelRange), clamp(felt.y, -kAccelRange, kAccelRange),
                clamp(felt.z, -kAccelRange, kAccelRange));
    accel_sum_ = vec3_add(accel_sum_, felt);
    gyro_sum_ = vec3_add(gyro_sum_, s.rates);
    if (++samples_ == ESTIMATOR_PERIOD_MS) {
        const Vec3 accel = vec3_add(vec3_scale(accel_sum_, 1.0 / samples_), vec3_add(accel_offset_, noise3(0.05 + 0.5 * throttle)));
        Vec3 gyro = vec3_add(vec3_scale(gyro_sum_, 1.0 / samples_),
                                   vec3_add(gyro_offset_, noise3(deg_to_rad(0.1 + 0.6 * throttle))));
        if (now >= g_h.start_ms) gyro = vec3_add(gyro, vec3(g_h.gyro_step[0], g_h.gyro_step[1], g_h.gyro_step[2]));  // verifier 2
        const ImuSample sample = {narrow(gyro), narrow(accel)};
        if (fault_ != Fault::Inertial) autopilot_imu(&autopilot, &sample, now);
        accel_sum_ = gyro_sum_ = vec3(0, 0, 0);
        samples_ = 0;
    }

    if (now % kGnssPeriodMs == 0) {
        // The position wanders slowly by a metre or two, because satellites and air change.
        const double fade = 0.1 / 60, kick = std::sqrt(2 * fade);
        gnss_wander_ = vec3_add(vec3_scale(gnss_wander_, 1 - fade), vec3(noise(1.2 * kick), noise(1.2 * kick), noise(2.5 * kick)));
        const Vec3 position = vec3_add(vec3_sub(s.position, start), vec3_add(gnss_wander_, noise3(0.2)));
        const Vec3 velocity = vec3_add(s.velocity, vec3(noise(0.08), noise(0.08), noise(0.15)));
        GnssFix fix{};
        fix.north = static_cast<float>(position.x);
        fix.east = static_cast<float>(position.y);
        fix.height = static_cast<float>(-position.z);
        fix.velocity = narrow(velocity);
        fixes_.push_back({now + kGnssDelayMs, fix});
    }
    if (!fixes_.empty() && fixes_.front().due_ms == now) {
        if (fault_ != Fault::Gnss) estimator_gnss(&estimator, &fixes_.front().fix);
        fixes_.pop_front();
    }

    if (now % kSlowPeriodMs != 0) return;
    const Vec3 air = quat_unrotate(s.attitude, vec3_sub(s.velocity, wind));
    const double fade = 0.02 / 300;
    pressure_wander_ += -pressure_wander_ * fade + noise(8 * std::sqrt(2 * fade));
    // verifier 2: the random draws stay in the original order.
    const double baro_true = kPressure + s.position.z * SIM_AIR_DENSITY * SIM_GRAVITY + pressure_wander_;
    const double baro_noise = noise(1.5);
    const bool fault_on = now >= g_h.start_ms;
    if (!fault_on || !g_h.baro_stuck) baro_held_ = baro_true;
    double pressure = (g_h.baro_stuck && fault_on ? baro_held_ : baro_true) + baro_noise;
    if (g_h.baro_frozen && fault_on) pressure = baro_last_; else baro_last_ = pressure;
    if (fault_ != Fault::Barometer) estimator_barometer(&estimator, static_cast<float>(pressure));

    // A blocked tube keeps the static pressure and reads nothing.
    double dynamic = fault_ == Fault::Airspeed ? 0 : 0.5 * SIM_AIR_DENSITY * std::max(0.0, air.x) * vec3_norm(air);
    if (g_h.airspeed_gain != 1) dynamic *= g_h.airspeed_gain;                      // verifier 2
    if (fault_on && g_h.airspeed_fault_gain != 1) dynamic *= g_h.airspeed_fault_gain;  // verifier 2
    if (!fault_on || !g_h.airspeed_stuck) dynamic_held_ = dynamic;
    if (fault_on && g_h.airspeed_stuck) dynamic = dynamic_held_;
    double tube = dynamic * airspeed_scale_ + airspeed_offset_ + noise(0.5);
    if (g_h.airspeed_frozen && fault_on) tube = tube_last_; else tube_last_ = tube;
    estimator_airspeed(&estimator, static_cast<float>(tube));

    const Vec3 field = vec3(std::cos(deg_to_rad(kDip)) * std::cos(deg_to_rad(kDeclination)),
                            std::cos(deg_to_rad(kDip)) * std::sin(deg_to_rad(kDeclination)), std::sin(deg_to_rad(kDip)));
    Vec3 disturbed = vec3_add(vec3_add(quat_unrotate(s.attitude, field), compass_offset_),
                                    vec3_add(vec3(0.03 * throttle, 0, 0.03 * throttle), noise3(0.01)));
    disturbed = vec3_add(disturbed, vec3(g_h.compass_offset[0], g_h.compass_offset[1], g_h.compass_offset[2]));  // verifier 2
    if (fault_ != Fault::Compass) estimator_compass(&estimator, narrow(disturbed));
}
