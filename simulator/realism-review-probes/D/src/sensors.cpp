// Review D: patched copy of simulator/src/sensors.cpp. Every original statement is kept in its
// original order; additions are marked "review D" and do nothing while g_inject has its defaults.
#include "sensors.h"

#include <algorithm>
#include <cmath>

#include "inject.h"

Inject g_inject;  // review D

namespace {

constexpr double kStep = 0.001;                      // s
constexpr std::uint32_t kGnssPeriodMs = 100, kSlowPeriodMs = 20;
constexpr double kPressure = 101325;                 // Pa on the ground
// The Earth's field in the Netherlands points 67 degrees down and 2.5 degrees east of north.
constexpr double kDip = 67, kDeclination = 2.5;

Vec3f narrow(Vec3 v) { return vec3f(static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)); }

Vec3 of(const double v[3]) { return vec3(v[0], v[1], v[2]); }  // review D

}  // namespace

Sensors::Sensors(unsigned seed) : random_(seed), extra_random_(seed * 7919u + 17u) {
    gyro_offset_ = noise3(deg_to_rad(0.5));
    accel_offset_ = noise3(0.15);
    compass_offset_ = noise3(0.02);
    airspeed_scale_ = 1 + noise(0.03);
    airspeed_offset_ = noise(0.3);
}

void Sensors::step(const AircraftState &s, Vec3 start, Vec3 wind, double throttle, std::uint32_t now,
                   Autopilot &autopilot) {
    Estimator &estimator = autopilot.estimator;
    const Inject &j = g_inject;                                            // review D
    const bool active = now >= j.start_ms;                                 // review D
    const double since = active ? (now - j.start_ms) * kStep : 0;          // review D
    const double kAccelRange = j.accel_range;                              // review D: was a constant

    // The inertial sensor feels every push, also that of the throwing hand. The motor shakes it.
    const Vec3 acceleration = vec3_scale(vec3_sub(s.velocity, last_velocity_), 1 / kStep);
    last_velocity_ = s.velocity;
    Vec3 felt = quat_unrotate(s.attitude, vec3_sub(acceleration, vec3(0, 0, SIM_GRAVITY)));
    Vec3 turning = s.rates;  // review D: was used directly
    if (j.imu) {             // review D
        const double thr = clamp(throttle, 0.0, 1.0);
        // Lever arm: a sensor away from the centre of gravity also feels the rotation.
        const Vec3 angular_acceleration = vec3_scale(vec3_sub(s.rates, last_rates_), 1 / kStep);
        const Vec3 arm = of(j.imu_arm);
        felt = vec3_add(felt, vec3_add(vec3_cross(angular_acceleration, arm),
                                       vec3_cross(s.rates, vec3_cross(s.rates, arm))));
        // Vibration of the drive: a tone at the speed of the propeller. An imbalance turns about
        // the body x axis, so y and z are a quarter turn apart.
        const double hz = j.vib_hz_fixed > 0 ? j.vib_hz_fixed : j.vib_hz * std::sqrt(thr);
        vib_phase_ = std::fmod(vib_phase_ + 2 * SIM_PI * hz * kStep, 2 * SIM_PI);
        const double sine = std::sin(vib_phase_), cosine = std::cos(vib_phase_);
        felt = vec3_add(felt, vec3(j.vib_accel[0] * thr * sine, j.vib_accel[1] * thr * cosine, j.vib_accel[2] * thr * sine));
        turning = vec3_add(turning, vec3(j.vib_gyro[0] * thr * sine, j.vib_gyro[1] * thr * cosine, j.vib_gyro[2] * thr * sine));
        if (j.vib_white_accel > 0) felt = vec3_add(felt, vec3(extra(j.vib_white_accel * thr), extra(j.vib_white_accel * thr), extra(j.vib_white_accel * thr)));
        if (j.vib_white_gyro > 0) turning = vec3_add(turning, vec3(extra(j.vib_white_gyro * thr), extra(j.vib_white_gyro * thr), extra(j.vib_white_gyro * thr)));
        // Mounting error: the sensor's axes are turned against the body's.
        const Quat tilt = quat_from_euler(j.imu_tilt[0], j.imu_tilt[1], j.imu_tilt[2]);
        felt = vec3_scale(quat_unrotate(tilt, felt), 1 + j.accel_scale);
        turning = vec3_scale(quat_unrotate(tilt, turning), 1 + j.gyro_scale);
        if (j.gyro_range > 0) {
            turning = vec3(clamp(turning.x, -j.gyro_range, j.gyro_range), clamp(turning.y, -j.gyro_range, j.gyro_range),
                           clamp(turning.z, -j.gyro_range, j.gyro_range));
        }
    }
    last_rates_ = s.rates;  // review D
    felt = vec3(clamp(felt.x, -kAccelRange, kAccelRange), clamp(felt.y, -kAccelRange, kAccelRange),
                clamp(felt.z, -kAccelRange, kAccelRange));
    accel_sum_ = vec3_add(accel_sum_, felt);
    gyro_sum_ = vec3_add(gyro_sum_, turning);
    if (++samples_ == ESTIMATOR_PERIOD_MS) {
        Vec3 accel = vec3_add(vec3_scale(accel_sum_, 1.0 / samples_), vec3_add(accel_offset_, noise3(0.05 + 0.5 * throttle)));
        Vec3 gyro = vec3_add(vec3_scale(gyro_sum_, 1.0 / samples_),
                             vec3_add(gyro_offset_, noise3(deg_to_rad(0.1 + 0.6 * throttle))));
        if (j.imu && active) {  // review D
            accel = vec3_add(accel, vec3_add(of(j.accel_step), vec3_scale(of(j.accel_ramp), since)));
            gyro = vec3_add(gyro, vec3_add(of(j.gyro_step), vec3_scale(of(j.gyro_ramp), since)));
        }
        ImuSample sample = {narrow(gyro), narrow(accel)};
        if (j.imu_frozen && active) sample = last_imu_;  // review D
        const bool lost = j.imu_drop > 0 && extra_uniform_(extra_random_) < j.imu_drop;  // review D
        last_imu_ = sample;                                                              // review D
        if (fault_ != Fault::Inertial && !lost) autopilot_imu(&autopilot, &sample, now);
        accel_sum_ = gyro_sum_ = vec3(0, 0, 0);
        samples_ = 0;
    }

    if (now % kGnssPeriodMs == 0) {
        // The position wanders slowly by a metre or two, because satellites and air change.
        const double fade = 0.1 / 60, kick = std::sqrt(2 * fade);
        gnss_wander_ = vec3_add(vec3_scale(gnss_wander_, 1 - fade), vec3(noise(1.2 * kick), noise(1.2 * kick), noise(2.5 * kick)));
        // review D: the true part and the error part are kept apart; the order of the random draws
        // is that of the original expressions.
        const Vec3 position_error = vec3_add(gnss_wander_, noise3(0.2));
        const Vec3 velocity_error = vec3(noise(0.08), noise(0.08), noise(0.15));
        Vec3 true_position = vec3_sub(s.position, start), true_velocity = s.velocity;
        if (j.gnss_filter_tau > 0) {  // review D: the receiver's own filter lags the velocity
            if (!gnss_filter_started_) gnss_filtered_velocity_ = true_velocity;
            gnss_filter_started_ = true;
            const double share = 1 - std::exp(-0.1 / j.gnss_filter_tau);
            gnss_filtered_velocity_ = vec3_add(gnss_filtered_velocity_, vec3_scale(vec3_sub(true_velocity, gnss_filtered_velocity_), share));
            true_velocity = gnss_filtered_velocity_;
        }
        Vec3 position = vec3_add(true_position, j.gnss_noise_gain == 1 ? position_error : vec3_scale(position_error, j.gnss_noise_gain));
        Vec3 velocity = vec3_add(true_velocity, j.gnss_noise_gain == 1 ? velocity_error : vec3_scale(velocity_error, j.gnss_noise_gain));
        if (active) {  // review D
            position = vec3_add(position, vec3_scale(of(j.gnss_ramp), since));
            if (since < j.gnss_jump_seconds) {
                position = vec3_add(position, of(j.gnss_jump));
                velocity = vec3_add(velocity, of(j.gnss_vel_step));
            }
        }
        GnssFix fix{};
        fix.north = static_cast<float>(position.x);
        fix.east = static_cast<float>(position.y);
        fix.height = static_cast<float>(-position.z);
        fix.velocity = narrow(velocity);
        if (j.gnss_frozen && active) fix = last_fix_;  // review D
        else last_fix_ = fix;                          // review D
        fixes_.push_back({now + j.gnss_delay_ms, fix});
    }
    if (!fixes_.empty() && fixes_.front().due_ms == now) {
        bool outage = false;  // review D
        if (active && j.gnss_outage_period > 0) outage = std::fmod(since, j.gnss_outage_period) < j.gnss_outage_length;
        if (fault_ != Fault::Gnss && !outage) estimator_gnss(&estimator, &fixes_.front().fix);
        fixes_.pop_front();
    }

    if (now % kSlowPeriodMs != 0) return;
    const Vec3 air = quat_unrotate(s.attitude, vec3_sub(s.velocity, wind));
    const double fade = 0.02 / 300;
    pressure_wander_ += -pressure_wander_ * fade + noise(8 * std::sqrt(2 * fade));
    double pressure = kPressure + s.position.z * SIM_AIR_DENSITY * SIM_GRAVITY + pressure_wander_ + noise(1.5);
    {  // review D: static-pressure errors and faults
        const double free_stream = 0.5 * SIM_AIR_DENSITY * vec3_dot(air, air);
        pressure += j.baro_cp * free_stream + j.baro_throttle * throttle;
        if (j.baro_noise > 0) pressure += extra(j.baro_noise);
        if (active) pressure += j.baro_step + j.baro_ramp * since;
        if (j.baro_frozen && active) pressure = last_pressure_;
        last_pressure_ = pressure;
    }
    if (fault_ != Fault::Barometer) estimator_barometer(&estimator, static_cast<float>(pressure));

    // A blocked tube keeps the static pressure and reads nothing.
    const double dynamic = fault_ == Fault::Airspeed ? 0 : 0.5 * SIM_AIR_DENSITY * std::max(0.0, air.x) * vec3_norm(air);
    double reading = dynamic * airspeed_scale_ + airspeed_offset_ + noise(0.5);
    {  // review D: installation error and faults
        reading += dynamic * airspeed_scale_ * j.pitot_scale + j.pitot_offset + j.pitot_throttle * throttle;
        if (active) reading += dynamic * airspeed_scale_ * (1 + j.pitot_scale) * j.pitot_fault_scale + j.pitot_ramp * since;
        if (j.pitot_frozen && active) reading = last_dynamic_;
        last_dynamic_ = reading;
    }
    estimator_airspeed(&estimator, static_cast<float>(reading));

    const Vec3 field = vec3(std::cos(deg_to_rad(kDip)) * std::cos(deg_to_rad(kDeclination)),
                            std::cos(deg_to_rad(kDip)) * std::sin(deg_to_rad(kDeclination)), std::sin(deg_to_rad(kDip)));
    Vec3 disturbed = vec3_add(vec3_add(quat_unrotate(s.attitude, field), compass_offset_),
                              vec3_add(vec3(0.03 * throttle, 0, 0.03 * throttle), noise3(0.01)));
    {  // review D: uncalibrated offsets, soft iron, the field of the motor current
        const Vec3 body = quat_unrotate(s.attitude, field);
        disturbed = vec3_add(disturbed, vec3(body.x * j.compass_soft[0], body.y * j.compass_soft[1], body.z * j.compass_soft[2]));
        disturbed = vec3_add(disturbed, vec3_add(of(j.compass_hard), vec3_scale(of(j.compass_throttle), throttle)));
        if (active) disturbed = vec3_add(disturbed, of(j.compass_step));
    }
    Vec3f reading_field = narrow(disturbed);
    if (j.compass_frozen && active) reading_field = last_field_;  // review D
    last_field_ = reading_field;                                   // review D
    if (fault_ != Fault::Compass) estimator_compass(&estimator, reading_field);
}
