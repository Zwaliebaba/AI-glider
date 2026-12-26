#include "flight.h"

#include <algorithm>
#include <cstdio>

namespace {

constexpr double kStep = 0.001;  // s
constexpr std::uint32_t kRadioPeriodMs = 20, kSupervisorPeriodMs = 5;
constexpr std::uint16_t kSupplyMv = 5000;
constexpr std::uint32_t kStatusPeriodMs = 20, kAutopilotPeriodMs = 10, kThrowMs = 300;
constexpr double kLaunchSpeed = 7.5;
constexpr double kServoLag = 0.04;  // s

// Outputs of the supervisor: S1 drives the ailerons, S2 the elevator and S3 the rudder.
constexpr int kAileronServo = 0, kElevatorServo = 1, kRudderServo = 2;

AircraftConfig config_of(Airframe airframe) {
    return airframe == Airframe::Span50 ? aircraft_50cm_config() : aircraft_easystar_config();
}

// An 1100 mAh lithium-polymer cell, or three cells of 2200 mAh.
double battery_joules(Airframe airframe) {
    return (airframe == Airframe::Span50 ? 3.7 : 24.4) * 3600;
}

// Full servo travel of 500 microseconds moves a surface to its mechanical limit.
double deflection(std::uint16_t us, double limit) { return (us - 1500) / 500.0 * limit; }

Vec3 hand_position() { return vec3(0, 0, -Flight::kLaunchHeight); }

}  // namespace

Flight::Flight(unsigned seed) : sensors_(seed + 1), random_(seed) {
    SupervisorConfig config = supervisor_default_config();
    // Both gliders reach 25 degrees of rudder at full travel, so 1 degree is 20 microseconds.
    config.fallback_us[kRudderServo] = 1520;
    // On the real board this stays off until stage 5.
    config.autopilot_allowed = true;
    supervisor_init(&supervisor_, &config, now_ms_);
    crsf_parser_init(&autopilot_parser_);
    channels_.fill(0);
    channels_[THROTTLE] = channels_[ARM] = channels_[AUTOPILOT] = -1;
    reset();
}

void Flight::reset() {
    const AircraftConfig config = config_of(airframe_);
    aircraft_init(&aircraft_, &config);
    aircraft_.state.position = hand_position();
    aircraft_.state.attitude = quat_from_euler(0, deg_to_rad(3), 0);
    // The glider is switched on again, so its flight computer starts by lying still.
    const ControlConfig control = airframe_ == Airframe::Span50 ? control_50cm_config() : control_easystar_config();
    autopilot_init(&autopilot_, &control);
    phase_ = Phase::Ready;
    flown_ms_ = 0;
    touchdown_ = {};
    step_supervisor();
}

void Flight::set_airframe(Airframe airframe) {
    airframe_ = airframe;
    reset();
}

void Flight::launch() {
    if (phase_ != Phase::Ready) return;
    throw_velocity_ = vec3_add(wind(), quat_rotate(aircraft_.state.attitude, vec3(kLaunchSpeed, 0, 0)));
    phase_ = Phase::Flying;
}

// The hand accelerates the glider evenly. The sensors feel that, as in reality.
void Flight::step_throw() {
    AircraftState &s = aircraft_.state;
    s.velocity = vec3_scale(throw_velocity_, static_cast<double>(flown_ms_) / kThrowMs);
    s.position = vec3_add(s.position, vec3_scale(s.velocity, kStep));
}

double Flight::airspeed() const {
    if (phase_ != Phase::Flying) return 0;
    return vec3_norm(vec3_sub(aircraft_.state.velocity, wind()));
}

double Flight::battery_left() const {
    return std::max(0.0, 1 - aircraft_.state.energy_used / battery_joules(airframe_));
}

// Wind grows with height, as over open grassland.
Vec3 Flight::wind() const {
    const double height_now = std::max(0.5, height());
    const double profile = std::log(height_now / 0.03) / std::log(10 / 0.03);
    return vec3_add(vec3(-mean_wind_ * profile, 0, 0), gust_);
}

// Gusts wander randomly and fade over about two seconds.
void Flight::step_wind() {
    std::normal_distribution<double> normal;
    const double fade = kStep / 2.0, kick = std::sqrt(2 * fade) * mean_wind_;
    gust_.x += -gust_.x * fade + 0.20 * kick * normal(random_);
    gust_.y += -gust_.y * fade + 0.20 * kick * normal(random_);
    gust_.z += -gust_.z * fade + 0.08 * kick * normal(random_);
}

// Sends the sticks through the same bytes and code as on the real board.
void Flight::step_supervisor() {
    if (radio_on_ && now_ms_ % kRadioPeriodMs == 0) {
        std::uint16_t raw[CRSF_CHANNELS];
        std::fill(std::begin(raw), std::end(raw), std::uint16_t{992});
        for (int i = 0; i < CHANNEL_COUNT; ++i) {
            const double us = 1500 + 512 * clamp(channels_[static_cast<std::size_t>(i)], -1, 1);
            raw[i] = crsf_us_to_raw(static_cast<std::uint16_t>(std::lround(us)));
        }
        std::uint8_t wire[CRSF_CHANNELS_FRAME];
        crsf_encode_channels(raw, wire);
        CrsfParser parser;
        crsf_parser_init(&parser);
        CrsfFrame frame;
        for (const std::uint8_t byte : wire) {
            if (crsf_parser_feed(&parser, byte, &frame)) {
                supervisor_radio_frame(&supervisor_, &frame, now_ms_);
            }
        }
    }
    if (now_ms_ % kSupervisorPeriodMs != 0) return;
    output_ = supervisor_update(&supervisor_, kSupplyMv, now_ms_);
    x_supervised_ = true;
    const double limit = aircraft_.config.max_deflection;
    // Pushing the stick forward gives longer pulses and must lower the nose.
    wanted_.elevator = -deflection(output_.servo_us[kElevatorServo], limit);
    wanted_.aileron = deflection(output_.servo_us[kAileronServo], limit);
    wanted_.rudder = deflection(output_.servo_us[kRudderServo], limit);
    controls_.throttle = battery_left() > 0 ? (output_.motor_us - 1000) / 1000.0 : 0;
}

// The two boards talk through the same bytes and code as over the real wire.
void Flight::step_autopilot_link() {
    std::uint8_t wire[CRSF_CHANNELS_FRAME];
    if (now_ms_ % kStatusPeriodMs == 0) {
        supervisor_status_frame(&supervisor_, wire);
        for (const std::uint8_t byte : wire) autopilot_supervisor_byte(&autopilot_, byte);
    }
    // The flight computer sends from its control loop, so a silent inertial sensor silences it.
    if (now_ms_ % kAutopilotPeriodMs == 0 && fault() != Fault::Inertial) {
        autopilot_frame(&autopilot_, wire);
        XFrame sent{now_ms_ + static_cast<std::uint32_t>(x_link_delay_ms), {}};
        std::copy(std::begin(wire), std::end(wire), sent.bytes.begin());
        x_frames_.push_back(sent);
        x_frame_sent_ = true;
    }
    while (!x_frames_.empty() && x_frames_.front().due <= now_ms_) {
        CrsfFrame frame;
        for (const std::uint8_t byte : x_frames_.front().bytes) {
            if (crsf_parser_feed(&autopilot_parser_, byte, &frame)) {
                supervisor_autopilot_frame(&supervisor_, &frame, now_ms_);
            }
        }
        x_frames_.pop_front();
    }
}

// A small servo needs about a tenth of a second for a movement.
void Flight::step_servos() {
    Controls target = wanted_;
    if (x_pwm_period_ms > 0) {
        if (now_ms_ % static_cast<std::uint32_t>(x_pwm_period_ms) == 0) x_latched_ = wanted_;
        target = x_latched_;
    }
    if (x_delay_ms > 0) {
        x_queue_.push_back(target);
        target = x_queue_.front();
        if (x_queue_.size() > static_cast<std::size_t>(x_delay_ms)) x_queue_.pop_front();
    }
    const double share = kStep / kServoLag;
    controls_.elevator += (target.elevator - controls_.elevator) * share;
    controls_.aileron += (target.aileron - controls_.aileron) * share;
    controls_.rudder += (target.rudder - controls_.rudder) * share;
}

void Flight::check_ground() {
    const AircraftState &s = aircraft_.state;
    const Panel &tip = aircraft_.panels[WING_PANELS_PER_HALF - 1];
    const double scale = aircraft_.config.span / 0.8;
    const Vec3 points[] = {vec3(0.13 * scale, 0, 0.02),
                           vec3(0, 0, 0.04),
                           vec3(-aircraft_.config.tail_arm - 0.05, 0, 0.01),
                           vec3(0, tip.position.y, tip.position.z),
                           vec3(0, -tip.position.y, tip.position.z)};
    double lowest = -1e9;
    for (const Vec3 &p : points) {
        lowest = std::max(lowest, s.position.z + quat_rotate(s.attitude, p).z);
    }
    if (lowest < 0) return;

    touchdown_.sink = s.velocity.z;
    touchdown_.distance = std::hypot(s.position.x, s.position.y);
    const bool gentle = s.velocity.z < 2.0 && airspeed() < 10 &&
                        std::fabs(rad_to_deg(quat_roll(s.attitude))) < 35 &&
                        rad_to_deg(quat_pitch(s.attitude)) > -25;
    phase_ = gentle ? Phase::Landed : Phase::Crashed;
    aircraft_.state.velocity = aircraft_.state.rates = vec3(0, 0, 0);
    aircraft_.state.position.z -= lowest;
}

void Flight::advance(double seconds) {
    pending_ms_ += seconds * 1000;
    while (pending_ms_ >= 1) {
        pending_ms_ -= 1;
        ++now_ms_;
        step_wind();
        step_autopilot_link();
        step_supervisor();
        step_servos();
        if (phase_ == Phase::Flying) {
            ++flown_ms_;
            if (flown_ms_ <= kThrowMs) step_throw();
            else for (int i = 0; i < x_substeps; ++i) aircraft_step(&aircraft_, &controls_, wind(), kStep / x_substeps);
            check_ground();
        }
        const float x_before = autopilot_.output.elevator;
        const std::uint32_t x_count = autopilot_.estimator.past_count;
        sensors_.step(aircraft_.state, hand_position(), wind(), controls_.throttle, now_ms_, autopilot_);
        if (x_trace) {
            std::printf("  %8u  rate_q %+9.5f  imu+control %-3s  autopilot elevator -> pulse %7.2f  frame %-4s  supervisor %-3s  servo pulse %4u  wanted %+8.4f deg  surface %+8.4f deg\n",
                        now_ms_, aircraft_.state.rates.y, autopilot_.estimator.past_count != x_count ? "run" : "",
                        1500.5 - 500.0 * static_cast<double>(autopilot_.output.elevator), x_frame_sent_ ? "sent" : "", x_supervised_ ? "run" : "",
                        static_cast<unsigned>(output_.servo_us[kElevatorServo]), rad_to_deg(wanted_.elevator), rad_to_deg(controls_.elevator));
            (void)x_before;
        }
        x_frame_sent_ = x_supervised_ = false;
    }
}
