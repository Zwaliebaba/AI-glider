#include "flight.h"

#include <algorithm>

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

Flight::Flight(unsigned seed) : sensors_(seed + 1), random_(seed), random2_(seed + 7919) {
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
    // PATCH C: the repository throws at 3 degrees nose up, wings level, heading north.
    aircraft_.state.attitude = quat_from_euler(deg_to_rad(patch.launch_roll_deg), deg_to_rad(patch.launch_pitch_deg),
                                               deg_to_rad(patch.launch_yaw_deg));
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
    // PATCH C: launch speed and whether it is meant through the air or over the ground.
    const Vec3 thrown = quat_rotate(aircraft_.state.attitude, vec3(patch.launch_speed, 0, 0));
    throw_velocity_ = patch.launch_speed_over_ground ? thrown : vec3_add(wind(), thrown);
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

// PATCH C: a smooth step from 0 to 1.
static double smooth(double x) {
    x = clamp(x, 0, 1);
    return x * x * (3 - 2 * x);
}

double Flight::mean_factor() const {
    return 1 + (patch.lull_factor - 1) * smooth((seconds_flown() - patch.lull_time) / patch.lull_seconds);
}

double Flight::mean_direction() const {
    if (now_ms_ < patch.tail_to_wind_until * 1000) return patch.wind_from_deg + 180;
    return patch.wind_from_deg + patch.shift_deg * smooth((seconds_flown() - patch.shift_time) / patch.shift_seconds);
}

// Wind grows with height, as over open grassland.
Vec3 Flight::mean_wind_vector(double at_height) const {
    const double height_now = std::max(0.5, at_height);
    const double profile = std::log(height_now / 0.03) / std::log(10 / 0.03);
    const double from = deg_to_rad(mean_direction());
    const double speed = mean_wind_ * mean_factor() * profile;
    return vec3(-speed * std::cos(from), -speed * std::sin(from), 0);
}

double Flight::thermal_up() const {
    if (patch.thermal_w == 0) return 0;
    const AircraftState &s = aircraft_.state;
    const double dx = s.position.x - patch.thermal_x, dy = s.position.y - patch.thermal_y;
    return patch.thermal_w * std::exp(-(dx * dx + dy * dy) / (patch.thermal_radius * patch.thermal_radius));
}

Vec3 Flight::wind() const {
    Vec3 w = vec3_add(mean_wind_vector(height()), gust_);
    w.z += extra_down_ - thermal_up() - patch.steady_updraught;
    return w;
}

// PATCH C: the wind over the aircraft. Models 2 to 4 let the tail meet the gust later.
WindField Flight::field() const {
    WindField f;
    f.wind = wind();
    f.wind_tail = f.wind;
    f.gust_rates = gust_rates_;
    if (patch.wind_model >= 2) {
        const int delay = std::min(kHistory - 1, static_cast<int>(std::lround(aircraft_.config.tail_arm / dryden_V / kStep)));
        const Vec3 now = history_[static_cast<std::size_t>(history_at_)];
        const Vec3 past = history_[static_cast<std::size_t>((history_at_ - delay + kHistory) % kHistory)];
        f.wind_tail = vec3_add(f.wind, vec3_sub(past, now));
    }
    return f;
}

// PATCH C: Dryden turbulence of MIL-F-8785C for heights below 1000 ft, as coded in JSBSim
// FGWinds.cpp (scales and intensities), with the full second-order forms for v and w.
void Flight::step_wind_dryden() {
    std::normal_distribution<double> normal;
    const double e1 = normal(random_), e2 = normal(random_), e3 = normal(random_);
    const double feet = clamp(height() / 0.3048, 10.0, 1000.0);
    const double wind_20ft = mean_wind_ * mean_factor() * std::log(6.096 / 0.03) / std::log(10 / 0.03);
    const double shape = 0.177 + 0.000823 * feet;
    const double sigma_w = 0.1 * wind_20ft * patch.sigma_scale;
    const double sigma_u = sigma_w / std::pow(shape, 0.4);
    const double length_w = feet * 0.3048, length_u = feet * 0.3048 / std::pow(shape, 1.2);
    // The glider crosses the frozen pattern at its speed through the mean air.
    const double speed = std::max(0.5, vec3_norm(vec3_sub(aircraft_.state.velocity, mean_wind_vector(height()))));
    const double tu = length_u / speed, tw = length_w / speed;
    dryden_sigma_u = sigma_u, dryden_sigma_w = sigma_w, dryden_Lu = length_u, dryden_Lw = length_w, dryden_V = speed;
    if (!dryden_started_) {
        // Start in the stationary state, not at zero.
        dryden_started_ = true;
        n_u_ = normal(random2_);
        n_v1_ = std::sqrt(0.5) * normal(random2_);
        n_v2_ = 0.5 * n_v1_ + std::sqrt(0.125) * normal(random2_);
        n_w1_ = std::sqrt(0.5) * normal(random2_);
        n_w2_ = 0.5 * n_w1_ + std::sqrt(0.125) * normal(random2_);
        n_p_ = normal(random2_);
    }
    n_u_ += -n_u_ * kStep / tu + std::sqrt(2 * kStep / tu) * e1;
    n_v1_ += -n_v1_ * kStep / tu + std::sqrt(kStep / tu) * e2;
    n_v2_ += (n_v1_ - n_v2_) * kStep / tu;
    n_w1_ += -n_w1_ * kStep / tw + std::sqrt(kStep / tw) * e3;
    n_w2_ += (n_w1_ - n_w2_) * kStep / tw;
    const double root3 = std::sqrt(3.0);
    const double u = sigma_u * n_u_;
    const double v = sigma_u * (root3 * n_v1_ + (1 - root3) * n_v2_);
    const double w = sigma_w * (root3 * n_w1_ + (1 - root3) * n_w2_);
    const double from = deg_to_rad(mean_direction());
    gust_ = vec3(std::cos(from) * u - std::sin(from) * v, std::sin(from) * u + std::cos(from) * v, w);
}

// Gusts wander randomly and fade over about two seconds.
void Flight::step_wind() {
    if (patch.wind_model == 0) {
        std::normal_distribution<double> normal;
        const double fade = kStep / 2.0, kick = std::sqrt(2 * fade) * mean_wind_;
        gust_.x += -gust_.x * fade + 0.20 * kick * normal(random_);
        gust_.y += -gust_.y * fade + 0.20 * kick * normal(random_);
        gust_.z += -gust_.z * fade + 0.08 * kick * normal(random_);
        if (patch.roll_gust_on_original || patch.convective_sigma_w > 0) {
            // Only for the scales of the extra processes.
            const double feet = clamp(height() / 0.3048, 10.0, 1000.0);
            dryden_sigma_w = 0.1 * mean_wind_ * mean_factor() * std::log(6.096 / 0.03) / std::log(10 / 0.03);
            dryden_Lw = feet * 0.3048;
            dryden_V = std::max(0.5, vec3_norm(vec3_sub(aircraft_.state.velocity, mean_wind_vector(height()))));
        }
    } else {
        step_wind_dryden();
    }

    std::normal_distribution<double> normal;
    const bool roll_gust = patch.wind_model >= 3 || patch.roll_gust_on_original;
    if (roll_gust) {
        const double b = aircraft_.config.span;
        double tp, sigma_p;
        if (patch.wind_model == 4) {
            tp = std::sqrt(dryden_Lw * b) / (2.6 * dryden_V);
            sigma_p = 1.9 / std::sqrt(dryden_Lw * b) * dryden_sigma_w;
        } else {
            tp = 4 * b / (SIM_PI * dryden_V);
            sigma_p = dryden_sigma_w * std::sqrt(0.8 * std::cbrt(SIM_PI * dryden_Lw / (4 * b)) * SIM_PI * SIM_PI / (8 * b * dryden_Lw));
        }
        n_p_ += -n_p_ * kStep / tp + std::sqrt(2 * kStep / tp) * normal(random2_);
        gust_rates_ = vec3(sigma_p * n_p_, 0, 0);
    }
    if (patch.convective_sigma_w > 0) {
        const double speed = std::max(0.5, vec3_norm(vec3_sub(aircraft_.state.velocity, mean_wind_vector(height()))));
        const double tc = patch.convective_length / speed;
        n_c_ += -n_c_ * kStep / tc + std::sqrt(2 * kStep / tc) * normal(random2_);
        extra_down_ = patch.convective_sigma_w * n_c_;
    }
    if (patch.thermal_w != 0 && patch.thermal_drifts) {
        const Vec3 drift = mean_wind_vector(height());
        patch.thermal_x += drift.x * kStep;
        patch.thermal_y += drift.y * kStep;
    }
    history_at_ = (history_at_ + 1) % kHistory;
    history_[static_cast<std::size_t>(history_at_)] = vec3(gust_.x, gust_.y, gust_.z + extra_down_);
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
        CrsfFrame frame;
        for (const std::uint8_t byte : wire) {
            if (crsf_parser_feed(&autopilot_parser_, byte, &frame)) {
                supervisor_autopilot_frame(&supervisor_, &frame, now_ms_);
            }
        }
    }
}

// A small servo needs about a tenth of a second for a movement.
void Flight::step_servos() {
    const double share = kStep / kServoLag;
    controls_.elevator += (wanted_.elevator - controls_.elevator) * share;
    controls_.aileron += (wanted_.aileron - controls_.aileron) * share;
    controls_.rudder += (wanted_.rudder - controls_.rudder) * share;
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
    // PATCH C: what the classification below does not look at.
    {
        int first = 0;
        double deepest = -1e9;
        for (int i = 0; i < 5; ++i) {
            const double z = s.position.z + quat_rotate(s.attitude, points[i]).z;
            if (z > deepest) deepest = z, first = i;
        }
        touchdown_.point = first;
        touchdown_.airspeed = airspeed();
        touchdown_.ground_speed = std::hypot(s.velocity.x, s.velocity.y);
        touchdown_.roll_deg = rad_to_deg(quat_roll(s.attitude));
        touchdown_.pitch_deg = rad_to_deg(quat_pitch(s.attitude));
        const double track = std::atan2(s.velocity.y, s.velocity.x);
        double drift = track - quat_yaw(s.attitude);
        while (drift > SIM_PI) drift -= 2 * SIM_PI;
        while (drift < -SIM_PI) drift += 2 * SIM_PI;
        touchdown_.drift_deg = rad_to_deg(drift);
        const Vec3 w = wind();
        touchdown_.wind_along = touchdown_.ground_speed > 0.01
                                    ? (w.x * s.velocity.x + w.y * s.velocity.y) / touchdown_.ground_speed : 0;
    }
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
            if (flown_ms_ <= kThrowMs) {
                step_throw();
                // PATCH C: rotation the hand gives at release.
                if (flown_ms_ == kThrowMs) {
                    aircraft_.state.rates = vec3(deg_to_rad(patch.launch_roll_rate_deg), deg_to_rad(patch.launch_pitch_rate_deg), 0);
                }
            } else {
                const WindField f = field();
                aircraft_step_field(&aircraft_, &controls_, &f, kStep);
            }
            check_ground();
        }
        sensors_.step(aircraft_.state, hand_position(), wind(), controls_.throttle, now_ms_, autopilot_);
    }
}
