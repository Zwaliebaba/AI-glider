#include "flight.h"

#include <algorithm>

#include "hooks.h"
extern "C" {
#include "aircraft_v2.h"
}
Hooks g_h;  // verifier 2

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
    random2_.seed(seed * 7919u + 13u);   // verifier 2: the roll gust has its own stream, different for every seed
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
    Vec3 w = vec3_add(vec3(-mean_wind_ * profile, 0, 0), gust_);
    if (g_h.updraught != 0) w.z -= g_h.updraught;  // verifier 2: rising air is negative z
    if (g_h.thermal_core != 0) {                    // verifier 2
        const double t = (now_ms_ - static_cast<double>(g_h.thermal_t0_ms)) * kStep;
        const double cx = g_h.thermal_x0 + g_h.thermal_drift_x * t, cy = g_h.thermal_y0 + g_h.thermal_drift_y * t;
        const double dx = aircraft_.state.position.x - cx, dy = aircraft_.state.position.y - cy;
        w.z -= g_h.thermal_core * std::exp(-(dx * dx + dy * dy) / (g_h.thermal_radius * g_h.thermal_radius));
    }
    return w;
}

// Gusts wander randomly and fade over about two seconds.
void Flight::step_wind() {
    std::normal_distribution<double> normal;
    if (g_h.gust_model == 1 || g_h.roll_gust) {
        // verifier 2: MIL-F-8785C, low altitude (h in feet, 10..1000): sigma_w = 0.1 W20, sigma_u = sigma_v =
        // sigma_w / (0.177 + 0.000823 h)^0.4, L_w = h, L_u = L_v = h / (0.177 + 0.000823 h)^1.2.
        // Spectra: u first order; v and w (1 + sqrt3 tau s) / (1 + tau s)^2, tau = L / V, V the airspeed.
        const double feet = clamp(height() / 0.3048, 10.0, 1000.0);
        const double w20 = mean_wind_ * std::log(6.096 / 0.03) / std::log(10 / 0.03);
        const double shape = 0.177 + 0.000823 * feet;
        const double sw = 0.1 * w20, su = sw / std::pow(shape, 0.4);
        const double lw = feet * 0.3048, lu = lw / std::pow(shape, 1.2);
        const double profile = std::log(std::max(0.5, height()) / 0.03) / std::log(10 / 0.03);
        const Vec3 mean = vec3(-mean_wind_ * profile, 0, 0);
        const double v = std::max(1.0, vec3_norm(vec3_sub(aircraft_.state.velocity, mean)));
        if (g_h.gust_model == 1) {
            const double tu = lu / v, tw = lw / v, r3 = std::sqrt(3.0);
            du_ += -du_ * kStep / tu + std::sqrt(2 * kStep / tu) * normal(random_);
            dv1_ += -dv1_ * kStep / tu + std::sqrt(kStep / tu) * normal(random_);
            dv2_ += (dv1_ - dv2_) * kStep / tu;
            dw1_ += -dw1_ * kStep / tw + std::sqrt(kStep / tw) * normal(random_);
            dw2_ += (dw1_ - dw2_) * kStep / tw;
            gust_ = vec3(su * du_, su * (r3 * dv1_ + (1 - r3) * dv2_), sw * (r3 * dw1_ + (1 - r3) * dw2_));
        }
        if (g_h.roll_gust) {
            const double b = aircraft_.config.span;
            const double tp = 4 * b / (SIM_PI * v);
            const double sp = sw * std::sqrt(0.8 * std::cbrt(SIM_PI * lw / (4 * b)) * SIM_PI * SIM_PI / (8 * b * lw));
            std::normal_distribution<double> normal2;   // its own object: the library caches the second value of a pair
            dp_ += -dp_ * kStep / tp + std::sqrt(2 * kStep / tp) * normal2(random2_);
            gust_roll_ = sp * dp_;
        }
        if (g_h.gust_model == 1) return;
    }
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
    if (!g_h.servo) {
        const double share = kStep / kServoLag;
        controls_.elevator += (wanted_.elevator - controls_.elevator) * share;
        controls_.aileron += (wanted_.aileron - controls_.aileron) * share;
        controls_.rudder += (wanted_.rudder - controls_.rudder) * share;
        return;
    }
    // verifier 2: delay, pulse latch, delay, lag, then a fixed offset at the surface.
    Controls command = wanted_;
    if (g_h.pre_delay_ms > 0) {
        pre_.push_back(command);
        if (pre_.size() > g_h.pre_delay_ms) { command = pre_.front(); pre_.pop_front(); } else command = pre_.front();
    }
    if (g_h.pwm_period_ms > 0) {
        if (now_ms_ % g_h.pwm_period_ms == g_h.pwm_phase_ms) latched_ = command;
        command = latched_;
    }
    if (g_h.post_delay_ms > 0) {
        post_.push_back(command);
        if (post_.size() > g_h.post_delay_ms) { command = post_.front(); post_.pop_front(); } else command = post_.front();
    }
    const double share = kStep / g_h.servo_tau;
    servo_.elevator += (command.elevator - servo_.elevator) * share;
    servo_.aileron += (command.aileron - servo_.aileron) * share;
    servo_.rudder += (command.rudder - servo_.rudder) * share;
    controls_.elevator = servo_.elevator + g_h.servo_offset[0];
    controls_.aileron = servo_.aileron + g_h.servo_offset[1];
    controls_.rudder = servo_.rudder + g_h.servo_offset[2];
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
            else if (g_h.roll_gust) v2_aircraft_step(&aircraft_, &controls_, wind(), gust_roll_, kStep);  // verifier 2
            else aircraft_step(&aircraft_, &controls_, wind(), kStep);
            check_ground();
        }
        sensors_.step(aircraft_.state, hand_position(), wind(), controls_.throttle, now_ms_, autopilot_);
    }
}
