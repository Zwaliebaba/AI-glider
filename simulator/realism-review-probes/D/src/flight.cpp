// Review D: patched copy of simulator/src/flight.cpp. Additions are marked "review D" and do
// nothing while g_inject has its defaults.
#include "flight.h"

#include <algorithm>

#include "inject.h"

namespace {

constexpr double kStep = 0.001;  // s
constexpr std::uint32_t kRadioPeriodMs = 20, kSupervisorPeriodMs = 5;
constexpr std::uint32_t kStatusPeriodMs = 20, kAutopilotPeriodMs = 10, kThrowMs = 300;
constexpr double kLaunchSpeed = 7.5;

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
    config.fallback_us[kRudderServo] = g_inject.fallback_rudder_us;  // review D: was 1520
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
    body_drag_area_ = config.body_drag_area;  // review D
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
    // review D: lost frames and fades of the radio link.
    bool heard = radio_on_;
    if (heard && now_ms_ % kRadioPeriodMs == 0) {
        const Inject &j = g_inject;
        if (j.radio_loss > 0 && std::uniform_real_distribution<double>(0, 1)(extra_random_) < j.radio_loss) heard = false;
        if (j.radio_fade_period > 0 && now_ms_ >= j.start_ms &&
            std::fmod((now_ms_ - j.start_ms) * kStep, j.radio_fade_period) < j.radio_fade_length) heard = false;
    }
    if (heard && now_ms_ % kRadioPeriodMs == 0) {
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
    output_ = supervisor_update(&supervisor_, g_inject.supply_mv, now_ms_);  // review D: was 5000
    const double limit = aircraft_.config.max_deflection;
    // Pushing the stick forward gives longer pulses and must lower the nose.
    wanted_.elevator = -deflection(output_.servo_us[kElevatorServo], limit);
    wanted_.aileron = deflection(output_.servo_us[kAileronServo], limit);
    wanted_.rudder = deflection(output_.servo_us[kRudderServo], limit);
    controls_.throttle = battery_left() > 0 ? (output_.motor_us - 1000) / 1000.0 : 0;
    throttle_wanted_ = controls_.throttle;  // review D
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
    const Inject &j = g_inject;  // review D
    if (j.motor_tau > 0 || j.thrust_gain != 1 || j.throttle_power != 1) {  // review D: the drive
        const double wanted = j.thrust_gain * std::pow(clamp(throttle_wanted_, 0.0, 1.0), j.throttle_power);
        thrust_ = j.motor_tau > 0 ? thrust_ + (wanted - thrust_) * kStep / j.motor_tau : wanted;
        controls_.throttle = thrust_;
    }
    if (!j.servo) {
        const double share = kStep / j.servo_tau;  // review D: was the constant 0.04 s
        controls_.elevator += (wanted_.elevator - controls_.elevator) * share;
        controls_.aileron += (wanted_.aileron - controls_.aileron) * share;
        controls_.rudder += (wanted_.rudder - controls_.rudder) * share;
        return;
    }
    // review D: a servo as it is built. The pulse train passes a command on once per period, the
    // servo waits, then turns at a limited rate and ignores small errors; the linkage has play.
    Controls command = wanted_;
    if (j.pwm_period_ms > 0) {
        if (now_ms_ % j.pwm_period_ms == j.pwm_phase_ms) latched_ = wanted_;
        command = latched_;
    }
    if (j.servo_dead_ms > 0) {
        pipeline_.push_back(command);
        if (pipeline_.size() > j.servo_dead_ms + 1) pipeline_.pop_front();
        command = pipeline_.size() == j.servo_dead_ms + 1 ? pipeline_.front() : Controls{};
    }
    const auto move = [&j](double &servo, double &surface, double goal, double offset) {
        double error = goal - servo;
        if (std::fabs(error) < j.servo_deadband) error = 0;
        double rate = error / j.servo_tau;
        if (j.servo_rate > 0) rate = clamp(rate, -j.servo_rate, j.servo_rate);
        servo += rate * kStep;
        const double shown = servo + offset, play = j.servo_backlash / 2;
        if (shown - surface > play) surface = shown - play;
        else if (shown - surface < -play) surface = shown + play;
    };
    move(servo_.elevator, controls_.elevator, command.elevator, j.servo_offset[0]);
    move(servo_.aileron, controls_.aileron, command.aileron, j.servo_offset[1]);
    move(servo_.rudder, controls_.rudder, command.rudder, j.servo_offset[2]);
}

// review D: the hand that holds the glider before the throw is not a table.
void Flight::step_hand() {
    const Inject &j = g_inject;
    const double t = now_ms_ * kStep;
    const double sway = j.hand_sway_rate * std::sin(2 * SIM_PI * t / j.hand_sway_period);
    const double tremor = j.hand_tremor_rate * std::sin(2 * SIM_PI * 9 * t);
    AircraftState &s = aircraft_.state;
    s.rates = vec3(0.5 * sway + tremor, sway + 0.7 * tremor, -0.5 * sway + 0.5 * tremor);
    const Quat q = s.attitude;
    const Vec3 w = s.rates;
    Quat next = q;
    next.w += 0.5 * (-q.x * w.x - q.y * w.y - q.z * w.z) * kStep;
    next.x += 0.5 * (q.w * w.x + q.y * w.z - q.z * w.y) * kStep;
    next.y += 0.5 * (q.w * w.y - q.x * w.z + q.z * w.x) * kStep;
    next.z += 0.5 * (q.w * w.z + q.x * w.y - q.y * w.x) * kStep;
    s.attitude = quat_normalize(next);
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
        if (g_inject.prop_drag_area != 0) {  // review D: a propeller that is not driven is in the way
            aircraft_.config.body_drag_area = body_drag_area_ + (controls_.throttle <= 0 ? g_inject.prop_drag_area : 0);
        }
        if (phase_ == Phase::Ready && (g_inject.hand_sway_rate != 0 || g_inject.hand_tremor_rate != 0)) step_hand();  // review D
        if (phase_ == Phase::Flying) {
            if (flown_ms_ == 0) aircraft_.state.rates = vec3(0, 0, 0);  // review D: no-op in the original, rates are zero in the hand
            ++flown_ms_;
            if (flown_ms_ <= kThrowMs) step_throw();
            else aircraft_step(&aircraft_, &controls_, wind(), kStep);
            check_ground();
        }
        sensors_.step(aircraft_.state, hand_position(), wind(), controls_.throttle, now_ms_, autopilot_);
    }
}
