#include "flight.h"

#include <algorithm>
#include <iterator>

namespace {

constexpr double kStep = 0.001;  // s
constexpr std::uint32_t kRadioPeriodMs = 20, kSupervisorPeriodMs = 5;
constexpr std::uint16_t kSupplyMv = 5000;
constexpr std::uint32_t kStatusPeriodMs = 20, kAutopilotPeriodMs = 10, kThrowMs = 300;
constexpr double kLaunchSpeed = 7.5, kThrowPitch = 3;  // m/s, degrees
constexpr double kServoLag = 0.04;  // s
constexpr double kLiftChange = 0.5;  // m/s per second
constexpr double kTurnInHand = 60;  // degrees per second
constexpr double kStopSinking = 80, kGrass = 6, kWreck = 80;  // m/s^2, how fast the ground stops it

// Outputs of the supervisor: S1 drives the ailerons, S2 the elevator and S3 the rudder.
constexpr int kAileronServo = 0, kElevatorServo = 1, kRudderServo = 2;

AircraftConfig config_of(Airframe airframe) {
    return airframe == Airframe::Span50 ? aircraft_50cm_config() : aircraft_easystar_config();
}

// A clean landing sinks less than from a drop of 10 cm. A drop of half a metre breaks foam.
// These limits are guesses until real landings have been logged.
constexpr double kCleanSink = 1.4, kCrashSink = 3.0;           // m/s
constexpr double kCleanSpeed = 1.3, kCrashSpeed = 1.9;         // times the glide speed, over the ground
constexpr double kCrashBank = 45, kCrashPitch = -25;           // degrees
double glide_speed(Airframe airframe) { return airframe == Airframe::Span50 ? 5.9 : 8.2; }  // m/s

// Full servo travel of 500 microseconds moves a surface to its mechanical limit.
double deflection(std::uint16_t us, double limit) { return (us - 1500) / 500.0 * limit; }

Vec3 hand_position() { return vec3(0, 0, -Flight::kLaunchHeight); }

}  // namespace

Mission example_mission() {
    Mission m{};
    const Waypoint route[] = {{{115, -80}, 35}, {{120, 60}, 45}, {{40, 80}, 40}, {{-15, -70}, 30}};
    const GroundPoint area[] = {{170, -130}, {170, 130}, {-70, 130}, {-70, -130}};
    m.route_count = static_cast<int>(std::size(route));
    std::copy(std::begin(route), std::end(route), m.route);
    m.area_count = static_cast<int>(std::size(area));
    std::copy(std::begin(area), std::end(area), m.area);
    m.home = {{50, 0}, 30};
    return m;
}

Mission low_mission() {
    Mission m = example_mission();
    for (int i = 0; i < m.route_count; ++i) m.route[i].height = 12;
    return m;
}

Flight::Flight(unsigned seed) : sensors_(seed + 1), camera_(seed + 2), noise_(seed) {
    SupervisorConfig config = supervisor_default_config();
    // Both gliders reach 25 degrees of rudder at full travel, so 1 degree is 20 microseconds.
    config.fallback_us[kRudderServo] = 1520;
    // On the real board this stays off until stage 9.
    config.autopilot_allowed = true;
    supervisor_.config = config;
    channels_.fill(0);
    channels_[THROTTLE] = channels_[ARM] = channels_[AUTOPILOT] = -1;
    reset();
}

void Flight::reset() {
    AircraftConfig config = config_of(airframe_);
    config.wing_twist = wing_twist_;
    config.fin_angle = fin_angle_;
    aircraft_init(&aircraft_, &config);
    aircraft_.state.position = hand_position();
    aircraft_.state.attitude = quat_from_euler(0, deg_to_rad(kThrowPitch), deg_to_rad(heading_));
    controls_ = wanted_ = {};
    // The glider is switched on again. The supervisor therefore wants to see the arm switch move, and
    // the flight computer starts by lying still.
    const SupervisorConfig supervisor = supervisor_.config;
    supervisor_init(&supervisor_, &supervisor, now_ms_);
    crsf_parser_init(&autopilot_parser_);
    const ControlConfig control = airframe_ == Airframe::Span50 ? control_50cm_config() : control_easystar_config();
    autopilot_init(&autopilot_, &control);
    if (has_mission_) autopilot_set_mission(&autopilot_, &mission_);
    sensors_.set_fault(Fault::None);
    camera_.restart();
    phase_ = Phase::Ready;
    flown_ms_ = 0;
    touchdown_ = {};
    step_supervisor();
}

bool Flight::set_mission(const Mission &mission) {
    if (!autopilot_set_mission(&autopilot_, &mission)) return false;
    mission_ = mission;
    has_mission_ = true;
    return true;
}

void Flight::remove_mission() {
    has_mission_ = false;
    reset();
}

void Flight::set_airframe(Airframe airframe) {
    airframe_ = airframe;
    reset();
}

void Flight::launch() {
    if (phase_ != Phase::Ready) return;
    aircraft_.state.rates = vec3(0, 0, 0);
    throw_velocity_ = vec3_add(wind(), quat_rotate(aircraft_.state.attitude, vec3(kLaunchSpeed, 0, 0)));
    phase_ = Phase::Flying;
}

void Flight::set_crooked(double wing_twist_degrees, double fin_degrees) {
    wing_twist_ = deg_to_rad(wing_twist_degrees);
    fin_angle_ = deg_to_rad(fin_degrees);
    reset();
}

// The sensors must feel the turn, so it takes time.
void Flight::step_turn_in_hand() {
    const double left = std::remainder(wanted_heading_ - heading_, 360);
    const double turn = clamp(left, -kTurnInHand * kStep, kTurnInHand * kStep);
    heading_ += turn;
    AircraftState &s = aircraft_.state;
    s.attitude = quat_from_euler(0, deg_to_rad(kThrowPitch), deg_to_rad(heading_));
    s.rates = quat_unrotate(s.attitude, vec3(0, 0, deg_to_rad(turn) / kStep));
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
    return aircraft_battery_left(&aircraft_);
}

// Wind grows with height, as over open grassland.
Vec3 Flight::wind() const {
    const double height_now = std::max(0.5, height());
    const double profile = std::log(height_now / 0.03) / std::log(10 / 0.03);
    const double rising = rising_air_ * std::min(1.0, height_now / 20);
    return vec3_add(vec3(-mean_wind_ * profile, 0, -rising), gust_);
}

// Gusts wander randomly and fade over about two seconds.
void Flight::step_wind() {
    const double fade = kStep / 2.0, kick = std::sqrt(2 * fade) * mean_wind_;
    gust_.x += -gust_.x * fade + noise_(0.20 * kick);
    gust_.y += -gust_.y * fade + noise_(0.20 * kick);
    gust_.z += -gust_.z * fade + noise_(0.08 * kick);
    rising_air_ += clamp(wanted_rising_air_ - rising_air_, -kLiftChange * kStep, kLiftChange * kStep);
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

// The nose, belly, tail and both wing tips in body axes.
std::array<Vec3, 5> Flight::outline() const {
    const Panel &tip = aircraft_.panels[WING_PANELS_PER_HALF - 1];
    const double scale = aircraft_.config.span / 0.8;
    return {vec3(0.13 * scale, 0, 0.02), vec3(0, 0, 0.04), vec3(-aircraft_.config.tail_arm - 0.05, 0, 0.01),
            vec3(0, tip.position.y, tip.position.z), vec3(0, -tip.position.y, tip.position.z)};
}

void Flight::check_obstacles() {
    const AircraftState &s = aircraft_.state;
    const double reach = aircraft_.config.span;
    for (const Obstacle &o : obstacles_) {
        const double size = 1.5 * o.radius + reach;
        if (std::fabs(o.north - s.position.x) > size || std::fabs(o.east - s.position.y) > size) continue;
        for (const Vec3 &point : outline()) {
            if (!o.contains(vec3_add(s.position, quat_rotate(s.attitude, point)))) continue;
            touchdown_.sink = s.velocity.z;
            touchdown_.ground_speed = std::hypot(s.velocity.x, s.velocity.y);
            touchdown_.distance = std::hypot(s.position.x, s.position.y);
            touchdown_.in_the_air = true;
            phase_ = Phase::Crashed;
            aircraft_.state.rates = vec3(0, 0, 0);
            return;
        }
    }
}

void Flight::check_ground() {
    const AircraftState &s = aircraft_.state;
    const std::array<Vec3, 5> points = outline();
    double lowest = -1e9;
    std::size_t first = 0;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const double z = s.position.z + quat_rotate(s.attitude, points[i]).z;
        if (z > lowest) lowest = z, first = i;
    }
    if (lowest < 0) return;

    const double ground_speed = std::hypot(s.velocity.x, s.velocity.y);
    touchdown_.sink = s.velocity.z;
    touchdown_.ground_speed = ground_speed;
    touchdown_.wing_tip_first = first >= 3;
    touchdown_.hard = s.velocity.z > kCleanSink;
    touchdown_.fast = ground_speed > kCleanSpeed * glide_speed(airframe_);
    touchdown_.distance = std::hypot(s.position.x, s.position.y);
    const bool whole = s.velocity.z < kCrashSink && ground_speed < kCrashSpeed * glide_speed(airframe_) &&
                       std::fabs(rad_to_deg(quat_roll(s.attitude))) < kCrashBank &&
                       rad_to_deg(quat_pitch(s.attitude)) > kCrashPitch;
    phase_ = whole ? Phase::Landed : Phase::Crashed;
    aircraft_.state.rates = vec3(0, 0, 0);
    aircraft_.state.position.z -= lowest;
}

// Slides to a stop, so that the accelerometer feels the landing as in reality.
void Flight::step_slide() {
    AircraftState &s = aircraft_.state;
    const auto slow = [](double &speed, double rate) { speed -= clamp(speed, -rate * kStep, rate * kStep); };
    slow(s.velocity.z, kStopSinking);
    double ground_speed = std::hypot(s.velocity.x, s.velocity.y);
    if (ground_speed <= 0) return;
    const double before = ground_speed;
    slow(ground_speed, phase_ == Phase::Landed ? kGrass : kWreck);
    s.velocity.x *= ground_speed / before;
    s.velocity.y *= ground_speed / before;
    s.position.x += s.velocity.x * kStep;
    s.position.y += s.velocity.y * kStep;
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
        if (phase_ == Phase::Ready) {
            step_turn_in_hand();
        } else if (phase_ != Phase::Flying) {
            step_slide();
        } else {
            ++flown_ms_;
            if (flown_ms_ <= kThrowMs) step_throw();
            else aircraft_step(&aircraft_, &controls_, wind(), kStep);
            check_ground();
            if (phase_ == Phase::Flying) check_obstacles();
        }
        sensors_.step(aircraft_.state, hand_position(), wind(), controls_.throttle, now_ms_, autopilot_);
        if (camera_on_) camera_.step(aircraft_.state, obstacles_, now_ms_, autopilot_);
    }
}
