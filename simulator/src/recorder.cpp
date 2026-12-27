#include "recorder.h"

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <ctime>
#include <system_error>

extern "C" {
#include "flight/log.h"
}

namespace {

constexpr std::size_t kLinesBeforeLaunch = 400;  // 20 s
constexpr std::uint32_t kAfterLandingMs = 2000;

std::string format(const char *pattern, ...) {
    char text[200];
    va_list arguments;
    va_start(arguments, pattern);
    std::vsnprintf(text, sizeof text, pattern, arguments);
    va_end(arguments);
    return text;
}

struct Line {
    bool names;  // the heading instead of the values
    std::string text;

    void add(const char *name, double value, int decimals) {
        if (!text.empty()) text += ',';
        text += names ? std::string(name) : format("%.*f", decimals, value);
    }
};

void add_field(void *line, const char *name, float value, int decimals) {
    static_cast<Line *>(line)->add(name, static_cast<double>(value), decimals);
}

std::string make_line(const Flight &f, bool names) {
    Line line{names, {}};
    line.add("time_s", f.now_ms() / 1000.0, 3);
    flight_log(&f.autopilot(), add_field, &line);

    // Only the simulator knows the rest.
    const AircraftState &s = f.aircraft().state;
    const Vec3 wind = f.wind();
    const Supervisor &supervisor = f.supervisor();
    line.add("mode", supervisor.mode, 0);
    line.add("armed", supervisor.armed, 0);
    line.add("motor_locked", supervisor.motor_locked, 0);
    line.add("radio", supervisor.radio.up, 0);
    line.add("phase", static_cast<int>(f.phase()), 0);
    line.add("fault", static_cast<int>(f.fault()), 0);
    line.add("true_north_m", s.position.x, 1);
    line.add("true_east_m", s.position.y, 1);
    line.add("true_height_m", f.height() - Flight::kLaunchHeight, 2);
    line.add("true_v_north_m_s", s.velocity.x, 2);
    line.add("true_v_east_m_s", s.velocity.y, 2);
    line.add("true_v_down_m_s", s.velocity.z, 2);
    line.add("true_roll_deg", rad_to_deg(quat_roll(s.attitude)), 1);
    line.add("true_pitch_deg", rad_to_deg(quat_pitch(s.attitude)), 1);
    line.add("true_yaw_deg", rad_to_deg(quat_yaw(s.attitude)), 1);
    line.add("true_airspeed_m_s", f.airspeed(), 2);
    line.add("true_wind_north_m_s", wind.x, 2);
    line.add("true_wind_east_m_s", wind.y, 2);
    line.add("true_wind_down_m_s", wind.z, 2);
    line.add("aileron_deg", rad_to_deg(f.controls().aileron), 1);
    line.add("elevator_deg", rad_to_deg(f.controls().elevator), 1);
    line.add("rudder_deg", rad_to_deg(f.controls().rudder), 1);
    line.add("motor", f.controls().throttle, 3);
    line.add("battery", f.battery_left(), 3);
    return line.text;
}

int throttle_percent(const Supervisor &s) {
    return static_cast<int>((crsf_raw_to_us(s.pilot_raw[THROTTLE]) - 1000) / 10.0 + 0.5);
}

const char *status_name(AutopilotStatus status) {
    switch (status) {
        case AUTOPILOT_READY: return "ready";
        case AUTOPILOT_ALIGNING: return "sensors are starting";
        case AUTOPILOT_SENSOR_FAULT: return "sensor fault";
        case AUTOPILOT_TOO_LOW: return "too low";
        case AUTOPILOT_LANDED: return "not flying";
    }
    return "unknown";
}

const char *task_name(AutopilotTask task) {
    switch (task) {
        case TASK_HOLD: return "holds bank and height";
        case TASK_ROUTE: return "flies the route";
        case TASK_HOME: return "flies home";
        case TASK_TURN_BACK: return "turns back at the border of the area";
        case TASK_NO_POSITION: return "circles without a position";
        case TASK_DESCEND: return "circles down without the motor";
    }
    return "unknown";
}

const char *fault_name(Fault fault) {
    switch (fault) {
        case Fault::Gnss: return "GNSS silent";
        case Fault::Airspeed: return "airspeed tube blocked";
        case Fault::Barometer: return "barometer silent";
        case Fault::Compass: return "compass silent";
        case Fault::Inertial: return "inertial sensor silent";
        case Fault::GnssStuck: return "GNSS repeats its last reading";
        case Fault::AirspeedStuck: return "airspeed repeats its last reading";
        case Fault::BarometerStuck: return "barometer repeats its last reading";
        case Fault::CompassStuck: return "compass repeats its last reading";
        default: return "none";
    }
}

std::string clock_text() {
    const std::time_t now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    char text[32];
    std::strftime(text, sizeof text, "%Y-%m-%d %H.%M.%S", std::localtime(&now));
    return text;
}

}  // namespace

void Recorder::note(const std::string &event) {
    if (!events_.empty()) events_ += "; ";
    events_ += event;
}

void Recorder::notice_changes(const Flight &f) {
    const Supervisor &s = f.supervisor();
    const AutopilotStatus status = f.autopilot().status;
    Seen now;
    now.mode = s.mode;
    now.status = status;
    now.fault = f.fault();
    now.phase = f.phase();
    now.wind = f.mean_wind();
    now.rising_air = f.rising_air();
    now.armed = s.armed;
    now.arm_switch = s.arm_switch;
    now.auto_switch = s.mode_switch;
    now.locked = s.motor_locked;
    now.radio = s.radio.up;
    static const char *const names[SENSOR_COUNT] = {"GNSS", "barometer", "airspeed", "compass"};
    for (int i = 0; i < SENSOR_COUNT; ++i) {
        now.sensor[i] = estimator_sensor_ok(&f.autopilot().estimator, static_cast<Sensor>(i));
        if (now.sensor[i] != seen_.sensor[i]) note(format("flight computer %s %s", now.sensor[i] ? "uses" : "stops using", names[i]));
    }

    if (now.wind != seen_.wind) note(format("wind set to %.0f m/s", now.wind));
    if (now.rising_air != seen_.rising_air) note(format("rising air set to %.0f m/s", now.rising_air));
    if (now.fault != seen_.fault) note(format("broken on purpose: %s", fault_name(now.fault)));
    if (now.radio != seen_.radio) note(now.radio ? "radio contact" : "radio lost");
    if (now.phase != seen_.phase) {
        const Touchdown &t = f.touchdown();
        if (now.phase == Phase::Flying) note("launched");
        if (now.phase == Phase::Landed) {
            note(format("landed at %.1f m/s sink and %.1f m/s over the ground%s%s%s", t.sink, t.ground_speed,
                        t.wing_tip_first ? " (wing tip first)" : "", t.hard ? " (hard)" : "", t.fast ? " (fast)" : ""));
        }
        if (now.phase == Phase::Crashed) note(t.in_the_air ? "hit an obstacle" : format("crashed at %.1f m/s sink", t.sink));
    }
    if (now.status != seen_.status) note(format("autopilot: %s", status_name(status)));

    const bool arm_moved = now.arm_switch != seen_.arm_switch;
    if (now.armed != seen_.armed) {
        note(now.armed ? "motor armed" : "motor disarmed");
    } else if (arm_moved && now.arm_switch) {
        if (now.mode == MODE_AUTOPILOT) note("arming refused: the autopilot is flying");
        else note(format("arming refused: throttle at %d %% (must be zero)", throttle_percent(s)));
    }
    if (now.locked != seen_.locked) note(now.locked ? "motor locked until the throttle is zero" : "motor unlocked");

    const bool auto_moved = now.auto_switch != seen_.auto_switch;
    if (now.mode != seen_.mode) {
        const char *why = auto_moved ? "switch" : !now.radio ? "radio lost" : "radio contact";
        if (now.mode == MODE_FALLBACK) why = seen_.mode == MODE_AUTOPILOT ? "autopilot stopped" : "radio lost and no autopilot";
        if (seen_.mode == MODE_FALLBACK && now.mode == MODE_PILOT) why = auto_moved ? "switch" : now.auto_switch ? "stick moved" : "radio contact";
        note(format("control: %s (%s)", supervisor_mode_name(now.mode), why));
    }
    if (auto_moved && now.auto_switch && now.mode != MODE_AUTOPILOT) {
        note(format("auto refused: %s", now.fault == Fault::Inertial ? "no answer" : status_name(status)));
    }
    now.task = f.autopilot().task;
    now.next_point = f.autopilot().next_point;
    const Autopilot &a = f.autopilot();
    now.blind = obstacles_camera(&a.obstacles) && !obstacles_can_see(&a.obstacles, a.estimator.now_ms);
    if (now.blind != seen_.blind) note(now.blind ? "camera sees nothing" : "camera sees again");
    now.detour = now.mode == MODE_AUTOPILOT && a.detour.needed;
    if (now.detour && !seen_.detour) note("goes around an obstacle");
    if (now.mode == MODE_AUTOPILOT) {
        if (now.task != seen_.task || seen_.mode != MODE_AUTOPILOT) note(format("autopilot %s", task_name(now.task)));
        if (now.task == TASK_ROUTE && (seen_.task != TASK_ROUTE || now.next_point != seen_.next_point)) {
            note(format("next waypoint %d", now.next_point + 1));
        }
    }
    seen_ = now;
}

void Recorder::open(const Flight &f) {
    std::error_code error;
    std::filesystem::create_directories(folder_, error);
    const std::string name = clock_text() + (f.airframe() == Airframe::Span50 ? " 50 cm" : " EasyStar 3");
    file_ = folder_ / (name + ".csv");
    for (int i = 2; std::filesystem::exists(file_, error); ++i) file_ = folder_ / (name + format(" (%d).csv", i));
    out_.open(file_);
    out_ << make_line(f, true) << ",event\n";
    for (const std::string &line : before_launch_) out_ << line;
    before_launch_.clear();
}

void Recorder::close() {
    if (out_.is_open()) out_.close();
    before_launch_.clear();
    ended_ms_ = 0;
    done_ = false;
}

void Recorder::step(const Flight &f) {
    if ((f.phase() == Phase::Ready && seen_.phase != Phase::Ready) || f.airframe() != airframe_) close();
    airframe_ = f.airframe();
    notice_changes(f);
    if (done_) {
        events_.clear();
        return;
    }
    if (f.phase() != Phase::Ready && !out_.is_open()) open(f);
    const bool ended = f.phase() == Phase::Landed || f.phase() == Phase::Crashed;
    if (ended && ended_ms_ == 0) ended_ms_ = f.now_ms();
    if (f.now_ms() - written_ms_ >= FLIGHT_LOG_PERIOD_MS) {
        // Counts on from the previous line, so that uneven frames do not lower the rate.
        written_ms_ += FLIGHT_LOG_PERIOD_MS;
        if (f.now_ms() - written_ms_ >= FLIGHT_LOG_PERIOD_MS) written_ms_ = f.now_ms();
        const std::string line = make_line(f, false) + "," + events_ + "\n";
        events_.clear();
        if (out_.is_open()) {
            out_ << line;
            // After a crash of the program at most a second is missing.
            if (f.now_ms() % 1000 < FLIGHT_LOG_PERIOD_MS) out_.flush();
        } else {
            before_launch_.push_back(line);
            if (before_launch_.size() > kLinesBeforeLaunch) before_launch_.pop_front();
        }
    }
    if (ended && f.now_ms() - ended_ms_ > kAfterLandingMs) {
        out_.close();
        done_ = true;
    }
    if (f.phase() != Phase::Ready) failed_ = !out_;
}
