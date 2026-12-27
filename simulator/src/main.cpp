// Window, keyboard and main loop of the simulator.
//
//   simulator                                fly
//   simulator --demo picture.bmp [chase [easystar | locked | trees]]  fly 12 s by itself, save a picture and stop.
//                                            locked: the autopilot stops and the pilot takes over
//                                            trees: flies low between trees, with the camera
#include <windows.h>

#include <dbt.h>
#include <shellapi.h>
#include <shlobj.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cwchar>
#include <exception>
#include <memory>
#include <string>
#include <vector>

#include "flight.h"
#include "recorder.h"
#include "renderer.h"
#include "scene.h"
#include "transmitter.h"

namespace {

constexpr std::uint32_t kText = 0xFFFFFFFF, kDim = 0xFFD8D8D8, kPanel = 0x90201810;
constexpr std::uint32_t kGreen = 0xFF70E070, kBlue = 0xFFFFB060, kRed = 0xFF5050FF;
constexpr float kPi = 3.14159265f;
constexpr double kThrottleLow = -0.89;  // the supervisor arms below 1050 microseconds

struct Glider {
    Renderer::MeshRange body, elevator, rudder, propeller;
    GliderMeshes shape;
};

struct Meshes {
    Renderer::MeshRange ground, scenery, clearing, trees, windsock, mission, low_mission;
    std::array<Glider, 2> gliders;  // by Airframe
};

struct App {
    Flight flight{GetTickCount()};
    std::unique_ptr<Renderer> renderer;
    std::unique_ptr<Transmitter> transmitter;
    std::unique_ptr<Recorder> recorder;  // not in the demo
    Meshes meshes;
    CameraRig rig;
    View view = View::Pilot;
    double time = 0;
    double propeller_angle = 0;
    double sink = 0;  // smoothed
    bool low = false;  // flies low between trees, with a camera
    double pace = 1;  // simulated time against real time
    bool minimized = false;
};

std::wstring format(const wchar_t *pattern, ...) {
    wchar_t text[256];
    va_list arguments;
    va_start(arguments, pattern);
    const int length = std::vswprintf(text, std::size(text), pattern, arguments);
    va_end(arguments);
    return length > 0 ? std::wstring(text, static_cast<std::size_t>(length)) : std::wstring();
}

void load_meshes(App &app) {
    Meshes &m = app.meshes;
    Renderer &r = *app.renderer;
    m.ground = r.add(make_ground());
    m.scenery = r.add(make_scenery(false));
    m.clearing = r.add(make_scenery(true));
    m.trees = r.add(make_obstacles(field_obstacles()));
    m.windsock = r.add(make_windsock());
    m.mission = r.add(make_mission(example_mission()));
    m.low_mission = r.add(make_mission(low_mission()));
    for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar}) {
        Flight flight;
        flight.set_airframe(airframe);
        Glider &g = m.gliders[static_cast<std::size_t>(airframe)];
        g.shape = airframe == Airframe::EasyStar ? make_easystar(flight.aircraft()) : make_ranger();
        g.body = r.add(g.shape.body);
        g.elevator = r.add(g.shape.elevator);
        g.rudder = r.add(g.shape.rudder);
        g.propeller = r.add(g.shape.propeller);
    }
    r.upload();
}

std::vector<Renderer::Draw> scene(const App &app) {
    const Meshes &m = app.meshes;
    const Matrix still = translation({0, 0, 0});
    std::vector<Renderer::Draw> draws = {{m.ground, still, Material::Ground},
                                         {app.low ? m.clearing : m.scenery, still, Material::Lit},
                                         {app.low ? m.trees : m.mission, still, Material::Lit}};
    if (app.low) draws.push_back({m.low_mission, still, Material::Lit});
    // Hangs down in calm air and stands straight at about 6 m/s. The wind blows to the south.
    const float wind = static_cast<float>(app.flight.mean_wind());
    const float droop = kPi / 2 * (1 - std::min(1.0f, wind / 6)) * 0.9f;
    const Matrix sock = multiply(multiply(rotation_x(droop), rotation_y(kPi)), translation({12, 4, 25}));
    draws.push_back({m.windsock, sock, Material::Lit});

    const Controls &c = app.flight.controls();
    const Glider &g = m.gliders[static_cast<std::size_t>(app.flight.airframe())];
    const Matrix body = body_to_world(app.flight.aircraft().state);
    const auto part = [&](Renderer::MeshRange mesh, const Matrix &turn, Float3 hinge) {
        draws.push_back({mesh, multiply(multiply(turn, translation(hinge)), body), Material::Lit});
    };
    const std::size_t first_part = draws.size();
    draws.push_back({g.body, body, Material::Lit});
    // Up elevator and right rudder: the rear edge moves up, or to the right.
    part(g.elevator, rotation_x(static_cast<float>(c.elevator)), g.shape.elevator_hinge);
    part(g.rudder, multiply(rotation_y(static_cast<float>(-c.rudder)), rotation_x(-g.shape.rudder_rake)), g.shape.rudder_hinge);
    part(g.propeller, rotation_z(static_cast<float>(app.propeller_angle)), g.shape.propeller_hub);
    for (std::size_t i = first_part; i < first_part + 4; ++i) {
        Renderer::Draw shadow = draws[i];
        shadow.material = Material::Shadow;
        draws.push_back(shadow);
    }
    return draws;
}

// What the pilot must do next to get the motor armed.
const wchar_t *arm_hint(const Channels &sticks, bool keyboard, bool auto_flies) {
    const bool low = sticks[THROTTLE] <= kThrottleLow;
    if (auto_flies) {
        return keyboard ? L"motor off, and auto cannot arm it: press F, hold S until zero, then press F1 until armed"
                        : L"motor off, and auto cannot arm it: switch auto off, lower the throttle, switch arm off and on";
    }
    if (sticks[ARM] > 0) {
        // Switched on with the throttle up: the supervisor wants to see the switch move again.
        if (low) return keyboard ? L"not armed: press F1 twice, to switch arm off and on again"
                                 : L"not armed: switch arm off and on again";
        return keyboard ? L"not armed, throttle was up: hold S until it is zero, then press F1 twice"
                        : L"not armed, throttle was up: lower it, then switch arm off and on again";
    }
    if (low) return keyboard ? L"motor off: press F1 to arm it, then Space to throw"
                             : L"motor off: switch arm on, then press Space to throw";
    return keyboard ? L"motor off: hold S until the throttle is zero, then press F1 to arm"
                    : L"motor off: lower the throttle, then switch arm on";
}

// Steering works, so without this the pilot does not see why the motor stays off.
const wchar_t *lock_hint(const Supervisor &s, const Channels &sticks, bool keyboard) {
    if (s.mode == MODE_FALLBACK && sticks[THROTTLE] <= kThrottleLow) {
        return keyboard ? L"MOTOR LOCKED: steer to take over, then W" : L"MOTOR LOCKED: move a stick to take over";
    }
    return keyboard ? L"MOTOR LOCKED: hold S to zero, then W" : L"MOTOR LOCKED: lower the throttle to zero";
}

const wchar_t *fault_text(Fault fault) {
    switch (fault) {
        case Fault::Gnss: return L"GNSS silent";
        case Fault::Airspeed: return L"airspeed tube blocked";
        case Fault::Barometer: return L"barometer silent";
        case Fault::Compass: return L"compass silent";
        case Fault::Inertial: return L"inertial silent";
        case Fault::GnssStuck: return L"GNSS stuck";
        case Fault::AirspeedStuck: return L"airspeed stuck";
        case Fault::BarometerStuck: return L"barometer stuck";
        case Fault::CompassStuck: return L"compass stuck";
        default: return L"all work";
    }
}

// What a glider in the hand still needs before the throw.
std::wstring start_hint(const Flight &f, const Channels &sticks, bool keyboard) {
    if (!f.supervisor().armed) return arm_hint(sticks, keyboard, false);
    const AutopilotStatus status = f.autopilot().status;
    if (status == AUTOPILOT_SENSOR_FAULT || f.fault() == Fault::Inertial) {
        return format(L"%ls: auto cannot start. R repairs it, Space throws without auto", fault_text(f.fault()));
    }
    return status == AUTOPILOT_ALIGNING ? L"armed: wait a moment, the sensors are starting" : L"armed: Space throws the glider";
}

// Why the auto switch is on but the autopilot does not fly, or flies without a motor.
std::wstring auto_hint(const Flight &f, bool keyboard) {
    const Supervisor &s = f.supervisor();
    if (s.mode == MODE_FALLBACK) return L"autopilot stopped, motor off: move a stick to take over";
    if (s.mode == MODE_AUTOPILOT) {
        const Autopilot &a = f.autopilot();
        if (obstacles_camera(&a.obstacles) && !obstacles_can_see(&a.obstacles, a.estimator.now_ms)) {
            return format(L"the camera sees nothing: stays above %.0f m", static_cast<double>(AUTOPILOT_BLIND_HEIGHT));
        }
        if (a.detour.needed && a.detour.free_time < 2) return L"obstacle very close: turns away";
        if (a.detour.needed) return L"goes around an obstacle";
        if (a.controller.hurry > 0.1f) return L"rising air: flies faster to come down";
        if (a.task == TASK_TURN_BACK) return L"border of the flight area: turning back";
        if (a.lost && f.radio()) return keyboard ? L"radio is back: steer, or press M or H" : L"radio is back: move a stick or switch 7";
        if (a.task == TASK_NO_POSITION) return L"position unknown: circles until GNSS works, and drifts with the wind";
        if (a.task == TASK_DESCEND) return L"circles down with the motor off";
        if (!s.armed || s.motor_locked) return L"auto glides down at a safe speed";
        if (a.sticks_took_over && a.chosen != TASK_HOLD) {
            return keyboard ? L"you steer: press M or H twice to continue" : L"you steer: move switch 7 to continue";
        }
        return L"";
    }
    switch (f.autopilot().status) {
        case AUTOPILOT_ALIGNING: return L"auto not ready: before launch the glider must lie still for 2 s";
        case AUTOPILOT_SENSOR_FAULT:
            return f.autopilot().estimator.aligned ? L"auto not possible: too many sensors failed"
                                                   : L"auto not possible: a sensor was silent before launch";
        case AUTOPILOT_TOO_LOW: return format(L"auto works above %.0f m: climb first", static_cast<double>(AUTOPILOT_MIN_HEIGHT));
        case AUTOPILOT_LANDED: return L"";
        case AUTOPILOT_READY: break;
    }
    // The supervisor wants to see the switch move while the autopilot is ready.
    return keyboard ? L"auto is ready: press F twice" : L"auto is ready: switch it off and on again";
}

std::wstring auto_text(const Flight &f) {
    const Autopilot &a = f.autopilot();
    if (f.supervisor().mode == MODE_AUTOPILOT) {
        const int bank = static_cast<int>(std::lround(rad_to_deg(static_cast<double>(a.target.bank))));
        const wchar_t *side = bank < 0 ? L"left" : L"right";
        const double height = static_cast<double>(a.target.height) + Flight::kLaunchHeight;
        switch (a.task) {
            case TASK_ROUTE: return format(L"to waypoint %d, %.0f m", a.next_point + 1, height);
            case TASK_HOME: return format(L"home, %.0f m", height);
            case TASK_TURN_BACK: return L"turning back";
            case TASK_NO_POSITION: return format(L"circles, %.0f m", height);
            case TASK_DESCEND: return L"circles down";
            case TASK_HOLD: break;
        }
        return bank == 0 ? format(L"level, %.0f m", height) : format(L"%d deg %ls, %.0f m", std::abs(bank), side, height);
    }
    // Without its inertial sensor the flight computer sends nothing.
    if (f.fault() == Fault::Inertial) return L"no answer";
    if (a.status == AUTOPILOT_READY && !f.supervisor().autopilot.up) return L"no answer";
    switch (a.status) {
        case AUTOPILOT_READY: return L"ready";
        case AUTOPILOT_ALIGNING: return L"starting";
        case AUTOPILOT_SENSOR_FAULT: return L"sensor fault";
        default: return L"too low";
    }
}

std::wstring trim_text(double pitch, double roll) {
    std::wstring text;
    const int down = static_cast<int>(std::lround(100 * pitch)), right = static_cast<int>(std::lround(100 * roll));
    if (down != 0) text = format(L"nose %ls %d%% ", down > 0 ? L"down" : L"up", std::abs(down));
    if (right != 0) text += format(L"%ls %d%%", right > 0 ? L"right" : L"left", std::abs(right));
    return text.empty() ? L"neutral" : text;
}

// Trees and houses on or off. The glider goes back into the hand.
void set_low(App &app, bool low) {
    app.low = low;
    app.flight.set_obstacles(low ? field_obstacles() : std::vector<Obstacle>());
    app.flight.set_camera(low);
    app.flight.camera().set_fog(false);
    app.flight.set_mission(low ? low_mission() : example_mission());
    app.flight.reset();
}

// What the imitated network makes of the camera picture. Below it, how near the obstacles are.
void draw_camera(Renderer &r, const Flight &f, float above) {
    constexpr float dot = 2, size = dot * ForwardCamera::kSize;
    constexpr std::uint32_t kSky = 0xFFD8B890, kGrass = 0xFF4E8A6A, kTree = 0xFF3040E0;
    const float left = static_cast<float>(r.width()) - size - 16, top = above + r.line_height() + 16;
    r.rectangle(left - 8, top - r.line_height() - 8, size + 16, size + 2 * r.line_height() + 16, kPanel);
    r.text(left, top - r.line_height() - 2, f.camera().fog() ? L"camera: fog" : L"camera", kDim);
    const std::vector<std::uint8_t> &picture = f.camera().picture();
    for (int row = 0; row < ForwardCamera::kSize; ++row) {
        const auto line = picture.begin() + row * ForwardCamera::kSize;
        for (int from = 0; from < ForwardCamera::kSize;) {
            int to = from + 1;
            while (to < ForwardCamera::kSize && line[to] == line[from]) ++to;
            const std::uint32_t color = line[from] == CLASS_SKY ? kSky : line[from] == CLASS_GROUND ? kGrass : kTree;
            r.rectangle(left + dot * static_cast<float>(from), top + dot * static_cast<float>(row), dot * static_cast<float>(to - from), dot, color);
            from = to;
        }
    }
    const float width = size / static_cast<float>(SCAN_SECTORS);
    for (int i = 0; i < SCAN_SECTORS; ++i) {
        const Sector &s = f.camera().scan().sector[i];
        if (s.state != SECTOR_BLOCKED) continue;
        const float height = r.line_height() * (1 - s.from / SCAN_RANGE);
        r.rectangle(left + width * static_cast<float>(i), top + size + 4 + r.line_height() - height, width - 1, height, kRed);
    }
}

// The flight area from above, north up. Returns where it ends.
float draw_map(Renderer &r, const Flight &f) {
    const Mission &m = f.autopilot().mission;
    const float size = 200, left = static_cast<float>(r.width()) - size - 8, top = r.line_height() * (CHANNEL_COUNT + 1) + 40;
    r.rectangle(left, top, size, size, kPanel);
    float north = -1e9f, south = 1e9f, east = -1e9f, west = 1e9f;
    for (int i = 0; i < m.area_count; ++i) {
        north = std::max(north, m.area[i].north), south = std::min(south, m.area[i].north);
        east = std::max(east, m.area[i].east), west = std::min(west, m.area[i].east);
    }
    const float scale = (size - 40) / std::max(north - south, east - west);
    const auto dot = [&](float at_north, float at_east, float width, std::uint32_t color) {
        const float x = left + size / 2 + (at_east - (east + west) / 2) * scale;
        const float y = top + size / 2 - (at_north - (north + south) / 2) * scale;
        r.rectangle(std::clamp(x, left + 4, left + size - 4) - width / 2, std::clamp(y, top + 4, top + size - 4) - width / 2,
                    width, width, color);
        return std::array<float, 2>{x, y};
    };
    const auto line = [&](GroundPoint a, GroundPoint b, int dots, std::uint32_t color) {
        for (int i = 0; i < dots; ++i) {
            const float t = static_cast<float>(i) / static_cast<float>(dots);
            dot(a.north + t * (b.north - a.north), a.east + t * (b.east - a.east), 2, color);
        }
    };
    for (int i = 0; i < m.area_count; ++i) line(m.area[i], m.area[(i + 1) % m.area_count], 50, kRed);
    const ObstacleMap &known = f.autopilot().obstacles;
    if (obstacles_camera(&known)) {
        // Where the autopilot thinks that an obstacle stands.
        for (int i = known.north; i < known.north + MAP_CELLS; ++i) {
            for (int j = known.east; j < known.east + MAP_CELLS; ++j) {
                const GroundPoint at{(static_cast<float>(i) + 0.5f) * MAP_CELL, (static_cast<float>(j) + 0.5f) * MAP_CELL};
                if (area_room(&m, at) > 0 && obstacles_room(&known, at) < 0.1f) dot(at.north, at.east, 2, 0xFF3080FF);
            }
        }
    }
    const bool on_route = f.supervisor().mode == MODE_AUTOPILOT && f.autopilot().task == TASK_ROUTE;
    for (int i = 0; i < m.route_count; ++i) {
        line(m.route[i].at, m.route[(i + 1) % m.route_count].at, 16, 0x80FFFFFF);
        const std::uint32_t color = on_route && i == f.autopilot().next_point ? kGreen : kText;
        const auto at = dot(m.route[i].at.north, m.route[i].at.east, 5, color);
        r.text(at[0] + 5, at[1] - r.line_height() / 2, format(L"%d", i + 1), color);
    }
    for (int i = 0; i < 20; ++i) {
        const float angle = 2 * kPi * static_cast<float>(i) / 20;
        dot(m.home.at.north + HOME_RADIUS * std::cos(angle), m.home.at.east + HOME_RADIUS * std::sin(angle), 2, kGreen);
    }
    dot(0, 0, 5, kDim);  // the pilot
    const AircraftState &s = f.aircraft().state;
    const float yaw = static_cast<float>(quat_yaw(s.attitude));
    const float at_north = static_cast<float>(s.position.x), at_east = static_cast<float>(s.position.y);
    dot(at_north, at_east, 7, kBlue);
    dot(at_north + 11 * std::cos(yaw), at_east + 11 * std::sin(yaw), 4, kBlue);
    return top + size;
}

void draw_hud(App &app, const Channels &sticks) {
    Renderer &r = *app.renderer;
    const Flight &f = app.flight;
    const AircraftState &s = f.aircraft().state;
    const Supervisor &supervisor = f.supervisor();
    const float line = r.line_height(), left = 16, column = r.text_width(L"            ");

    const wchar_t *who = L"waiting for radio";
    std::uint32_t color = kDim;
    if (supervisor.mode == MODE_PILOT) who = L"pilot", color = kBlue;
    if (supervisor.mode == MODE_AUTOPILOT) who = L"autopilot", color = kGreen;
    if (supervisor.mode == MODE_FALLBACK) who = L"fallback: motor off", color = kRed;

    const double throttle = f.controls().throttle;
    const bool locked = supervisor.armed && supervisor.motor_locked;
    const bool span50 = f.airframe() == Airframe::Span50;
    const bool keyboard = app.transmitter && app.transmitter->uses_keyboard();
    const std::wstring trim = keyboard ? trim_text(app.transmitter->pitch_trim(), app.transmitter->roll_trim())
                                       : L"on transmitter";
    const struct {
        const wchar_t *label;
        std::wstring value;
        std::uint32_t color;
    } rows[] = {
        {L"glider", span50 ? L"Ranger 600" : L"EasyStar 3", kText},
        {L"airspeed", format(L"%.1f m/s", f.airspeed()), f.phase() == Phase::Flying && f.airspeed() < (span50 ? 5.3 : 6.8) ? kRed : kText},
        {L"height", format(L"%.0f m", f.height()), kText},
        {L"climb", format(L"%+.1f m/s", -app.sink), kText},
        {L"distance", format(L"%.0f m", std::hypot(s.position.x, s.position.y)), kText},
        {L"time", format(L"%d:%02d", static_cast<int>(f.seconds_flown()) / 60, static_cast<int>(f.seconds_flown()) % 60), kText},
        {L"battery", format(L"%.0f %%", 100 * f.battery_left()), kText},
        {L"motor", !supervisor.armed ? L"disarmed" : locked ? L"locked" : format(L"armed, %.0f %%", 100 * throttle),
         !supervisor.armed ? kDim : locked ? kRed : kGreen},
        {L"control", who, color},
        {L"auto", auto_text(f), supervisor.mode == MODE_AUTOPILOT ? kGreen : kText},
        {L"sensors", fault_text(f.fault()), f.fault() == Fault::None ? kText : kRed},
        {L"trim", trim, kText},
        {L"wind", f.mean_wind() > 0 ? format(L"%.0f m/s, north", f.mean_wind()) : L"calm", kText},
        {L"rising air", f.rising_air() > 0 ? format(L"%.0f m/s", f.rising_air()) : L"none", kText},
    };
    r.rectangle(left - 8, 8, column + r.text_width(L"nose down 15% right 15%") + 16,
                line * static_cast<float>(std::size(rows)) + 16, kPanel);
    float y = 16;
    for (const auto &row : rows) {
        r.text(left, y, row.label, kDim);
        r.text(left + column, y, row.value, row.color);
        y += line;
    }

    // What the program receives, to check the transmitter setup.
    static const wchar_t *const names[CHANNEL_COUNT] = {L"1 roll", L"2 pitch", L"3 motor", L"4 yaw",
                                                        L"5 arm",  L"6 auto",  L"7 task",  L"8"};
    const float bar = 120, name = r.text_width(L"3 motor "), width = name + bar + 16;
    const float right = static_cast<float>(r.width()) - width - 8;
    r.rectangle(right, 8, width, line * (CHANNEL_COUNT + 1) + 16, kPanel);
    const std::wstring device = app.transmitter ? app.transmitter->name() : L"demo";
    r.text(right + 8, 16, device.substr(0, 20), kText);
    for (int i = 0; i < CHANNEL_COUNT; ++i) {
        const float top = 16 + line * static_cast<float>(i + 1), middle = right + 8 + name + bar / 2;
        const float value = static_cast<float>(sticks[static_cast<std::size_t>(i)]) * bar / 2;
        r.text(right + 8, top, names[i], kDim);
        r.rectangle(middle - bar / 2, top + line * 0.45f, bar, 2, 0x60FFFFFF);
        r.rectangle(std::min(middle, middle + value), top + line * 0.25f, std::fabs(value) + 2, line * 0.5f, kBlue);
    }

    const float below_map = draw_map(r, f);
    if (app.low) draw_camera(r, f, below_map);

    const auto centred = [&](float at, const std::wstring &text, std::uint32_t text_color, float scale = 1) {
        const float wide = scale * r.text_width(text), x = (static_cast<float>(r.width()) - wide) / 2;
        r.rectangle(x - 10, at - 4, wide + 20, scale * line + 8, kPanel);
        r.text(x, at, text, text_color, scale);
    };
    const float bottom = static_cast<float>(r.height()) - line - 16;
    centred(bottom - 2 * (line + 8), app.low ? L"O no trees  C fog  G wind  Q/E turn yourself" : L"O trees and camera  G wind  U rising air  Q/E turn yourself", kDim);
    centred(bottom - line - 8, keyboard ? L"F auto  M route  H home  B break a sensor  Shift+arrows trim  N clear trim" : L"B break a sensor", kDim);
    centred(bottom,
            keyboard ? L"arrows steer  W/S motor  F1 arm  Space launch  R reset  P plane  V view  T radio  L log  Esc quit"
                     : L"Space launch  R reset  P plane  V view  T radio  L log  K keyboard  Esc quit",
            kDim);
    const float message = static_cast<float>(r.height()) * 0.72f;
    const Touchdown &t = f.touchdown();
    if (app.pace < 0.95) {
        centred(message - line * 4, format(L"this computer is too slow: the flight runs at %.0f %% speed", 100 * app.pace), kRed);
    }
    if (!f.radio()) centred(message - line * 2, L"transmitter switched off: press T to switch it on", kRed);
    if (f.phase() == Phase::Flying && f.radio() && locked) {
        const std::wstring hint = lock_hint(supervisor, sticks, keyboard);
        const bool fits = 2 * r.text_width(hint) + 20 < static_cast<float>(r.width());
        centred(message - line * 2.6f, hint, kRed, fits ? 2.0f : 1.0f);
    }
    switch (f.phase()) {
        case Phase::Ready:
            centred(message, start_hint(f, sticks, keyboard), kText);
            break;
        case Phase::Landed:
            if (t.rough()) {
                centred(message, format(L"rough landing: %ls. R to fly again", t.wing_tip_first ? L"a wing tip touched first, level the wings"
                                                                               : t.hard         ? L"it sank too fast, pull the nose up gently"
                                                                                                : L"too fast, land into the wind"), kText);
            } else {
                centred(message, format(L"clean landing %.0f m from you at %.1f m/s sink. R to fly again", t.distance, t.sink), kGreen);
            }
            break;
        case Phase::Crashed:
            if (t.in_the_air) {
                centred(message, L"flew into an obstacle. R to fly again", kRed);
                break;
            }
            centred(message, format(L"crashed: %.1f m/s sink, %.0f m/s over the ground. R to fly again", t.sink, t.ground_speed), kRed);
            break;
        case Phase::Flying:
            // Someone who gives power without an armed motor wonders why nothing happens.
            if (!supervisor.armed && (sticks[THROTTLE] > kThrottleLow || supervisor.mode == MODE_AUTOPILOT)) {
                centred(message, arm_hint(sticks, keyboard, supervisor.mode == MODE_AUTOPILOT), kText);
            }
            break;
    }
    if ((f.phase() == Phase::Landed || f.phase() == Phase::Crashed) && app.recorder) {
        centred(message + line * 1.7f, app.recorder->failed() ? L"the log of this flight could not be written"
                                                              : L"L shows the log of this flight",
                app.recorder->failed() ? kRed : kText);
    }
    if (f.phase() == Phase::Flying && sticks[AUTOPILOT] > 0) {
        const std::wstring hint = auto_hint(f, keyboard);
        if (!hint.empty()) centred(message + line * 1.7f, hint, supervisor.mode == MODE_FALLBACK ? kRed : kText);
    }
}

// A simple pilot for --demo: climbs in a wide left turn and leaves the last part to the autopilot.
Channels demo_sticks(const Flight &flight, double time) {
    const AircraftState &s = flight.aircraft().state;
    Channels c{};
    c[AUTOPILOT] = flight.height() > 13 || flight.supervisor().mode == MODE_AUTOPILOT ? 1 : -1;
    c[TASK] = 1;
    c[ARM] = time > 0.5 ? 1 : -1;
    c[THROTTLE] = time > 1 ? (flight.airframe() == Airframe::Span50 ? 0.9 : 0.5) : -1;
    c[YAW] = clamp(-0.5 * (quat_roll(s.attitude) + 0.35), -0.35, 0.35);
    c[PITCH] = clamp(quat_pitch(s.attitude) - 0.12 + 0.1 * s.rates.y, -0.5, 0.5);
    return c;
}

void frame(App &app, double seconds, const Channels &sticks) {
    Flight &f = app.flight;
    f.set_channels(sticks);
    f.advance(seconds);
    if (app.recorder) app.recorder->step(f);
    app.time += seconds;
    app.sink += (f.aircraft().state.velocity.z - app.sink) * (1 - std::exp(-seconds / 0.4));
    app.propeller_angle = std::fmod(app.propeller_angle + 90 * std::sqrt(f.controls().throttle) * seconds, 2.0 * kPi);
    const Camera camera = app.rig.update(f, app.view, seconds);
    draw_hud(app, sticks);
    app.renderer->render(camera, scene(app), static_cast<float>(app.time));
}

void key(App &app, HWND window, WPARAM code) {
    switch (code) {
        case VK_SPACE: app.flight.launch(); break;
        case VK_ESCAPE: DestroyWindow(window); break;
        case 'R':
            app.flight.reset();
            if (app.transmitter) app.transmitter->reset_keyboard();
            app.rig.jump();
            break;
        case 'P':
            app.flight.set_airframe(app.flight.airframe() == Airframe::EasyStar ? Airframe::Span50 : Airframe::EasyStar);
            if (app.transmitter) {
                app.transmitter->reset_keyboard();
                app.transmitter->clear_trim();
            }
            app.rig.jump();
            break;
        case 'F':
            if (app.transmitter) app.transmitter->toggle_keyboard_autopilot();
            break;
        case 'M':
            if (app.transmitter) app.transmitter->toggle_keyboard_task(1);
            break;
        case 'H':
            if (app.transmitter) app.transmitter->toggle_keyboard_task(-1);
            break;
        case 'B': {
            const int next = (static_cast<int>(app.flight.fault()) + 1) % static_cast<int>(Fault::Count);
            app.flight.set_fault(static_cast<Fault>(next));
            break;
        }
        case 'N':
            if (app.transmitter) app.transmitter->clear_trim();
            break;
        case 'V':
            app.view = app.view == View::Pilot ? View::Chase : View::Pilot;
            app.rig.jump();
            break;
        case 'G': app.flight.set_wind(app.flight.mean_wind() >= 6 ? 0 : app.flight.mean_wind() + 2); break;
        case 'U': app.flight.set_rising_air(app.flight.rising_air() >= 2 ? 0 : app.flight.rising_air() + 1); break;
        case 'Q': app.flight.set_launch_heading(app.flight.launch_heading() - 45); break;
        case 'E': app.flight.set_launch_heading(app.flight.launch_heading() + 45); break;
        case 'O':
            set_low(app, !app.low);
            if (app.transmitter) app.transmitter->reset_keyboard();
            app.rig.jump();
            break;
        case 'C': app.flight.camera().set_fog(!app.flight.camera().fog()); break;
        case 'T': app.flight.set_radio(!app.flight.radio()); break;
        case 'L':
            // Opens the folder with the latest log selected, ready to send.
            if (app.recorder && !app.recorder->file().empty()) {
                const std::wstring select = L"/select,\"" + app.recorder->file().wstring() + L"\"";
                ShellExecuteW(window, L"open", L"explorer.exe", select.c_str(), nullptr, SW_SHOWNORMAL);
            }
            break;
        case 'K':
            if (app.transmitter) app.transmitter->toggle_keyboard();
            break;
        case VK_F1:
            if (app.transmitter) app.transmitter->toggle_keyboard_arm();
            break;
        default: break;
    }
}

LRESULT CALLBACK window_procedure(HWND window, UINT message, WPARAM w, LPARAM l) {
    App *app = reinterpret_cast<App *>(GetWindowLongPtrW(window, GWLP_USERDATA));
    switch (message) {
        case WM_KEYDOWN:
            if (app && (l & (1 << 30)) == 0) key(*app, window, w);  // ignores key repeat
            return 0;
        case WM_SIZE:
            if (app) {
                app->minimized = w == SIZE_MINIMIZED;
                if (app->renderer) app->renderer->resize(LOWORD(l), HIWORD(l));
            }
            return 0;
        case WM_DEVICECHANGE:
            if (app && app->transmitter && w == DBT_DEVNODES_CHANGED) app->transmitter->find();
            return TRUE;
        case WM_DESTROY: PostQuitMessage(0); return 0;
        default: return DefWindowProcW(window, message, w, l);
    }
}

std::filesystem::path log_folder() {
    PWSTR documents = nullptr;
    std::filesystem::path folder = L".";
    if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_Documents, 0, nullptr, &documents))) folder = documents;
    CoTaskMemFree(documents);
    return folder / L"AI Glider logs";
}

HWND create_window(HINSTANCE instance) {
    WNDCLASSEXW type{};
    type.cbSize = sizeof type;
    type.lpfnWndProc = window_procedure;
    type.hInstance = instance;
    type.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    type.lpszClassName = L"GliderSimulator";
    RegisterClassExW(&type);
    RECT size{0, 0, 1280, 720};
    AdjustWindowRect(&size, WS_OVERLAPPEDWINDOW, FALSE);
    return CreateWindowExW(0, type.lpszClassName, L"AI Glider simulator", WS_OVERLAPPEDWINDOW,
                           CW_USEDEFAULT, CW_USEDEFAULT, size.right - size.left,
                           size.bottom - size.top, nullptr, nullptr, instance, nullptr);
}

void run_demo(App &app, const std::wstring &picture, bool locked) {
    app.flight.set_wind(2);
    if (app.low) {
        // Longer, until it flies between the trees. Only the end is drawn.
        const auto sticks = [&] {
            Channels c = demo_sticks(app.flight, app.time);
            // A moved stick would stop the route.
            if (app.flight.supervisor().mode == MODE_AUTOPILOT) c[PITCH] = c[YAW] = 0;
            return c;
        };
        for (int i = 0; i < 32 * 30; ++i) {
            if (i == 90) app.flight.launch();
            app.flight.set_channels(sticks());
            app.flight.advance(1.0 / 30);
            app.time += 1.0 / 30;
        }
        for (int i = 0; i < 60; ++i) frame(app, 1.0 / 30, sticks());
        app.renderer->save(picture);
        return;
    }
    for (int i = 0; i < 15 * 30; ++i) {
        if (i == 90) app.flight.launch();
        if (locked && i == 14 * 30) app.flight.set_fault(Fault::Inertial);
        Channels sticks = demo_sticks(app.flight, app.time);
        if (app.flight.fault() == Fault::Inertial) sticks[AUTOPILOT] = -1;
        frame(app, 1.0 / 30, sticks);
    }
    app.renderer->save(picture);
}

void run(App &app) {
    LARGE_INTEGER frequency, last;
    QueryPerformanceFrequency(&frequency);
    QueryPerformanceCounter(&last);
    for (;;) {
        MSG message;
        while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE)) {
            if (message.message == WM_QUIT) return;
            TranslateMessage(&message);
            DispatchMessageW(&message);
        }
        LARGE_INTEGER now;
        QueryPerformanceCounter(&now);
        // After a hitch the simulation pauses instead of jumping ahead.
        const double passed = std::max(1e-6, static_cast<double>(now.QuadPart - last.QuadPart) /
                                                 static_cast<double>(frequency.QuadPart));
        const double seconds = std::min(0.05, passed);
        last = now;
        if (app.minimized) {
            WaitMessage();
            continue;
        }
        // Averaged over about a second, so that one hitch does not count.
        app.pace += (seconds / passed - app.pace) * std::min(1.0, passed);
        const bool ailerons = app.flight.aircraft().config.aileron_effectiveness > 0;
        frame(app, seconds, app.transmitter->read(seconds, ailerons));
    }
}

}  // namespace

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE, PWSTR, int show) {
    int count = 0;
    LPWSTR *arguments = CommandLineToArgvW(GetCommandLineW(), &count);
    const bool demo = count >= 3 && std::wstring(arguments[1]) == L"--demo";
    const std::wstring picture = demo ? arguments[2] : L"";
    const bool chase = demo && count >= 4 && std::wstring(arguments[3]) == L"chase";
    const bool easystar = demo && count >= 5 && std::wstring(arguments[4]) == L"easystar";
    const bool locked = demo && count >= 5 && std::wstring(arguments[4]) == L"locked";
    const bool trees = demo && count >= 5 && std::wstring(arguments[4]) == L"trees";
    LocalFree(arguments);

    try {
        SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);
        App app;
        const HWND window = create_window(instance);
        if (!window) throw std::runtime_error("cannot create a window");
        RECT client;
        GetClientRect(window, &client);
        app.renderer = std::make_unique<Renderer>(window, static_cast<UINT>(client.right),
                                                  static_cast<UINT>(client.bottom), demo);
        load_meshes(app);
        if (demo) {
            if (chase) app.view = View::Chase;
            if (easystar) app.flight.set_airframe(Airframe::EasyStar);
            if (trees) set_low(app, true);
            run_demo(app, picture, locked);
            return 0;
        }
        app.transmitter = std::make_unique<Transmitter>(window);
        app.recorder = std::make_unique<Recorder>(log_folder());
        SetWindowLongPtrW(window, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(&app));
        ShowWindow(window, show);
        run(app);
        return 0;
    } catch (const std::exception &error) {
        if (demo) {
            OutputDebugStringA(error.what());
            std::fprintf(stderr, "%s\n", error.what());
        } else {
            MessageBoxA(nullptr, error.what(), "AI Glider simulator", MB_ICONERROR);
        }
        return 1;
    }
}
