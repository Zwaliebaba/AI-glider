// Window, keyboard and main loop of the simulator.
//
//   simulator                                fly
//   simulator --demo picture.bmp [chase [easystar]]  fly 12 s by itself, save a picture and stop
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
    Renderer::MeshRange ground, scenery, windsock;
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
    m.scenery = r.add(make_scenery());
    m.windsock = r.add(make_windsock());
    for (const Airframe airframe : {Airframe::Span50, Airframe::EasyStar}) {
        Flight flight;
        flight.set_airframe(airframe);
        Glider &g = m.gliders[static_cast<std::size_t>(airframe)];
        g.shape = make_glider(flight.aircraft(), airframe == Airframe::EasyStar);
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
                                         {m.scenery, still, Material::Lit}};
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
    draws.push_back({g.body, body, Material::Lit});
    // Up elevator and right rudder: the rear edge moves up, or to the right.
    part(g.elevator, rotation_x(static_cast<float>(c.elevator)), g.shape.elevator_hinge);
    part(g.rudder, rotation_y(static_cast<float>(-c.rudder)), g.shape.rudder_hinge);
    part(g.propeller, rotation_z(static_cast<float>(app.propeller_angle)), g.shape.propeller_hub);
    for (std::size_t i = 3; i < 7; ++i) {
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

const wchar_t *fault_text(Fault fault) {
    switch (fault) {
        case Fault::Gnss: return L"GNSS silent";
        case Fault::Airspeed: return L"airspeed tube blocked";
        case Fault::Barometer: return L"barometer silent";
        case Fault::Compass: return L"compass silent";
        case Fault::Inertial: return L"inertial silent";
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
        return s.armed && !s.motor_locked ? L"" : L"auto glides down at a safe speed";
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
    const bool span50 = f.airframe() == Airframe::Span50;
    const bool keyboard = app.transmitter && app.transmitter->uses_keyboard();
    const std::wstring trim = keyboard ? trim_text(app.transmitter->pitch_trim(), app.transmitter->roll_trim())
                                       : L"on transmitter";
    const struct {
        const wchar_t *label;
        std::wstring value;
        std::uint32_t color;
    } rows[] = {
        {L"glider", span50 ? L"50 cm" : L"EasyStar 3", kText},
        {L"airspeed", format(L"%.1f m/s", f.airspeed()), f.phase() == Phase::Flying && f.airspeed() < (span50 ? 5.3 : 6.8) ? kRed : kText},
        {L"height", format(L"%.0f m", f.height()), kText},
        {L"climb", format(L"%+.1f m/s", -app.sink), kText},
        {L"distance", format(L"%.0f m", std::hypot(s.position.x, s.position.y)), kText},
        {L"time", format(L"%d:%02d", static_cast<int>(f.seconds_flown()) / 60, static_cast<int>(f.seconds_flown()) % 60), kText},
        {L"battery", format(L"%.0f %%", 100 * f.battery_left()), kText},
        {L"motor", supervisor.armed ? format(L"armed, %.0f %%", 100 * throttle) : L"disarmed", supervisor.armed ? kGreen : kDim},
        {L"control", who, color},
        {L"auto", auto_text(f), supervisor.mode == MODE_AUTOPILOT ? kGreen : kText},
        {L"sensors", fault_text(f.fault()), f.fault() == Fault::None ? kText : kRed},
        {L"trim", trim, kText},
        {L"wind", f.mean_wind() > 0 ? format(L"%.0f m/s, north", f.mean_wind()) : L"calm", kText},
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
                                                        L"5 arm",  L"6 auto",  L"7",       L"8"};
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

    const auto centred = [&](float at, const std::wstring &text, std::uint32_t text_color) {
        const float x = (static_cast<float>(r.width()) - r.text_width(text)) / 2;
        r.rectangle(x - 10, at - 4, r.text_width(text) + 20, line + 8, kPanel);
        r.text(x, at, text, text_color);
    };
    const float bottom = static_cast<float>(r.height()) - line - 16;
    centred(bottom - line - 8, keyboard ? L"F auto  B break a sensor  Shift+arrows trim  N clear trim  L log" : L"B break a sensor  L log", kDim);
    centred(bottom,
            keyboard ? L"arrows steer  W/S motor  F1 arm  Space launch  R reset  P plane  V view  G wind  T radio  Esc quit"
                     : L"Space launch  R reset  P plane  V view  G wind  T radio  K keyboard  Esc quit",
            kDim);
    const float message = static_cast<float>(r.height()) * 0.72f;
    const Touchdown &t = f.touchdown();
    if (!f.radio()) centred(message - line * 2, L"transmitter switched off: press T to switch it on", kRed);
    switch (f.phase()) {
        case Phase::Ready:
            centred(message, start_hint(f, sticks, keyboard), kText);
            break;
        case Phase::Landed:
            centred(message, format(L"landed %.0f m from you at %.1f m/s sink. R to fly again", t.distance, t.sink), kGreen);
            break;
        case Phase::Crashed:
            centred(message, format(L"crashed at %.1f m/s sink. R to fly again", t.sink), kRed);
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
    c[ARM] = time > 0.5 ? 1 : -1;
    c[THROTTLE] = time > 1 ? 0.3 : -1;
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
            app.rig.jump();
            break;
        case 'P':
            app.flight.set_airframe(app.flight.airframe() == Airframe::EasyStar ? Airframe::Span50 : Airframe::EasyStar);
            if (app.transmitter) app.transmitter->clear_trim();
            app.rig.jump();
            break;
        case 'F':
            if (app.transmitter) app.transmitter->toggle_keyboard_autopilot();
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

void run_demo(App &app, const std::wstring &picture) {
    app.flight.set_wind(2);
    for (int i = 0; i < 15 * 30; ++i) {
        if (i == 90) app.flight.launch();
        frame(app, 1.0 / 30, demo_sticks(app.flight, app.time));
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
        const double seconds = std::min(0.05, static_cast<double>(now.QuadPart - last.QuadPart) /
                                                  static_cast<double>(frequency.QuadPart));
        last = now;
        if (app.minimized) {
            WaitMessage();
            continue;
        }
        frame(app, seconds, app.transmitter->read(seconds));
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
            run_demo(app, picture);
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
