#include "transmitter.h"

#include <algorithm>

#include "error.h"

namespace {

constexpr LONG kRange = 1000;
constexpr double kTrimPerSecond = 0.04, kTrimLimit = 0.15;

struct Search {
    IDirectInput8W *input;
    IDirectInputDevice8W *found;
    std::wstring name;
};

BOOL CALLBACK take_first(const DIDEVICEINSTANCEW *instance, void *context) {
    Search &search = *static_cast<Search *>(context);
    if (FAILED(search.input->CreateDevice(instance->guidInstance, &search.found, nullptr))) {
        return DIENUM_CONTINUE;
    }
    search.name = instance->tszProductName;
    return DIENUM_STOP;
}

bool pressed(HWND window, int key) {
    return GetForegroundWindow() == window && (GetAsyncKeyState(key) & 0x8000) != 0;
}

}  // namespace

Transmitter::Transmitter(HWND window) : window_(window) {
    reset_keyboard();
    check(DirectInput8Create(GetModuleHandleW(nullptr), DIRECTINPUT_VERSION, IID_IDirectInput8W,
                             reinterpret_cast<void **>(input_.GetAddressOf()), nullptr),
          "DirectInput8Create");
    find();
}

void Transmitter::reset_keyboard() {
    keyboard_[THROTTLE] = keyboard_[ARM] = keyboard_[AUTOPILOT] = -1;
    keyboard_[TASK] = 0;
}

void Transmitter::find() {
    stick_.Reset();
    Search search{input_.Get(), nullptr, {}};
    input_->EnumDevices(DI8DEVCLASS_GAMECTRL, take_first, &search, DIEDFL_ATTACHEDONLY);
    if (!search.found) return;
    stick_.Attach(search.found);
    name_ = search.name;
    DIPROPRANGE range{};
    range.diph = {sizeof range, sizeof(DIPROPHEADER), 0, DIPH_DEVICE};
    range.lMin = -kRange;
    range.lMax = kRange;
    if (FAILED(stick_->SetDataFormat(&c_dfDIJoystick2)) ||
        FAILED(stick_->SetCooperativeLevel(window_, DISCL_BACKGROUND | DISCL_NONEXCLUSIVE)) ||
        FAILED(stick_->SetProperty(DIPROP_RANGE, &range.diph))) {
        stick_.Reset();
    }
}

// EdgeTX sends channels 1 to 6 as X, Y, Z, Rx, Ry, Rz; Windows sees 7 and 8 as sliders 1 and 0.
bool Transmitter::read_stick(Channels &channels) {
    DIJOYSTATE2 state{};
    stick_->Poll();
    HRESULT result = stick_->GetDeviceState(sizeof state, &state);
    if (result == DIERR_INPUTLOST || result == DIERR_NOTACQUIRED) {
        stick_->Acquire();
        result = stick_->GetDeviceState(sizeof state, &state);
    }
    if (FAILED(result)) return false;
    const LONG axes[CHANNEL_COUNT] = {state.lX,  state.lY,  state.lZ,           state.lRx,
                                      state.lRy, state.lRz, state.rglSlider[1], state.rglSlider[0]};
    for (std::size_t i = 0; i < channels.size(); ++i) {
        channels[i] = static_cast<double>(axes[i]) / kRange;
    }
    return true;
}

void Transmitter::read_keyboard(double seconds) {
    const auto toward = [seconds](double &value, double target, double rate) {
        value += std::clamp(target - value, -rate * seconds, rate * seconds);
    };
    const auto key = [this](int code) { return pressed(window_, code) ? 1.0 : 0.0; };
    // Keys are all or nothing, so they move the stick only part of the way.
    double roll = key(VK_RIGHT) - key(VK_LEFT), pitch = key(VK_UP) - key(VK_DOWN);
    if (pressed(window_, VK_SHIFT)) {
        const double step = kTrimPerSecond * seconds;
        roll_trim_ = std::clamp(roll_trim_ + step * roll, -kTrimLimit, kTrimLimit);
        pitch_trim_ = std::clamp(pitch_trim_ + step * pitch, -kTrimLimit, kTrimLimit);
        roll = pitch = 0;
    }
    toward(keyboard_[ROLL], roll_trim_ + 0.35 * roll, 2.5);
    toward(keyboard_[PITCH], pitch_trim_ + 0.35 * pitch, 2.5);
    keyboard_[THROTTLE] =
        std::clamp(keyboard_[THROTTLE] + 1.2 * seconds * (key('W') - key('S')), -1.0, 1.0);
}

Channels Transmitter::read(double seconds, bool ailerons) {
    read_keyboard(seconds);
    Channels channels = keyboard_;
    if (!uses_keyboard() && !read_stick(channels)) {
        // Unplugged: centred sticks and no motor until a transmitter is found again.
        stick_.Reset();
        reset_keyboard();
        channels = keyboard_;
    }
    // Without ailerons the roll stick moves the rudder.
    if (!ailerons) channels[YAW] = std::clamp(channels[YAW] + channels[ROLL], -1.0, 1.0);
    return channels;
}
