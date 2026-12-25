// Reads the pilot: an EdgeTX transmitter connected by USB, or else the keyboard.
#pragma once

#define DIRECTINPUT_VERSION 0x0800
#include <windows.h>

#include <dinput.h>
#include <wrl/client.h>

#include <string>

#include "flight.h"

class Transmitter {
public:
    explicit Transmitter(HWND window);

    // Looks for a joystick again. Call when Windows reports a device change.
    void find();
    Channels read(double seconds);

    void toggle_keyboard() { prefer_keyboard_ = !prefer_keyboard_; }
    void toggle_keyboard_arm() { keyboard_[ARM] = -keyboard_[ARM]; }
    bool uses_keyboard() const { return !stick_ || prefer_keyboard_; }
    std::wstring name() const { return uses_keyboard() ? L"keyboard" : name_; }

private:
    bool read_stick(Channels &channels);
    void read_keyboard(double seconds);

    HWND window_;
    Microsoft::WRL::ComPtr<IDirectInput8W> input_;
    Microsoft::WRL::ComPtr<IDirectInputDevice8W> stick_;
    std::wstring name_;
    Channels keyboard_{};
    bool prefer_keyboard_ = false;
};
