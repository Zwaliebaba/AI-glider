// Reads the pilot: an EdgeTX transmitter connected by USB, or else the keyboard.
#pragma once

#define DIRECTINPUT_VERSION 0x0800
#include <windows.h>

#include <dinput.h>
#include <wrl/client.h>

#include <string>

#include "flight.h"

class Transmitter
{
public:
  explicit Transmitter(HWND window);

  // Looks for a joystick again. Call when Windows reports a device change.
  void find();
  Channels read(double seconds, bool ailerons);

  void toggle_keyboard()
  {
    prefer_keyboard_ = !prefer_keyboard_;
  }
  void toggle_keyboard_arm()
  {
    keyboard_[ARM] = -keyboard_[ARM];
  }
  void toggle_keyboard_autopilot()
  {
    keyboard_[AUTOPILOT] = -keyboard_[AUTOPILOT];
  }
  // The switch on channel 7: 1 flies the route, -1 flies home, 0 holds bank and height.
  void toggle_keyboard_task(double position)
  {
    keyboard_[TASK] = keyboard_[TASK] == position ? 0 : position;
  }
  // Throttle at zero and all switches off, as before a flight. The trim stays.
  void reset_keyboard();
  // Moves the neutral position of the keyboard sticks. A real transmitter has its own trim.
  double pitch_trim() const
  {
    return pitch_trim_;
  }
  double roll_trim() const
  {
    return roll_trim_;
  }
  void clear_trim()
  {
    pitch_trim_ = roll_trim_ = 0;
  }
  bool uses_keyboard() const
  {
    return !stick_ || prefer_keyboard_;
  }
  std::wstring name() const
  {
    return uses_keyboard() ? L"keyboard" : name_;
  }

private:
  bool read_stick(Channels& channels);
  void read_keyboard(double seconds);

  HWND window_;
  Microsoft::WRL::ComPtr<IDirectInput8W> input_;
  Microsoft::WRL::ComPtr<IDirectInputDevice8W> stick_;
  std::wstring name_;
  Channels keyboard_{};
  double pitch_trim_ = 0, roll_trim_ = 0;
  bool prefer_keyboard_ = false;
};
