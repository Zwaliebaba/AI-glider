// The flight data on the pilot's transmitter, read from the bytes that the supervisor sends to the
// radio receiver. Decodes them as EdgeTX does, apart from the supervisor's own code.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

struct PilotScreen
{
  std::optional<double> battery;  // V, one cell
  std::optional<double> height;   // m above the starting point
  std::optional<double> airspeed; // km/h
  std::string mode;
  int frames = 0;

  void Receive(const std::uint8_t* _wire, std::size_t _size);
};
