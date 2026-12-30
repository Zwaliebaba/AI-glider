#include "pilot_screen.h"

#include <algorithm>

extern "C"
{
#include "supervisor/crsf.h"
}

void PilotScreen::Receive(const std::uint8_t* _wire, std::size_t _size)
{
  CrsfParser parser;
  CrsfParserInit(&parser);
  CrsfFrame frame;
  for (std::size_t i = 0; i < _size; ++i)
  {
    if (!CrsfParserFeed(&parser, _wire[i], &frame))
      continue;
    ++frames;
    const int first = frame.payload[0] << 8 | frame.payload[1];
    switch (frame.type)
    {
    case 0x08:
      battery = first / 10.0;
      break;
    case 0x09:
      height = (first & 0x8000) ? first & 0x7FFF : (first - 10000) / 10.0;
      break;
    case 0x0A:
      airspeed = first / 10.0;
      break;
    case 0x21:
      // EdgeTX shows at most 13 characters.
      mode.assign(reinterpret_cast<const char*>(frame.payload), std::min<std::size_t>(frame.size, 14) - 1);
      break;
    default:
      break;
    }
  }
}
