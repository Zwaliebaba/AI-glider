#include "supervisor/telemetry.h"

#include <string.h>

// Channels in the frame of the flight computer, counted from 0. The value 0 means unknown.
enum
{
  ChannelCell = 6,     // 10 mV
  ChannelHeight = 7,   // 0.2 m, plus HeightOffset
  ChannelAirspeed = 8, // 0.1 m/s, plus 1
  ChannelTask = 9,
  ChannelCounter = 15
};

enum
{
  HeightOffset = 500
};

static uint16_t Known(int32_t _value)
{
  return (uint16_t)(_value < 1 ? 1 : _value > CrsfRawMax ? CrsfRawMax : _value);
}

void TelemetryPackReport(const FlightReport* _report, uint16_t _raw[CrsfChannels])
{
  _raw[ChannelCell] = _report->cellKnown ? Known(_report->cellMv / 10) : 0;
  _raw[ChannelHeight] = _report->heightKnown ? Known(_report->heightDm / 2 + HeightOffset) : 0;
  _raw[ChannelAirspeed] = _report->airspeedKnown ? Known(_report->airspeedDms + 1) : 0;
  _raw[ChannelTask] = (uint16_t)_report->task;
}

FlightReport TelemetryUnpackReport(const uint16_t _raw[CrsfChannels])
{
  FlightReport report = {
    .cellKnown = _raw[ChannelCell] != 0,
    .heightKnown = _raw[ChannelHeight] != 0,
    .airspeedKnown = _raw[ChannelAirspeed] != 0,
    .task = _raw[ChannelTask] <= ReportedDescend ? (ReportedTask)_raw[ChannelTask] : ReportedNothing,
  };
  if (report.cellKnown)
    report.cellMv = _raw[ChannelCell] * 10;
  if (report.heightKnown)
    report.heightDm = (_raw[ChannelHeight] - HeightOffset) * 2;
  if (report.airspeedKnown)
    report.airspeedDms = _raw[ChannelAirspeed] - 1;
  return report;
}

void TelemetryInit(Telemetry* _t, uint32_t _nowMs)
{
  memset(_t, 0, sizeof *_t);
  _t->sentMs = _nowMs;
}

void TelemetryAutopilotFrame(Telemetry* _t, const CrsfFrame* _frame, uint32_t _nowMs)
{
  uint16_t raw[CrsfChannels];
  if (!CrsfDecodeChannels(_frame, raw))
    return;
  // A crashed flight computer can repeat its last frame, with values that are no longer true.
  const bool running = raw[ChannelCounter] != _t->counter;
  _t->counter = raw[ChannelCounter];
  if (!running)
    return;
  _t->report = TelemetryUnpackReport(raw);
  _t->received = true;
  _t->receivedMs = _nowMs;
}

// CRSF sends the high byte first.
static void PutU16(CrsfFrame* _frame, int32_t _value)
{
  const uint16_t value = (uint16_t)(_value < 0 ? 0 : _value > UINT16_MAX ? UINT16_MAX : _value);
  _frame->payload[_frame->size++] = (uint8_t)(value >> 8);
  _frame->payload[_frame->size++] = (uint8_t)(value & 0xFFu);
}

// EdgeTX shows at most 13 characters.
static const char* ModeText(const Supervisor* _s, ReportedTask _task)
{
  switch (_s->mode)
  {
  case ModeWaiting:
    return "WAITING";
  case ModePilot:
    return !_s->armed ? "DISARMED" : _s->batteryEmpty ? "BATTERY EMPTY" : _s->motorLocked ? "MOTOR LOCKED" : "MANUAL";
  case ModeFallback:
    return "FALLBACK";
  case ModeAutopilot:
    break;
  }
  if (_s->armed && _s->batteryEmpty)
    return "BATTERY EMPTY";
  switch (_task)
  {
  case ReportedNothing:
    break;
  case ReportedHold:
    return "HOLD";
  case ReportedRoute:
    return "ROUTE";
  case ReportedHome:
    return "HOME";
  case ReportedTurnBack:
    return "TURN BACK";
  case ReportedNoPosition:
    return "NO POSITION";
  case ReportedDescend:
    return "DESCEND";
  }
  return "AUTOPILOT";
}

enum
{
  ItemMode,
  ItemBattery,
  ItemHeight,
  ItemAirspeed,
  ItemCount
};

// False if the value is not known.
static bool BuildItem(uint8_t _item, const Supervisor* _s, const FlightReport* _report, CrsfFrame* _frame)
{
  _frame->size = 0;
  switch (_item)
  {
  case ItemMode:
  {
    const char* text = ModeText(_s, _report->task);
    const size_t size = strlen(text) + 1; // the closing zero belongs to it
    _frame->type = CrsfTypeFlightMode;
    _frame->size = (uint8_t)size;
    memcpy(_frame->payload, text, size);
    return true;
  }
  case ItemBattery:
    // 0.1 V. Current, used charge and percentage follow; they stay 0 because nothing measures them.
    _frame->type = CrsfTypeBattery;
    PutU16(_frame, (_report->cellMv + 50) / 100);
    memset(_frame->payload + _frame->size, 0, 6);
    _frame->size = 8;
    return _report->cellKnown;
  case ItemHeight:
    // 0.1 m, plus 1000 m. The vertical speed may be left out.
    _frame->type = CrsfTypeHeight;
    PutU16(_frame, _report->heightDm + 10000);
    return _report->heightKnown;
  case ItemAirspeed:
    _frame->type = CrsfTypeAirspeed;
    PutU16(_frame, (_report->airspeedDms * 36 + 5) / 10); // 0.1 km/h
    return _report->airspeedKnown;
  default:
    return false;
  }
}

size_t TelemetryNextFrame(Telemetry* _t, const Supervisor* _s, uint32_t _nowMs, uint8_t _out[CrsfMaxFrame])
{
  if (_t->received && _nowMs - _t->receivedMs > TelemetryStaleMs)
  {
    _t->received = false;
    memset(&_t->report, 0, sizeof _t->report);
  }
  if (_nowMs - _t->sentMs < TelemetryPeriodMs)
    return 0;
  _t->sentMs = _nowMs;
  for (int i = 0; i < ItemCount; ++i)
  {
    CrsfFrame frame;
    const uint8_t item = _t->next;
    _t->next = (uint8_t)((_t->next + 1u) % ItemCount);
    if (BuildItem(item, _s, &_t->report, &frame))
      return CrsfEncodeFrame(&frame, _out);
  }
  return 0;
}
