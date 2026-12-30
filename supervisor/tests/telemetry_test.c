// Checks the frames for the transmitter byte by byte, and that telemetry never disturbs control.
#include "supervisor/telemetry.h"

#include <stdio.h>
#include <string.h>

static int g_failures = 0;

#define CHECK(condition) Check((condition), #condition, __LINE__)
static void Check(bool _ok, const char* _what, int _line)
{
  if (_ok)
    return;
  ++g_failures;
  printf("  FAIL line %d: %s\n", _line, _what);
}

static const FlightReport REPORT = {
  .cellKnown = true,
  .heightKnown = true,
  .airspeedKnown = true,
  .cellMv = 3700,
  .heightDm = 100,
  .airspeedDms = 100,
  .task = ReportedRoute,
};

static CrsfFrame FlightComputerFrame(const FlightReport* _report, uint16_t _counter)
{
  uint16_t raw[CrsfChannels] = {0};
  TelemetryPackReport(_report, raw);
  raw[15] = _counter;
  uint8_t wire[CrsfChannelsFrame];
  CrsfEncodeChannels(raw, wire);
  CrsfFrame frame = {.type = CrsfTypeChannels, .size = CrsfChannelsFrame - 4};
  memcpy(frame.payload, wire + 3, frame.size);
  return frame;
}

static Supervisor MakeSupervisor(void)
{
  const SupervisorConfig config = SupervisorDefaultConfig();
  Supervisor s;
  SupervisorInit(&s, &config, 0);
  return s;
}

typedef struct
{
  uint8_t wire[CrsfMaxFrame];
  size_t size;
  int count;
} Sent;

// Runs for one second and keeps the last frame of one type.
static Sent Collect(Telemetry* _t, const Supervisor* _s, uint32_t* _now, uint8_t _type, bool _flightComputerRuns)
{
  Sent sent = {.count = 0};
  for (int step = 0; step < 200; ++step)
  {
    *_now += 5;
    if (_flightComputerRuns)
    {
      const CrsfFrame frame = FlightComputerFrame(&REPORT, (uint16_t)(step + 1));
      TelemetryAutopilotFrame(_t, &frame, *_now);
    }
    uint8_t wire[CrsfMaxFrame];
    const size_t size = TelemetryNextFrame(_t, _s, *_now, wire);
    if (size == 0 || wire[2] != _type)
      continue;
    memcpy(sent.wire, wire, size);
    sent.size = size;
    ++sent.count;
  }
  return sent;
}

static bool Same(const Sent* _sent, const uint8_t* _expected, size_t _size)
{
  return _sent->size == _size && memcmp(_sent->wire, _expected, _size) == 0;
}

// The payloads follow by hand from the specification, and the checksums were computed separately,
// so that this test cannot share a mistake with the code.
static void KnownFrames(void)
{
  Supervisor s = MakeSupervisor();
  s.mode = ModeAutopilot;
  Telemetry t;
  TelemetryInit(&t, 0);
  uint32_t now = 0;
  const uint8_t battery[] = {0xC8, 0x0A, 0x08, 0x00, 0x25, 0, 0, 0, 0, 0, 0, 0x7B}; // 3.7 V
  const uint8_t height[] = {0xC8, 0x04, 0x09, 0x27, 0x74, 0x74};                    // 10 m
  const uint8_t airspeed[] = {0xC8, 0x04, 0x0A, 0x01, 0x68, 0x2E};                  // 36.0 km/h
  const uint8_t mode[] = {0xC8, 0x08, 0x21, 'R', 'O', 'U', 'T', 'E', 0, 0xEB};
  Sent sent = Collect(&t, &s, &now, 0x08, true);
  CHECK(Same(&sent, battery, sizeof battery) && sent.count >= 2);
  sent = Collect(&t, &s, &now, 0x09, true);
  CHECK(Same(&sent, height, sizeof height) && sent.count >= 2);
  sent = Collect(&t, &s, &now, 0x0A, true);
  CHECK(Same(&sent, airspeed, sizeof airspeed) && sent.count >= 2);
  sent = Collect(&t, &s, &now, 0x21, true);
  CHECK(Same(&sent, mode, sizeof mode) && sent.count >= 2);
}

static void ReportSurvivesTheLink(void)
{
  for (int32_t height = -998; height <= 3094; height += 2)
  {
    FlightReport report = REPORT;
    report.heightDm = height;
    report.airspeedDms = (height + 998) / 2;
    report.cellMv = 10 + (height + 998) / 2 * 10;
    if (report.cellMv > 20470)
      report.cellMv = 20470;
    uint16_t raw[CrsfChannels];
    memset(raw, 0xFF, sizeof raw);
    TelemetryPackReport(&report, raw);
    const FlightReport back = TelemetryUnpackReport(raw);
    CHECK(back.heightKnown && back.heightDm == report.heightDm);
    CHECK(back.airspeedKnown && back.airspeedDms == report.airspeedDms);
    CHECK(back.cellKnown && back.cellMv == report.cellMv);
    CHECK(back.task == ReportedRoute);
    CHECK(raw[0] == 0xFFFF && raw[5] == 0xFFFF && raw[14] == 0xFFFF); // steering and status stay alone
  }
  FlightReport far = REPORT;
  far.heightDm = -20000;
  uint16_t raw[CrsfChannels] = {0};
  TelemetryPackReport(&far, raw);
  CHECK(TelemetryUnpackReport(raw).heightDm == -998); // the nearest value, not "unknown"
  far.heightDm = 20000;
  TelemetryPackReport(&far, raw);
  CHECK(TelemetryUnpackReport(raw).heightDm == 3094);
  const uint16_t empty[CrsfChannels] = {0};
  const FlightReport none = TelemetryUnpackReport(empty);
  CHECK(!none.cellKnown && !none.heightKnown && !none.airspeedKnown && none.task == ReportedNothing);
}

static void UnknownValuesAreLeftOut(void)
{
  const Supervisor s = MakeSupervisor();
  Telemetry t;
  TelemetryInit(&t, 0);
  uint32_t now = 0;
  CHECK(Collect(&t, &s, &now, 0x21, false).count >= 9); // without a flight computer: only the mode
  CHECK(Collect(&t, &s, &now, 0x08, true).count > 0);
  Collect(&t, &s, &now, 0x08, false); // it stops, and what it said becomes too old
  CHECK(Collect(&t, &s, &now, 0x08, false).count == 0);
  CHECK(Collect(&t, &s, &now, 0x09, false).count == 0);
  CHECK(Collect(&t, &s, &now, 0x0A, false).count == 0);

  // A frozen flight computer repeats one frame.
  const CrsfFrame frozen = FlightComputerFrame(&REPORT, 7);
  int heights = 0;
  for (int step = 0; step < 600; ++step)
  {
    now += 5;
    TelemetryAutopilotFrame(&t, &frozen, now);
    uint8_t wire[CrsfMaxFrame];
    if (TelemetryNextFrame(&t, &s, now, wire) > 0 && wire[2] == 0x09 && step > 110)
      ++heights;
  }
  CHECK(heights == 0);
}

static void ModeTexts(void)
{
  const struct
  {
    SupervisorMode mode;
    bool armed, locked, empty;
    const char* text;
  } cases[] = {
    {ModeWaiting, false, false, false, "WAITING"},  {ModePilot, false, false, false, "DISARMED"},
    {ModePilot, true, false, false, "MANUAL"},      {ModePilot, true, true, false, "MOTOR LOCKED"},
    {ModePilot, true, true, true, "BATTERY EMPTY"}, {ModePilot, false, false, true, "DISARMED"},
    {ModeAutopilot, true, false, false, "ROUTE"},   {ModeAutopilot, true, false, true, "BATTERY EMPTY"},
    {ModeFallback, true, true, true, "FALLBACK"},
  };
  for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i)
  {
    Supervisor s = MakeSupervisor();
    s.mode = cases[i].mode;
    s.armed = cases[i].armed;
    s.motorLocked = cases[i].locked;
    s.batteryEmpty = cases[i].empty;
    Telemetry t;
    TelemetryInit(&t, 0);
    uint32_t now = 0;
    const Sent sent = Collect(&t, &s, &now, 0x21, true);
    CHECK(sent.count > 0 && strcmp((const char*)sent.wire + 3, cases[i].text) == 0);
    CHECK(strlen(cases[i].text) <= 13);
  }
}

// Steady: one short frame per period, so the send queue of 256 bytes never fills. Also when the
// clock wraps around.
static void LoadStaysSmall(void)
{
  const Supervisor s = MakeSupervisor();
  Telemetry t;
  uint32_t now = UINT32_MAX - 5000;
  TelemetryInit(&t, now);
  size_t bytes = 0, largest = 0;
  int frames = 0;
  for (int step = 0; step < 2000; ++step)
  {
    now += 5;
    const CrsfFrame frame = FlightComputerFrame(&REPORT, (uint16_t)(step + 1));
    TelemetryAutopilotFrame(&t, &frame, now);
    uint8_t wire[CrsfMaxFrame];
    const size_t size = TelemetryNextFrame(&t, &s, now, wire);
    bytes += size;
    frames += size > 0;
    if (size > largest)
      largest = size;
  }
  CHECK(frames == 100);
  CHECK(largest <= 18);
  CHECK(bytes <= 1800); // in 10 seconds; the wire carries 420,000
}

// Two supervisors get the same input, one of them with telemetry. Random reports, some of them
// nonsense. Their state and outputs must stay equal.
static void ControlDoesNotNoticeTelemetry(void)
{
  SupervisorConfig config = SupervisorDefaultConfig();
  config.autopilotAllowed = true;
  Supervisor plain, with;
  SupervisorInit(&plain, &config, 0);
  SupervisorInit(&with, &config, 0);
  Telemetry t;
  TelemetryInit(&t, 0);
  uint32_t random = 4711, now = 0;
  int sent = 0;
  bool autopilotFlew = false;
  for (int step = 0; step < 100000; ++step)
  {
    now += 5;
    random = random * 1664525u + 1013904223u;
    const uint32_t r = random >> 8;
    uint16_t raw[CrsfChannels];
    for (int i = 0; i < CrsfChannels; ++i)
      raw[i] = (uint16_t)((r >> (i % 12)) & CrsfRawMax);
    const uint32_t phase = now / 2000 % 8;
    uint8_t wire[CrsfChannelsFrame];
    CrsfFrame frame = {.type = CrsfTypeChannels, .size = CrsfChannelsFrame - 4};
    if (phase != 5) // else the radio is gone
    {
      uint16_t sticks[CrsfChannels];
      memcpy(sticks, raw, sizeof sticks);
      sticks[2] = phase < 2 ? 172 : 1000;
      sticks[4] = phase == 0 ? 172 : 1811;
      sticks[5] = phase < 3 ? 172 : 1811;
      CrsfEncodeChannels(sticks, wire);
      memcpy(frame.payload, wire + 3, frame.size);
      SupervisorRadioFrame(&plain, &frame, now);
      SupervisorRadioFrame(&with, &frame, now);
    }
    if (phase != 7) // else the flight computer is gone
    {
      raw[14] = 1811;
      raw[15] = (uint16_t)(step & CrsfRawMax);
      CrsfEncodeChannels(raw, wire);
      memcpy(frame.payload, wire + 3, frame.size);
      SupervisorAutopilotFrame(&plain, &frame, now);
      SupervisorAutopilotFrame(&with, &frame, now);
      TelemetryAutopilotFrame(&t, &frame, now);
    }
    const SupervisorOutput a = SupervisorUpdate(&plain, 5000, now);
    const SupervisorOutput b = SupervisorUpdate(&with, 5000, now);
    uint8_t out[CrsfMaxFrame];
    sent += TelemetryNextFrame(&t, &with, now, out) > 0;
    CHECK(a.motorUs == b.motorUs && memcmp(a.servoUs, b.servoUs, sizeof a.servoUs) == 0);
    CHECK(a.lightOk == b.lightOk && a.lightPilot == b.lightPilot && a.lightError == b.lightError);
    CHECK(plain.mode == with.mode && plain.armed == with.armed && plain.motorLocked == with.motorLocked);
    CHECK(plain.radio.up == with.radio.up && plain.autopilot.up == with.autopilot.up);
    autopilotFlew = autopilotFlew || with.mode == ModeAutopilot;
  }
  CHECK(sent == 5000 && autopilotFlew);
}

static void TooLongFramesAreRefused(void)
{
  uint8_t out[CrsfMaxFrame];
  CrsfFrame frame = {.type = 0x21, .size = 60};
  CHECK(CrsfEncodeFrame(&frame, out) == CrsfMaxFrame);
  frame.size = 61;
  CHECK(CrsfEncodeFrame(&frame, out) == 0);
}

int main(void)
{
  KnownFrames();
  ReportSurvivesTheLink();
  UnknownValuesAreLeftOut();
  ModeTexts();
  LoadStaysSmall();
  ControlDoesNotNoticeTelemetry();
  TooLongFramesAreRefused();
  printf("%d failures\n", g_failures);
  return g_failures != 0;
}
