// Checks the CRSF decoder and every rule about who controls the glider.
#include "supervisor/supervisor.h"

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

enum
{
  StepMs = 5,
  RadioPeriodMs = 20,
  AutopilotPeriodMs = 20
};
enum
{
  Low = 988,
  Mid = 1500,
  High = 2012
};

// A bench with a transmitter, a flight computer and a supervisor.
typedef struct
{
  Supervisor s;
  SupervisorOutput out;
  uint32_t now;
  bool radioOn, autopilotOn, autopilotFrozen, autopilotReady;
  uint16_t stickUs[CrsfChannels];
  uint16_t autopilotUs[6];
  uint16_t counter;
  uint16_t supplyMv;
  int cellMv, dipMv; // one lithium cell at rest, and how far full throttle pulls it down; 0 for a fixed supply
} Bench;

static CrsfFrame ChannelsFrame(const uint16_t _raw[CrsfChannels])
{
  uint8_t wire[CrsfChannelsFrame];
  CrsfEncodeChannels(_raw, wire);
  CrsfParser parser;
  CrsfParserInit(&parser);
  CrsfFrame frame = {0};
  bool complete = false;
  for (int i = 0; i < CrsfChannelsFrame; ++i)
    complete = CrsfParserFeed(&parser, wire[i], &frame);
  CHECK(complete);
  return frame;
}

static CrsfFrame QualityFrame(uint8_t _percent)
{
  CrsfFrame frame = {.type = CrsfTypeLinkStatistics, .size = 10};
  frame.payload[2] = _percent;
  return frame;
}

static Bench BenchAt(bool _autopilotAllowed, uint32_t _startMs)
{
  SupervisorConfig config = SupervisorDefaultConfig();
  config.autopilotAllowed = _autopilotAllowed;
  Bench b = {.now = _startMs, .supplyMv = 5000, .autopilotReady = true};
  SupervisorInit(&b.s, &config, b.now);
  for (int i = 0; i < CrsfChannels; ++i)
    b.stickUs[i] = Mid;
  b.stickUs[2] = b.stickUs[4] = b.stickUs[5] = Low;
  for (int i = 0; i < 6; ++i)
    b.autopilotUs[i] = 1600;
  return b;
}

static Bench MakeBench(bool _autopilotAllowed)
{
  return BenchAt(_autopilotAllowed, 1000);
}

static void Run(Bench* _b, uint32_t _ms)
{
  for (uint32_t t = 0; t < _ms; t += StepMs)
  {
    _b->now += StepMs;
    if (_b->radioOn && t % RadioPeriodMs == 0)
    {
      uint16_t raw[CrsfChannels];
      for (int i = 0; i < CrsfChannels; ++i)
        raw[i] = CrsfUsToRaw(_b->stickUs[i]);
      const CrsfFrame frame = ChannelsFrame(raw);
      SupervisorRadioFrame(&_b->s, &frame, _b->now);
    }
    if (_b->autopilotOn && t % AutopilotPeriodMs == 0)
    {
      uint16_t raw[CrsfChannels] = {0};
      for (int i = 0; i < 6; ++i)
        raw[i] = CrsfUsToRaw(_b->autopilotUs[i]);
      raw[14] = CrsfUsToRaw(_b->autopilotReady ? High : Low);
      if (!_b->autopilotFrozen)
        _b->counter = (uint16_t)((_b->counter + 1) % 2048);
      raw[15] = _b->counter;
      const CrsfFrame frame = ChannelsFrame(raw);
      SupervisorAutopilotFrame(&_b->s, &frame, _b->now);
    }
    if (_b->cellMv > 0)
    {
      const int throttle = _b->out.motorUs - SupervisorMotorOffUs;
      _b->supplyMv = (uint16_t)(_b->cellMv - _b->dipMv * throttle / 1000 * throttle / 1000);
    }
    _b->out = SupervisorUpdate(&_b->s, _b->supplyMv, _b->now);
  }
}

static void Arm(Bench* _b)
{
  _b->radioOn = true;
  Run(_b, 500);
  _b->stickUs[4] = High;
  Run(_b, 100);
  CHECK(_b->s.armed);
  _b->stickUs[2] = 1700;
  Run(_b, 100);
}

// Armed and at 1700 microseconds, on a board that hangs on one cell.
static Bench CellBench(bool _autopilotAllowed, int _cellMv, int _dipMv)
{
  Bench b = MakeBench(_autopilotAllowed);
  SupervisorConfig config = SupervisorOneCellConfig();
  config.autopilotAllowed = _autopilotAllowed;
  SupervisorInit(&b.s, &config, b.now);
  b.out.motorUs = SupervisorMotorOffUs;
  b.cellMv = 4100;
  Arm(&b);
  b.cellMv = _cellMv;
  b.dipMv = _dipMv;
  return b;
}

static void Throttle(Bench* _b, uint16_t _us, uint32_t _ms)
{
  _b->stickUs[2] = _us;
  Run(_b, _ms);
}

static bool MotorOff(const Bench* _b)
{
  return _b->out.motorUs == SupervisorMotorOffUs;
}

static uint16_t StatusBits(Bench* _b)
{
  uint8_t wire[CrsfChannelsFrame];
  SupervisorStatusFrame(&_b->s, wire);
  CrsfParser parser;
  CrsfParserInit(&parser);
  CrsfFrame frame = {0};
  for (int i = 0; i < CrsfChannelsFrame; ++i)
    CrsfParserFeed(&parser, wire[i], &frame);
  uint16_t raw[CrsfChannels] = {0};
  CHECK(CrsfDecodeChannels(&frame, raw));
  return raw[14];
}

static bool NearUs(uint16_t _a, uint16_t _b)
{
  return _a <= _b + 1 && _b <= _a + 1;
}

static void CrsfRoundTrip(void)
{
  uint16_t raw[CrsfChannels], back[CrsfChannels];
  for (int i = 0; i < CrsfChannels; ++i)
    raw[i] = (uint16_t)(i * 136 + 7);
  const CrsfFrame frame = ChannelsFrame(raw);
  CHECK(CrsfDecodeChannels(&frame, back));
  CHECK(memcmp(raw, back, sizeof raw) == 0);
  CHECK(CrsfRawToUs(172) == 988);
  CHECK(CrsfRawToUs(992) == 1500);
  CHECK(CrsfRawToUs(1811) == 2011);
  CHECK(CrsfRawToUs(0) == 988 && CrsfRawToUs(2047) == 2012);
  for (uint16_t us = 988; us <= 2011; ++us)
    CHECK(NearUs(CrsfRawToUs(CrsfUsToRaw(us)), us));
}

// A frame written out by hand, so that encoder and decoder cannot share a mistake:
// all channels at 992 (binary 01111100000), CRC computed separately.
static void CrsfKnownFrame(void)
{
  const uint8_t wire[CrsfChannelsFrame] = {0xC8, 0x18, 0x16, 0xE0, 0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F,
                                           0x7C, 0xE0, 0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xAD};
  CrsfParser parser;
  CrsfParserInit(&parser);
  CrsfFrame frame = {0};
  int found = 0;
  for (int i = 0; i < CrsfChannelsFrame; ++i)
    found += CrsfParserFeed(&parser, wire[i], &frame);
  uint16_t raw[CrsfChannels];
  CHECK(found == 1);
  CHECK(CrsfDecodeChannels(&frame, raw));
  for (int i = 0; i < CrsfChannels; ++i)
    CHECK(raw[i] == 992);
}

static void CrsfRecoversFromDamage(void)
{
  uint16_t raw[CrsfChannels] = {992};
  uint8_t wire[CrsfChannelsFrame];
  CrsfEncodeChannels(raw, wire);
  for (int damaged = 0; damaged < CrsfChannelsFrame; ++damaged)
  {
    for (int bit = 0; bit < 8; ++bit)
    {
      CrsfParser parser;
      CrsfParserInit(&parser);
      CrsfFrame frame;
      int found = 0;
      for (int copy = 0; copy < 5; ++copy)
      {
        for (int i = 0; i < CrsfChannelsFrame; ++i)
        {
          uint8_t byte = wire[i];
          if (copy == 0 && i == damaged)
            byte ^= (uint8_t)(1u << bit);
          found += CrsfParserFeed(&parser, byte, &frame);
        }
      }
      // The damaged frame never counts and the undamaged ones are all found.
      CHECK(found == 4);
    }
  }
}

static void WaitsForRadio(void)
{
  Bench b = MakeBench(true);
  b.autopilotOn = true;
  Run(&b, 3000);
  CHECK(b.s.mode == ModeWaiting);
  CHECK(b.out.motorUs == SupervisorMotorOffUs);
}

static void PilotFlies(void)
{
  Bench b = MakeBench(false);
  Arm(&b);
  b.stickUs[0] = 1200, b.stickUs[1] = 1300, b.stickUs[3] = 1800;
  Run(&b, 100);
  CHECK(b.s.mode == ModePilot && b.out.lightPilot && !b.out.lightError);
  CHECK(NearUs(b.out.motorUs, 1700));
  CHECK(NearUs(b.out.servoUs[0], 1200));
  CHECK(NearUs(b.out.servoUs[1], 1300));
  CHECK(NearUs(b.out.servoUs[2], 1800));
}

static void ArmingNeedsLowThrottle(void)
{
  Bench b = MakeBench(false);
  b.radioOn = true;
  b.stickUs[2] = 1400;
  Run(&b, 500);
  b.stickUs[4] = High;
  Run(&b, 200);
  CHECK(!b.s.armed && b.out.motorUs == SupervisorMotorOffUs);
  b.stickUs[2] = Low; // lowering the throttle afterwards does not arm by itself
  Run(&b, 200);
  CHECK(!b.s.armed);
  b.stickUs[4] = Low;
  Run(&b, 100);
  b.stickUs[4] = High;
  Run(&b, 100);
  CHECK(b.s.armed);
  b.stickUs[2] = 1500;
  Run(&b, 100);
  b.stickUs[4] = Low;
  Run(&b, 40);
  CHECK(!b.s.armed && b.out.motorUs == SupervisorMotorOffUs);
}

static void RestartWithArmSwitchOnKeepsMotorOff(void)
{
  Bench b = MakeBench(false);
  b.radioOn = true;
  b.stickUs[4] = High;
  Run(&b, 1000);
  b.stickUs[2] = 1800;
  Run(&b, 1000);
  CHECK(!b.s.armed && b.out.motorUs == SupervisorMotorOffUs);
  CHECK(b.s.mode == ModePilot); // the surfaces still work
}

static void RadioLossWithoutAutopilot(void)
{
  Bench b = MakeBench(false);
  b.autopilotOn = true; // connected, but not allowed to steer
  Arm(&b);
  b.radioOn = false;
  Run(&b, 400);
  CHECK(b.s.mode == ModePilot); // short gaps are bridged
  Run(&b, 200);
  CHECK(b.s.mode == ModeFallback && b.out.lightError);
  CHECK(b.out.motorUs == SupervisorMotorOffUs);
  CHECK(b.out.servoUs[2] == 1511);
  b.radioOn = true;
  Run(&b, 150);
  CHECK(b.s.mode == ModeFallback); // a few frames are not a stable link
  Run(&b, 200);
  // Steering returns, but the motor waits until the pilot lowers the throttle once.
  CHECK(b.s.mode == ModePilot && b.s.armed);
  CHECK(b.out.servoUs[2] == 1500 && b.out.motorUs == SupervisorMotorOffUs);
  Run(&b, 5000);
  CHECK(b.out.motorUs == SupervisorMotorOffUs);
  b.stickUs[2] = Low;
  Run(&b, 40);
  b.stickUs[2] = 1700;
  Run(&b, 40);
  CHECK(NearUs(b.out.motorUs, 1700));
}

static void ShortRadioGapKeepsTheMotor(void)
{
  Bench b = MakeBench(false);
  Arm(&b);
  b.radioOn = false;
  Run(&b, 400);
  b.radioOn = true;
  Run(&b, 100);
  CHECK(b.s.mode == ModePilot && NearUs(b.out.motorUs, 1700));
}

static void ReceiverThatRepeatsStaleChannels(void)
{
  Bench b = MakeBench(false);
  Arm(&b);
  CrsfFrame frame = QualityFrame(0);
  for (int i = 0; i < 6; ++i)
  { // channels keep coming, but link quality is zero
    SupervisorRadioFrame(&b.s, &frame, b.now);
    Run(&b, 100);
  }
  CHECK(b.s.mode == ModeFallback);
  Run(&b, 5000); // the reports stop too: still no proof of a working link
  CHECK(b.s.mode == ModeFallback);
  frame = QualityFrame(90);
  SupervisorRadioFrame(&b.s, &frame, b.now);
  Run(&b, 400);
  CHECK(b.s.mode == ModePilot);
}

static void LostStatisticsDoNotBlockPilot(void)
{
  Bench b = MakeBench(false);
  Arm(&b); // without any report
  const CrsfFrame frame = QualityFrame(90);
  SupervisorRadioFrame(&b.s, &frame, b.now);
  Run(&b, 5000);
  CHECK(b.s.mode == ModePilot && NearUs(b.out.motorUs, 1700));
}

static void AutopilotNeedsASwitchMovement(void)
{
  Bench b = MakeBench(true);
  b.stickUs[5] = High; // already on at power-up
  b.autopilotOn = true;
  Arm(&b);
  Run(&b, 500);
  CHECK(b.s.mode == ModePilot);
  b.stickUs[5] = Low;
  Run(&b, 100);
  b.stickUs[5] = High;
  Run(&b, 100);
  CHECK(b.s.mode == ModeAutopilot && !b.out.lightPilot && !b.out.lightError);
  CHECK(NearUs(b.out.motorUs, 1600) && NearUs(b.out.servoUs[4], 1600));
  b.stickUs[5] = Low;
  Run(&b, 40);
  CHECK(b.s.mode == ModePilot);
}

static void AutopilotNotAllowedOrNotReady(void)
{
  Bench b = MakeBench(false);
  b.autopilotOn = true;
  Arm(&b);
  b.stickUs[5] = High;
  Run(&b, 500);
  CHECK(b.s.mode == ModePilot);

  b = MakeBench(true);
  b.autopilotOn = true;
  b.autopilotReady = false;
  Arm(&b);
  b.stickUs[5] = High;
  Run(&b, 500);
  CHECK(b.s.mode == ModePilot);
  b.autopilotReady = true; // becoming ready later does not take control either
  Run(&b, 500);
  CHECK(b.s.mode == ModePilot);
}

static Bench FlyingOnAutopilot(void)
{
  Bench b = MakeBench(true);
  b.autopilotOn = true;
  Arm(&b);
  b.stickUs[5] = High;
  Run(&b, 200);
  CHECK(b.s.mode == ModeAutopilot);
  return b;
}

static void ArmingWaitsUntilThePilotFlies(void)
{
  Bench b = FlyingOnAutopilot();
  b.stickUs[2] = b.stickUs[4] = Low;
  Run(&b, 100);
  CHECK(!b.s.armed && b.out.motorUs == SupervisorMotorOffUs);
  b.stickUs[4] = High;
  Run(&b, 200);
  CHECK(b.s.mode == ModeAutopilot && b.out.motorUs == SupervisorMotorOffUs);
  b.stickUs[5] = Low;
  Run(&b, 100);
  CHECK(b.s.mode == ModePilot && b.s.armed);
}

static void NotReadyReportCountsAtOnce(void)
{
  Bench b = FlyingOnAutopilot();
  b.autopilotReady = false;
  Run(&b, 5);
  CHECK(b.s.mode == ModeFallback);
}

static void AutopilotStops(void)
{
  // Silent, frozen on its last frame, or reporting a problem: all count as stopped.
  for (int kind = 0; kind < 3; ++kind)
  {
    Bench b = FlyingOnAutopilot();
    if (kind == 0)
      b.autopilotOn = false;
    if (kind == 1)
      b.autopilotFrozen = true;
    if (kind == 2)
      b.autopilotReady = false;
    Run(&b, 150);
    CHECK(b.s.mode == ModeFallback && b.out.motorUs == SupervisorMotorOffUs);
    b.autopilotOn = b.autopilotReady = true;
    b.autopilotFrozen = false;
    Run(&b, 1000);
    CHECK(b.s.mode == ModeFallback); // a restarted flight computer stays out
    if (kind == 0)
      b.stickUs[0] = 1700; // the pilot takes over with a stick
    else
      b.stickUs[5] = Low; // or with the switch
    Run(&b, 40);
    CHECK(b.s.mode == ModePilot);
    Run(&b, 500);
    CHECK(b.s.mode == ModePilot && b.out.motorUs == SupervisorMotorOffUs);
    b.stickUs[2] = Low;
    Run(&b, 40);
    b.stickUs[2] = 1700;
    Run(&b, 40);
    CHECK(NearUs(b.out.motorUs, 1700));
  }
}

static void AutopilotFliesHomeAfterRadioLoss(void)
{
  Bench b = MakeBench(true);
  b.autopilotOn = true;
  Arm(&b);
  b.radioOn = false;
  Run(&b, 600);
  CHECK(b.s.mode == ModeAutopilot && NearUs(b.out.motorUs, 1600));
  b.radioOn = true;
  Run(&b, 400);
  // The glider may have landed meanwhile, so the motor waits for a lowered throttle.
  CHECK(b.s.mode == ModePilot && b.out.motorUs == SupervisorMotorOffUs);
  b.stickUs[2] = Low;
  Run(&b, 40);
  b.stickUs[2] = 1700;
  Run(&b, 40);
  CHECK(NearUs(b.out.motorUs, 1700));

  b.radioOn = false;
  Run(&b, 600);
  b.autopilotOn = false;
  Run(&b, 200);
  CHECK(b.s.mode == ModeFallback && b.out.motorUs == SupervisorMotorOffUs);
}

static void LowSupplyOnlyWarns(void)
{
  Bench b = MakeBench(false);
  Arm(&b);
  b.supplyMv = 4200;
  Run(&b, 50);
  CHECK(!b.s.lowSupply); // a short dip is normal when servos start
  Run(&b, 100);
  CHECK(b.s.lowSupply && b.s.mode == ModePilot);
  Run(&b, 20000); // this board cannot see the battery, so it must not stop the motor
  CHECK(!b.s.batteryEmpty && NearUs(b.out.motorUs, 1700));
}

static void HeldThrottleOnAnEmptyBattery(void)
{
  Bench b = CellBench(false, 3400, 200);
  Throttle(&b, High, 2800);
  CHECK(!MotorOff(&b));
  CHECK((StatusBits(&b) & 32) == 0);
  Run(&b, 400);
  CHECK(MotorOff(&b) && b.s.armed && b.s.mode == ModePilot);
  CHECK((StatusBits(&b) & 32) != 0); // tells the autopilot that it has no motor
  // The voltage rises without a load, but a held stick must not start the motor again and again.
  for (int i = 0; i < 600; ++i)
  {
    Run(&b, 100);
    CHECK(MotorOff(&b));
  }
  b.stickUs[0] = 1200, b.stickUs[1] = 1700, b.stickUs[3] = 1300;
  Run(&b, 40);
  CHECK(NearUs(b.out.servoUs[0], 1200) && NearUs(b.out.servoUs[1], 1700) && NearUs(b.out.servoUs[2], 1300));
  // Lowering the throttle gives a last bit of power, for as long as the first time.
  Throttle(&b, Low, 100);
  CHECK((StatusBits(&b) & 32) == 0);
  Throttle(&b, High, 2800);
  CHECK(!MotorOff(&b));
  Run(&b, 400);
  CHECK(MotorOff(&b));
}

static void ShortDipsKeepTheMotor(void)
{
  Bench b = CellBench(false, 3450, 200); // 3250 mV at full throttle, 3438 at a quarter
  for (int i = 0; i < 30; ++i)
  {
    Throttle(&b, High, 2000);
    CHECK(!MotorOff(&b));
    Throttle(&b, 1250, 2500);
    CHECK(!MotorOff(&b));
  }
  // All servos at once can pull the cell far down for a moment.
  for (int i = 0; i < 30; ++i)
  {
    b.cellMv = 2800;
    Run(&b, 300);
    CHECK(!MotorOff(&b));
    b.cellMv = 3450;
    Run(&b, 2500);
    CHECK(!MotorOff(&b));
  }
}

static void ColdCellStillFliesWithLessPower(void)
{
  Bench b = CellBench(false, 3700, 500); // enough energy, but it cannot deliver full power
  Throttle(&b, High, 3300);
  CHECK(MotorOff(&b));
  Throttle(&b, Low, 100);
  Throttle(&b, 1600, 60000);
  CHECK(NearUs(b.out.motorUs, 1600) && !b.s.batteryEmpty);

  // A cell that collapses must not take the servos with it.
  b = CellBench(false, 3700, 900);
  Throttle(&b, High, 300);
  CHECK(!MotorOff(&b));
  Run(&b, 400);
  CHECK(MotorOff(&b));
}

static void RepeatedLoadOnAnEmptyBattery(void)
{
  // The voltage recovers in every rest, but without the motor that does not count.
  Bench b = CellBench(false, 3400, 200);
  int bursts = 0;
  do
  {
    Throttle(&b, Low, 5000);
    Throttle(&b, High, 900);
    ++bursts;
  } while (bursts < 20 && !MotorOff(&b));
  CHECK(bursts == 4);
}

static void EmptyAtRestGivesNoMotor(void)
{
  Bench b = CellBench(false, 3250, 200);
  Throttle(&b, Low, 3300);
  CHECK(b.s.batteryEmpty);
  Throttle(&b, High, 1000);
  CHECK(MotorOff(&b) && b.s.mode == ModePilot);
  Throttle(&b, Low, 1000);
  Throttle(&b, High, 1000);
  CHECK(MotorOff(&b));
}

static void FailedMeasurementKeepsTheMotor(void)
{
  Bench b = CellBench(false, 0, 0);
  b.supplyMv = 0;
  Run(&b, 60000);
  CHECK(!MotorOff(&b) && b.out.lightError == (b.now / 100 % 2 == 0));
}

static void EmptyBatteryOnAutopilot(void)
{
  Bench b = CellBench(true, 3600, 200);
  b.autopilotOn = true;
  Run(&b, 500);
  b.stickUs[5] = High;
  Throttle(&b, Low, 200); // while the autopilot flies the pilot's throttle often lies low
  CHECK(b.s.mode == ModeAutopilot && NearUs(b.out.motorUs, 1600));
  b.cellMv = 3350;
  Run(&b, 3300);
  CHECK(MotorOff(&b) && b.s.mode == ModeAutopilot);
  CHECK(NearUs(b.out.servoUs[0], 1600));
  CHECK((StatusBits(&b) & 32) != 0);
  Run(&b, 60000);
  CHECK(MotorOff(&b));
  b.stickUs[2] = 1700; // the pilot takes over with the throttle up
  b.stickUs[5] = Low;
  Run(&b, 5000);
  CHECK(b.s.mode == ModePilot && MotorOff(&b));
  Throttle(&b, Low, 100);
  Throttle(&b, 1500, 100);
  CHECK(NearUs(b.out.motorUs, 1500));
}

static void EmptyBatteryAndLostRadio(void)
{
  Bench b = CellBench(false, 3400, 200);
  Throttle(&b, High, 3300);
  CHECK(MotorOff(&b));
  b.radioOn = false;
  Run(&b, 1000);
  CHECK(b.s.mode == ModeFallback);
  b.radioOn = true;
  Run(&b, 5000);
  CHECK(b.s.mode == ModePilot && MotorOff(&b)); // both locks wait for the throttle
  Throttle(&b, Low, 100);
  Throttle(&b, 1300, 100);
  CHECK(NearUs(b.out.motorUs, 1300));
}

static void SurvivesTimerWrap(void)
{
  Bench b = BenchAt(false, UINT32_MAX - 900);
  b.s.config.motorLowMv = 3300; // must not take the wrap for a long time
  b.s.config.motorLowMs = 3000;
  Arm(&b);
  Run(&b, 1000);
  CHECK(b.now < 5000 && b.s.mode == ModePilot && b.s.armed);
  b.radioOn = false;
  Run(&b, 600);
  CHECK(b.s.mode == ModeFallback);
}

static void StatusFrameReportsState(void)
{
  Bench b = MakeBench(true);
  Arm(&b);
  uint8_t wire[CrsfChannelsFrame];
  uint16_t raw[CrsfChannels], first = 0;
  for (int i = 0; i < 2; ++i)
  {
    SupervisorStatusFrame(&b.s, wire);
    CrsfParser parser;
    CrsfParserInit(&parser);
    CrsfFrame frame = {0};
    for (int k = 0; k < CrsfChannelsFrame; ++k)
      CrsfParserFeed(&parser, wire[k], &frame);
    CHECK(CrsfDecodeChannels(&frame, raw));
    CHECK(raw[14] == (ModePilot | 4 | 8));
    if (i == 0)
      first = raw[15];
  }
  CHECK(raw[15] == first + 1);
}

// Random switching, noise and failures. Whatever happens, these rules must hold.
static void RandomEventsNeverBreakTheRules(void)
{
  uint32_t random = 12345;
  for (int flight = 0; flight < 200; ++flight)
  {
    Bench b = MakeBench(flight % 2 == 0);
    const bool cell = flight % 4 < 2;
    if (cell)
    {
      SupervisorConfig config = SupervisorOneCellConfig();
      config.autopilotAllowed = b.s.config.autopilotAllowed;
      SupervisorInit(&b.s, &config, b.now);
      b.supplyMv = 4000;
    }
    uint32_t low = 0;    // how long the cell has been too low without a break
    bool lowered = true; // the pilot lowered the throttle since the last fallback
    for (int i = 0; i < 400; ++i)
    {
      random = random * 1664525u + 1013904223u;
      const uint32_t r = random >> 8;
      switch (r % 9)
      {
      case 0:
        b.radioOn = !b.radioOn;
        break;
      case 1:
        b.autopilotOn = !b.autopilotOn;
        break;
      case 2:
        b.autopilotFrozen = !b.autopilotFrozen;
        break;
      case 3:
        b.autopilotReady = !b.autopilotReady;
        break;
      case 4:
        b.stickUs[4] = b.stickUs[4] == Low ? High : Low;
        break;
      case 5:
        b.stickUs[5] = b.stickUs[5] == Low ? High : Low;
        break;
      case 6:
        b.stickUs[2] = b.stickUs[2] == Low ? 1700 : Low;
        break;
      case 7:
        b.stickUs[r / 9 % 4] = (uint16_t)(988 + r / 36 % 1024);
        break;
      default:
        b.supplyMv = (uint16_t)(cell ? 2700 + r % 1500 : r % 6000);
        break;
      }
      const uint32_t ms = 10 + r / 9 % 300;
      Run(&b, ms);
      low = cell && b.supplyMv < 3300 ? low + ms : 0;
      const bool motor = b.out.motorUs != SupervisorMotorOffUs;
      if (b.s.mode == ModeFallback)
        lowered = false;
      else if (b.stickUs[2] <= 1051)
        lowered = true;
      CHECK(!motor || lowered);
      CHECK(!motor || low <= 3000);
      const bool flown = b.s.mode == ModePilot || b.s.mode == ModeAutopilot;
      CHECK(!motor || (b.s.armed && flown));
      CHECK(b.s.config.autopilotAllowed || b.s.mode != ModeAutopilot);
      CHECK(b.s.mode != ModePilot || b.s.radio.up);
      CHECK(b.s.mode != ModeAutopilot || b.s.autopilot.up);
      CHECK(b.out.motorUs >= 1000 && b.out.motorUs <= 2000);
      for (int k = 0; k < SupervisorServos; ++k)
      {
        CHECK(b.out.servoUs[k] >= 988 && b.out.servoUs[k] <= 2012);
      }
    }
    // The pilot can always get control back: radio on, both switches off.
    b.radioOn = true;
    b.stickUs[4] = b.stickUs[5] = Low;
    Run(&b, 1500);
    CHECK(b.s.mode == ModePilot);
  }
}

int main(void)
{
  CrsfRoundTrip();
  CrsfKnownFrame();
  CrsfRecoversFromDamage();
  WaitsForRadio();
  PilotFlies();
  ArmingNeedsLowThrottle();
  RestartWithArmSwitchOnKeepsMotorOff();
  RadioLossWithoutAutopilot();
  ShortRadioGapKeepsTheMotor();
  ReceiverThatRepeatsStaleChannels();
  LostStatisticsDoNotBlockPilot();
  AutopilotNeedsASwitchMovement();
  AutopilotNotAllowedOrNotReady();
  ArmingWaitsUntilThePilotFlies();
  NotReadyReportCountsAtOnce();
  AutopilotStops();
  AutopilotFliesHomeAfterRadioLoss();
  LowSupplyOnlyWarns();
  HeldThrottleOnAnEmptyBattery();
  ShortDipsKeepTheMotor();
  ColdCellStillFliesWithLessPower();
  RepeatedLoadOnAnEmptyBattery();
  EmptyAtRestGivesNoMotor();
  FailedMeasurementKeepsTheMotor();
  EmptyBatteryOnAutopilot();
  EmptyBatteryAndLostRadio();
  SurvivesTimerWrap();
  StatusFrameReportsState();
  RandomEventsNeverBreakTheRules();
  printf("%d failures\n", g_failures);
  return g_failures != 0;
}
