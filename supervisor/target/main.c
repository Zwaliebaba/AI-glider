// Main loop of the supervisor: reads both serial links, decides, drives the outputs.
#include "hardware.h"
#include "supervisor/telemetry.h"

enum
{
  UpdateMs = 5,
  StatusMs = 20,
  ConsoleMs = 200
};

static void ConsoleNumber(const char* _label, uint32_t _value)
{
  char text[11];
  char* p = text + sizeof text - 1;
  *p = '\0';
  do
  {
    *--p = (char)('0' + _value % 10);
    _value /= 10;
  } while (_value);
  ConsoleWrite(_label);
  ConsoleWrite(p);
}

static void ConsoleStatus(const Supervisor* _s, const SupervisorOutput* _out, uint16_t _supplyMv)
{
  ConsoleWrite(SupervisorModeName(_s->mode));
  ConsoleWrite(_s->armed ? " armed" : " disarmed");
  if (_s->motorLocked)
    ConsoleWrite(" motor-locked");
  if (_s->batteryEmpty)
    ConsoleWrite(" battery-empty");
  ConsoleWrite(_s->radio.up ? " radio" : " no-radio");
  ConsoleWrite(_s->autopilot.up ? " autopilot" : " no-autopilot");
  ConsoleNumber(" supply ", _supplyMv);
  ConsoleNumber(" motor ", _out->motorUs);
  for (int i = 0; i < SupervisorServos; ++i)
    ConsoleNumber(i ? "," : " servos ", _out->servoUs[i]);
  ConsoleWrite("\r\n");
}

int main(void)
{
  HardwareInit();
  ConsoleWrite(HardwareRestartedByWatchdog() ? "supervisor: restarted by the watchdog\r\n" : "supervisor: started\r\n");
#ifdef SUPERVISOR_ONE_CELL
  const SupervisorConfig config = SupervisorOneCellConfig();
  ConsoleWrite("supervisor: for one lithium cell\r\n");
#else
  const SupervisorConfig config = SupervisorDefaultConfig();
  ConsoleWrite("supervisor: for a 5 V supply, does not stop the motor on an empty battery\r\n");
#endif

  static Supervisor g_supervisor;
  static CrsfParser g_parser[PortCount];
  static Telemetry g_telemetry;
  uint32_t now = HardwareMillis();
  SupervisorInit(&g_supervisor, &config, now);
  TelemetryInit(&g_telemetry, now);
  for (int i = 0; i < PortCount; ++i)
    CrsfParserInit(&g_parser[i]);

  uint32_t lastUpdate = now, lastStatus = now, lastConsole = now;
  for (;;)
  {
    now = HardwareMillis();
    uint8_t byte;
    CrsfFrame frame;
    if (SerialRead(PortRadio, &byte) && CrsfParserFeed(&g_parser[PortRadio], byte, &frame))
    {
      SupervisorRadioFrame(&g_supervisor, &frame, now);
    }
    if (SerialRead(PortAutopilot, &byte) && CrsfParserFeed(&g_parser[PortAutopilot], byte, &frame))
    {
      SupervisorAutopilotFrame(&g_supervisor, &frame, now);
      TelemetryAutopilotFrame(&g_telemetry, &frame, now);
    }
    ConsolePoll();

    if (now - lastUpdate < UpdateMs)
      continue;
    lastUpdate = now;
    const uint16_t supplyMv = SupplyMillivolts();
    const SupervisorOutput out = SupervisorUpdate(&g_supervisor, supplyMv, now);
    OutputsWrite(&out);
    HardwareFeedWatchdog(); // only here, so any hang above restarts the processor

    if (now - lastStatus >= StatusMs)
    {
      lastStatus = now;
      uint8_t wire[CrsfChannelsFrame];
      SupervisorStatusFrame(&g_supervisor, wire);
      SerialWrite(PortAutopilot, wire, sizeof wire);
    }
    // After the outputs and the watchdog. Writing never waits: what does not fit is lost.
    uint8_t telemetry[CrsfMaxFrame];
    const size_t size = TelemetryNextFrame(&g_telemetry, &g_supervisor, now, telemetry);
    if (size > 0)
      SerialWrite(PortRadio, telemetry, size);
    if (now - lastConsole >= ConsoleMs)
    {
      lastConsole = now;
      ConsoleStatus(&g_supervisor, &out, supplyMv);
    }
  }
}
