// Decides who controls the glider: the pilot, the flight computer, or nobody.
//
// Pure logic without hardware access. Times are in milliseconds from any
// free-running 32-bit counter; the counter may wrap around.
#ifndef SUPERVISOR_SUPERVISOR_H
#define SUPERVISOR_SUPERVISOR_H

#include <stdbool.h>
#include <stdint.h>

#include "supervisor/crsf.h"

enum
{
  SupervisorServos = 5,
  SupervisorMotorOffUs = 1000,
  SupervisorMotorFullUs = 2000
};

typedef enum
{
  ModeWaiting,   // no radio contact since power-up
  ModePilot,     // the pilot flies
  ModeAutopilot, // the flight computer flies
  ModeFallback   // nobody flies: motor off, surfaces in a fixed gentle turn
} SupervisorMode;

typedef struct
{
  bool autopilotAllowed; // false until the flight computer may steer (stage 9)
  uint32_t radioTimeoutMs;
  uint32_t autopilotTimeoutMs;
  uint32_t confirmMs;   // uninterrupted frames needed before a link counts as up
  uint16_t lowSupplyMv; // below this the red light blinks

  // Stops the motor before the battery is empty, so that the servos keep their power. Only for a board
  // that hangs directly on the battery; 0 switches this off.
  uint16_t motorLowMv;
  uint16_t motorCriticalMv;               // below this the time counts six times as fast
  uint32_t motorLowMs;                    // how long the supply may stay below motorLowMv
  uint8_t servoChannel[SupervisorServos]; // radio channel index, from 0, per servo
  uint16_t fallbackUs[SupervisorServos];
} SupervisorConfig;

typedef struct
{
  bool up;
  bool seen;
  uint32_t lastMs;
  uint32_t sinceMs; // start of the current uninterrupted run
} LinkMonitor;

typedef struct
{
  uint16_t motorUs;
  uint16_t servoUs[SupervisorServos];
  bool lightOk, lightPilot, lightError;
} SupervisorOutput;

typedef struct
{
  SupervisorConfig config;
  SupervisorMode mode;
  bool armed;
  bool motorLocked;       // since a fallback, until the pilot lowers the throttle
  bool flownWithoutPilot; // the radio was lost while the autopilot flew
  bool batteryEmpty;      // motor off, until the pilot lowers the throttle and the voltage has recovered
  bool motorRuns;
  uint32_t batteryLowMs; // time with too low a voltage, less the time the motor ran with enough
  uint32_t batteryMs;    // when that was last counted

  LinkMonitor radio;
  uint16_t pilotRaw[CrsfChannels];
  bool qualityZero; // the receiver reports that the radio link is gone
  bool armSwitch, modeSwitch;
  bool armPrimed; // arm switch seen off since the last disarm

  LinkMonitor autopilot;
  uint16_t autopilotRaw[CrsfChannels];

  uint16_t fallbackStickRaw[4]; // stick positions to detect that the pilot takes over
  bool fallbackStickValid;

  bool lowSupply;
  uint32_t supplyGoodMs;
  uint16_t statusCounter;
} Supervisor;

// Board 1, where the motor controller makes 5 V and watches the battery itself.
SupervisorConfig SupervisorDefaultConfig(void);
// Board 2 and the small board, which hang directly on one lithium cell.
SupervisorConfig SupervisorOneCellConfig(void);
void SupervisorInit(Supervisor* _s, const SupervisorConfig* _config, uint32_t _nowMs);

void SupervisorRadioFrame(Supervisor* _s, const CrsfFrame* _frame, uint32_t _nowMs);
void SupervisorAutopilotFrame(Supervisor* _s, const CrsfFrame* _frame, uint32_t _nowMs);

// Call at a fixed rate, at least 50 times per second.
SupervisorOutput SupervisorUpdate(Supervisor* _s, uint16_t _supplyMv, uint32_t _nowMs);

// Builds the frame for the flight computer: pilot channels 1 to 14, then status and counter.
void SupervisorStatusFrame(Supervisor* _s, uint8_t _out[CrsfChannelsFrame]);

const char* SupervisorModeName(SupervisorMode _mode);

#endif
