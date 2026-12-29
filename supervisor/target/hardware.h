// Everything on board 1 that the supervisor software touches.
#ifndef SUPERVISOR_HARDWARE_H
#define SUPERVISOR_HARDWARE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "supervisor/supervisor.h"

typedef enum
{
  PortRadio,
  PortAutopilot,
  PortCount
} SerialPort;

void HardwareInit(void);
uint32_t HardwareMillis(void);
void HardwareFeedWatchdog(void);
bool HardwareRestartedByWatchdog(void);

bool SerialRead(SerialPort _port, uint8_t* _byte);
void SerialWrite(SerialPort _port, const uint8_t* _data, size_t _size); // drops what does not fit
void ConsoleWrite(const char* _text);                                   // drops what does not fit
void ConsolePoll(void);

void OutputsWrite(const SupervisorOutput* _out);
uint16_t SupplyMillivolts(void);

void TickInterrupt(void);
void Usart1Interrupt(void);
void Usart2Interrupt(void);

#endif
