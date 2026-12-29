// Everything on board 1 that the supervisor software touches.
#ifndef SUPERVISOR_HARDWARE_H
#define SUPERVISOR_HARDWARE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "supervisor/supervisor.h"

typedef enum
{
  PORT_RADIO,
  PORT_AUTOPILOT,
  PORT_COUNT
} SerialPort;

void hardware_init(void);
uint32_t hardware_millis(void);
void hardware_feed_watchdog(void);
bool hardware_restarted_by_watchdog(void);

bool serial_read(SerialPort port, uint8_t* byte);
void serial_write(SerialPort port, const uint8_t* data, size_t size); // drops what does not fit
void console_write(const char* text);                                 // drops what does not fit
void console_poll(void);

void outputs_write(const SupervisorOutput* out);
uint16_t supply_millivolts(void);

void tick_interrupt(void);
void usart1_interrupt(void);
void usart2_interrupt(void);

#endif
