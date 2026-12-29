// Vector table and start-up code for the STM32G0B1.
#include <stdint.h>

#include "hardware.h"

extern uint32_t g_stackTop, g_dataStart, g_dataEnd, g_dataLoad, g_bssStart, g_bssEnd;

int main(void);
void ResetHandler(void);
static void Unexpected(void);

typedef union
{
  uint32_t* stack;
  void (*handler)(void);
} Vector;

__attribute__((section(".vectors"), used)) static const Vector VECTORS[16 + 31] = {
  [0] = {.stack = &g_stackTop},
  [1] = {.handler = ResetHandler},
  [2] = {.handler = Unexpected},  // non-maskable interrupt
  [3] = {.handler = Unexpected},  // hard fault
  [11] = {.handler = Unexpected}, // supervisor call
  [14] = {.handler = Unexpected},
  [15] = {.handler = TickInterrupt},
  [16 + 27] = {.handler = Usart1Interrupt},
  [16 + 28] = {.handler = Usart2Interrupt},
};

// Stops here on purpose: the watchdog restarts the processor within about 0.1 seconds.
static void Unexpected(void)
{
  for (;;)
  {
  }
}

void ResetHandler(void)
{
  const uint32_t* from = &g_dataLoad;
  for (uint32_t* to = &g_dataStart; to < &g_dataEnd;)
    *to++ = *from++;
  for (uint32_t* to = &g_bssStart; to < &g_bssEnd;)
    *to++ = 0;
  main();
  Unexpected();
}
