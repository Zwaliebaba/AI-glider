// Vector table and start-up code for the STM32G0B1.
#include <stdint.h>

#include "hardware.h"

extern uint32_t stack_top, data_start, data_end, data_load, bss_start, bss_end;

int main(void);
void reset_handler(void);
static void unexpected(void);

typedef union {
    uint32_t *stack;
    void (*handler)(void);
} Vector;

__attribute__((section(".vectors"), used)) static const Vector vectors[16 + 31] = {
    [0] = {.stack = &stack_top},
    [1] = {.handler = reset_handler},
    [2] = {.handler = unexpected},   // non-maskable interrupt
    [3] = {.handler = unexpected},   // hard fault
    [11] = {.handler = unexpected},  // supervisor call
    [14] = {.handler = unexpected},
    [15] = {.handler = tick_interrupt},
    [16 + 27] = {.handler = usart1_interrupt},
    [16 + 28] = {.handler = usart2_interrupt},
};

// Stops here on purpose: the watchdog restarts the processor within about 0.1 seconds.
static void unexpected(void) {
    for (;;) {
    }
}

void reset_handler(void) {
    const uint32_t *from = &data_load;
    for (uint32_t *to = &data_start; to < &data_end;) *to++ = *from++;
    for (uint32_t *to = &bss_start; to < &bss_end;) *to++ = 0;
    main();
    unexpected();
}
