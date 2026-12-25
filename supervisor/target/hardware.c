#include "hardware.h"

#include "registers.h"

enum { CORE_MHZ = 64, CORE_HZ = CORE_MHZ * 1000000, CONSOLE_BAUD = 115200, SERVO_PERIOD_US = 20000 };
enum { USART1_IRQ = 27, USART2_IRQ = 28 };
enum { BUFFER = 256 };  // a power of two

// One side writes head, the other writes tail, so no locking is needed.
typedef struct {
    volatile uint32_t head, tail;
    uint8_t data[BUFFER];
} Queue;

static bool queue_put(Queue *q, uint8_t byte) {
    if (q->head - q->tail >= BUFFER) return false;
    q->data[q->head % BUFFER] = byte;
    __asm volatile("" ::: "memory");
    ++q->head;
    return true;
}

static bool queue_get(Queue *q, uint8_t *byte) {
    if (q->head == q->tail) return false;
    *byte = q->data[q->tail % BUFFER];
    __asm volatile("" ::: "memory");
    ++q->tail;
    return true;
}

static Queue received[PORT_COUNT], sending[PORT_COUNT], console;
static UsartRegisters *const usart[PORT_COUNT] = {USART1, USART2};
static volatile uint32_t milliseconds;
static bool watchdog_restart;

enum { USART_RXNE = 1u << 5, USART_TXE = 1u << 7, USART_ERRORS = 0xFu };

void tick_interrupt(void) { ++milliseconds; }

static void usart_interrupt(SerialPort port) {
    UsartRegisters *u = usart[port];
    const uint32_t status = u->ISR;
    if (status & USART_RXNE) queue_put(&received[port], (uint8_t)u->RDR);
    if (status & USART_ERRORS) u->ICR = USART_ERRORS;
    if ((u->CR1 & USART_TXE) && (status & USART_TXE)) {
        uint8_t byte;
        if (queue_get(&sending[port], &byte)) u->TDR = byte;
        else u->CR1 &= ~(uint32_t)USART_TXE;
    }
}
void usart1_interrupt(void) { usart_interrupt(PORT_RADIO); }
void usart2_interrupt(void) { usart_interrupt(PORT_AUTOPILOT); }

bool serial_read(SerialPort port, uint8_t *byte) { return queue_get(&received[port], byte); }

void serial_write(SerialPort port, const uint8_t *data, size_t size) {
    for (size_t i = 0; i < size; ++i) queue_put(&sending[port], data[i]);
    // The interrupt also changes CR1, so keep it out for a moment.
    __asm volatile("cpsid i" ::: "memory");
    usart[port]->CR1 |= USART_TXE;
    __asm volatile("cpsie i" ::: "memory");
}

void console_write(const char *text) {
    while (*text) queue_put(&console, (uint8_t)*text++);
}

void console_poll(void) {
    uint8_t byte;
    if ((USART4->ISR & USART_TXE) && queue_get(&console, &byte)) USART4->TDR = byte;
}

uint32_t hardware_millis(void) { return milliseconds; }
void hardware_feed_watchdog(void) { IWDG->KR = 0xAAAA; }
bool hardware_restarted_by_watchdog(void) { return watchdog_restart; }

static void clock_init(void) {
    FLASH_ACR = (FLASH_ACR & ~7u) | 2u | 1u << 8 | 1u << 9;  // two wait states, prefetch, cache
    while ((FLASH_ACR & 7u) != 2u) {
    }
    // The internal 16 MHz oscillator times 8, divided by 2: 64 MHz.
    RCC->PLLCFGR = 2u | 8u << 8 | 1u << 28 | 1u << 29;
    RCC->CR |= 1u << 24;
    while (!(RCC->CR & 1u << 25)) {
    }
    RCC->CFGR = (RCC->CFGR & ~7u) | 2u;
    while ((RCC->CFGR >> 3 & 7u) != 2u) {
    }
}

static void watchdog_init(void) {
    watchdog_restart = (RCC->CSR & 1u << 29) != 0;
    RCC->CSR |= 1u << 23;  // clear the restart cause
    // The watchdog keeps running while a debugger halts the processor. The timers do too, so
    // stopping the watchdog would repeat the last motor pulse for as long as the halt lasts.
    IWDG->KR = 0xCCCC;
    IWDG->KR = 0x5555;
    IWDG->PR = 2;     // 32 kHz / 16
    IWDG->RLR = 200;  // 0.1 seconds
    while (IWDG->SR) {
    }
    hardware_feed_watchdog();
}

static void pin_alternate(GpioRegisters *port, unsigned pin, unsigned function) {
    port->AFR[pin / 8] = (port->AFR[pin / 8] & ~(0xFu << pin % 8 * 4)) | function << pin % 8 * 4;
    port->MODER = (port->MODER & ~(3u << pin * 2)) | 2u << pin * 2;
}

static void pin_output(GpioRegisters *port, unsigned pin) {
    port->MODER = (port->MODER & ~(3u << pin * 2)) | 1u << pin * 2;
}

static void pin_pull_up(GpioRegisters *port, unsigned pin) {
    port->PUPDR = (port->PUPDR & ~(3u << pin * 2)) | 1u << pin * 2;
}

static void usart_init(UsartRegisters *u, uint32_t baud, uint32_t interrupts) {
    u->BRR = (CORE_HZ + baud / 2) / baud;
    u->CR1 = 1u << 3 | 1u << 2 | interrupts;  // transmit and receive
    u->CR1 |= 1u;
}

static void timer_init(TimerRegisters *t, unsigned channels) {
    t->PSC = CORE_MHZ - 1;  // counts microseconds
    t->ARR = SERVO_PERIOD_US - 1;
    for (unsigned c = 0; c < channels; ++c) {
        t->CCMR[c / 2] |= (6u << 4 | 1u << 3) << c % 2 * 8;  // PWM, changed only between pulses
        t->CCER |= 1u << c * 4;
    }
}

static void timer_start(TimerRegisters *t) {
    t->EGR = 1;
    t->CR1 = 1u << 7 | 1u;
}

enum { ADC_READY = 1u, ADC_CONVERTED = 1u << 2, ADC_CHANNEL_SET = 1u << 13 };
enum { SUPPLY_CHANNEL = 10, REFERENCE_CHANNEL = 13 };

static void adc_init(void) {
    ADC1->CFGR2 = 1u << 30;  // clocked at 32 MHz from the bus
    ADC_CCR |= 1u << 22;     // internal reference on
    ADC1->CR = 1u << 28;     // regulator on, needs 20 microseconds
    const uint32_t start = milliseconds;
    while (milliseconds - start < 2) {
    }
    ADC1->CR |= 1u << 31;
    while (ADC1->CR & 1u << 31) {
    }
    ADC1->CFGR1 = 1u << 12;  // keep the newest value
    ADC1->SMPR = 7;          // longest sampling time: the divider has a high resistance
    ADC1->ISR = ADC_READY;
    ADC1->CR |= 1u;
    while (!(ADC1->ISR & ADC_READY)) {
    }
}

// Gives up after a while: a failed supply measurement must not stop the pilot's control.
static bool adc_wait(uint32_t flag) {
    for (int i = 0; i < 1000; ++i) {
        if (ADC1->ISR & flag) return true;
    }
    return false;
}

static uint32_t adc_read(unsigned channel) {
    ADC1->ISR = ADC_CHANNEL_SET | ADC_CONVERTED;
    ADC1->CHSELR = 1u << channel;
    if (!adc_wait(ADC_CHANNEL_SET)) return 0;
    ADC1->CR |= 1u << 2;
    return adc_wait(ADC_CONVERTED) ? ADC1->DR : 0;
}

void hardware_init(void) {
    RCC->IOPENR |= 3u;
    RCC->APBENR1 |= 1u << 1 | 1u << 17 | 1u << 19;  // TIM3, USART2, USART4
    RCC->APBENR2 |= 1u | 1u << 11 | 1u << 14 | 1u << 20;  // SYSCFG, TIM1, USART1, ADC
    (void)RCC->APBENR2;
    watchdog_init();
    clock_init();
    // After a reset the unused USB-C function can load the motor pin with 5 kilohms. Release it.
    SYSCFG_CFGR1 |= 1u << 9;

    SYSTICK->LOAD = CORE_HZ / 1000 - 1;
    SYSTICK->VAL = 0;
    SYSTICK->CTRL = 7;

    // Set safe positions before the pins start sending pulses.
    timer_init(TIM3, 4);
    timer_init(TIM1, 2);
    TIM1->CCR[0] = SUPERVISOR_MOTOR_OFF_US;
    TIM1->CCR[1] = 1500;
    for (int i = 0; i < 4; ++i) TIM3->CCR[i] = 1500;
    TIM1->BDTR = 1u << 15;
    timer_start(TIM3);
    timer_start(TIM1);
    pin_alternate(GPIOA, 6, 1);  // S1
    pin_alternate(GPIOA, 7, 1);  // S2
    pin_alternate(GPIOB, 0, 1);  // S3
    pin_alternate(GPIOB, 1, 1);  // S4
    pin_alternate(GPIOB, 3, 1);  // S5
    pin_alternate(GPIOA, 8, 2);  // motor

    pin_output(GPIOB, 4);
    pin_output(GPIOB, 5);
    pin_output(GPIOB, 8);

    // A pull-up keeps an unplugged input quiet.
    pin_pull_up(GPIOB, 7);
    pin_pull_up(GPIOA, 3);
    pin_pull_up(GPIOA, 1);
    pin_alternate(GPIOB, 6, 0);
    pin_alternate(GPIOB, 7, 0);
    pin_alternate(GPIOA, 2, 1);
    pin_alternate(GPIOA, 3, 1);
    pin_alternate(GPIOA, 0, 4);
    pin_alternate(GPIOA, 1, 4);
    usart_init(USART1, CRSF_BAUD, USART_RXNE);
    usart_init(USART2, CRSF_BAUD, USART_RXNE);
    usart_init(USART4, CONSOLE_BAUD, 0);
    NVIC_ISER = 1u << USART1_IRQ | 1u << USART2_IRQ;

    adc_init();
}

static void light(unsigned pin, bool on) { GPIOB->BSRR = on ? 1u << pin : 1u << (pin + 16); }

void outputs_write(const SupervisorOutput *out) {
    TIM1->CCR[0] = out->motor_us;
    for (int i = 0; i < 4; ++i) TIM3->CCR[i] = out->servo_us[i];
    TIM1->CCR[1] = out->servo_us[4];
    light(4, out->light_ok);
    light(5, out->light_pilot);
    light(8, out->light_error);
}

uint16_t supply_millivolts(void) {
    // Compares with the internal reference, because the 3.3 V supply is no exact ruler.
    const uint32_t reference = adc_read(REFERENCE_CHANNEL);
    if (reference == 0) return 0;
    const uint32_t full_scale_mv = 3000u * VREFINT_CAL / reference;
    const uint32_t supply_mv = adc_read(SUPPLY_CHANNEL) * 2u * full_scale_mv / 4095u;  // 10k/10k divider
    return supply_mv < UINT16_MAX ? (uint16_t)supply_mv : UINT16_MAX;
}
