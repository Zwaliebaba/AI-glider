#include "hardware.h"

#include "registers.h"

enum
{
  CoreMhz = 64,
  CoreHz = CoreMhz * 1000000,
  ConsoleBaud = 115200,
  ServoPeriodUs = 20000
};
enum
{
  UsarT1Irq = 27,
  UsarT2Irq = 28
};
enum
{
  Buffer = 256
}; // a power of two

// One side writes head, the other writes tail, so no locking is needed.
typedef struct
{
  volatile uint32_t head, tail;
  uint8_t data[Buffer];
} Queue;

static bool QueuePut(Queue* _q, uint8_t _byte)
{
  if (_q->head - _q->tail >= Buffer)
    return false;
  _q->data[_q->head % Buffer] = _byte;
  __asm volatile("" ::: "memory");
  ++_q->head;
  return true;
}

static bool QueueGet(Queue* _q, uint8_t* _byte)
{
  if (_q->head == _q->tail)
    return false;
  *_byte = _q->data[_q->tail % Buffer];
  __asm volatile("" ::: "memory");
  ++_q->tail;
  return true;
}

static Queue g_received[PortCount], g_sending[PortCount], g_console;
static UsartRegisters* const USART[PortCount] = {USART1, USART2};
static volatile uint32_t g_milliseconds;
static bool g_watchdogRestart;

enum
{
  UsartRxne = 1u << 5,
  UsartTxe = 1u << 7,
  UsartErrors = 0xFu
};

void TickInterrupt(void)
{
  ++g_milliseconds;
}

static void UsartInterrupt(SerialPort _port)
{
  UsartRegisters* u = USART[_port];
  const uint32_t status = u->ISR;
  if (status & UsartRxne)
    QueuePut(&g_received[_port], (uint8_t)u->RDR);
  if (status & UsartErrors)
    u->ICR = UsartErrors;
  if ((u->CR1 & UsartTxe) && (status & UsartTxe))
  {
    uint8_t byte;
    if (QueueGet(&g_sending[_port], &byte))
      u->TDR = byte;
    else
      u->CR1 &= ~(uint32_t)UsartTxe;
  }
}
void Usart1Interrupt(void)
{
  UsartInterrupt(PortRadio);
}
void Usart2Interrupt(void)
{
  UsartInterrupt(PortAutopilot);
}

bool SerialRead(SerialPort _port, uint8_t* _byte)
{
  return QueueGet(&g_received[_port], _byte);
}

void SerialWrite(SerialPort _port, const uint8_t* _data, size_t _size)
{
  for (size_t i = 0; i < _size; ++i)
    QueuePut(&g_sending[_port], _data[i]);
  // The interrupt also changes CR1, so keep it out for a moment.
  __asm volatile("cpsid i" ::: "memory");
  USART[_port]->CR1 |= UsartTxe;
  __asm volatile("cpsie i" ::: "memory");
}

void ConsoleWrite(const char* _text)
{
  while (*_text)
    QueuePut(&g_console, (uint8_t)*_text++);
}

void ConsolePoll(void)
{
  uint8_t byte;
  if ((USART4->ISR & UsartTxe) && QueueGet(&g_console, &byte))
    USART4->TDR = byte;
}

uint32_t HardwareMillis(void)
{
  return g_milliseconds;
}
void HardwareFeedWatchdog(void)
{
  IWDG->KR = 0xAAAA;
}
bool HardwareRestartedByWatchdog(void)
{
  return g_watchdogRestart;
}

static void ClockInit(void)
{
  FLASH_ACR = (FLASH_ACR & ~7u) | 2u | 1u << 8 | 1u << 9; // two wait states, prefetch, cache
  while ((FLASH_ACR & 7u) != 2u)
  {
  }
  // The internal 16 MHz oscillator times 8, divided by 2: 64 MHz.
  RCC->PLLCFGR = 2u | 8u << 8 | 1u << 28 | 1u << 29;
  RCC->CR |= 1u << 24;
  while (!(RCC->CR & 1u << 25))
  {
  }
  RCC->CFGR = (RCC->CFGR & ~7u) | 2u;
  while ((RCC->CFGR >> 3 & 7u) != 2u)
  {
  }
}

static void WatchdogInit(void)
{
  g_watchdogRestart = (RCC->CSR & 1u << 29) != 0;
  RCC->CSR |= 1u << 23; // clear the restart cause
  // The watchdog keeps running while a debugger halts the processor. The timers do too, so
  // stopping the watchdog would repeat the last motor pulse for as long as the halt lasts.
  IWDG->KR = 0xCCCC;
  IWDG->KR = 0x5555;
  IWDG->PR = 2;    // 32 kHz / 16
  IWDG->RLR = 200; // 0.1 seconds
  while (IWDG->SR)
  {
  }
  HardwareFeedWatchdog();
}

static void PinAlternate(GpioRegisters* _port, unsigned _pin, unsigned _function)
{
  _port->AFR[_pin / 8] = (_port->AFR[_pin / 8] & ~(0xFu << _pin % 8 * 4)) | _function << _pin % 8 * 4;
  _port->MODER = (_port->MODER & ~(3u << _pin * 2)) | 2u << _pin * 2;
}

static void PinOutput(GpioRegisters* _port, unsigned _pin)
{
  _port->MODER = (_port->MODER & ~(3u << _pin * 2)) | 1u << _pin * 2;
}

static void PinPullUp(GpioRegisters* _port, unsigned _pin)
{
  _port->PUPDR = (_port->PUPDR & ~(3u << _pin * 2)) | 1u << _pin * 2;
}

static void UsartInit(UsartRegisters* _u, uint32_t _baud, uint32_t _interrupts)
{
  _u->BRR = (CoreHz + _baud / 2) / _baud;
  _u->CR1 = 1u << 3 | 1u << 2 | _interrupts; // transmit and receive
  _u->CR1 |= 1u;
}

static void TimerInit(TimerRegisters* _t, unsigned _channels)
{
  _t->PSC = CoreMhz - 1; // counts microseconds
  _t->ARR = ServoPeriodUs - 1;
  for (unsigned c = 0; c < _channels; ++c)
  {
    _t->CCMR[c / 2] |= (6u << 4 | 1u << 3) << c % 2 * 8; // PWM, changed only between pulses
    _t->CCER |= 1u << c * 4;
  }
}

static void TimerStart(TimerRegisters* _t)
{
  _t->EGR = 1;
  _t->CR1 = 1u << 7 | 1u;
}

enum
{
  AdcReady = 1u,
  AdcConverted = 1u << 2,
  AdcChannelSet = 1u << 13
};
enum
{
  SupplyChannel = 10,
  ReferenceChannel = 13
};

static void AdcInit(void)
{
  ADC1->CFGR2 = 1u << 30; // clocked at 32 MHz from the bus
  ADC_CCR |= 1u << 22;    // internal reference on
  ADC1->CR = 1u << 28;    // regulator on, needs 20 microseconds
  const uint32_t start = g_milliseconds;
  while (g_milliseconds - start < 2)
  {
  }
  ADC1->CR |= 1u << 31;
  while (ADC1->CR & 1u << 31)
  {
  }
  ADC1->CFGR1 = 1u << 12; // keep the newest value
  ADC1->SMPR = 7;         // longest sampling time: the divider has a high resistance
  ADC1->ISR = AdcReady;
  ADC1->CR |= 1u;
  while (!(ADC1->ISR & AdcReady))
  {
  }
}

// Gives up after a while: a failed supply measurement must not stop the pilot's control.
static bool AdcWait(uint32_t _flag)
{
  for (int i = 0; i < 1000; ++i)
  {
    if (ADC1->ISR & _flag)
      return true;
  }
  return false;
}

static uint32_t AdcRead(unsigned _channel)
{
  ADC1->ISR = AdcChannelSet | AdcConverted;
  ADC1->CHSELR = 1u << _channel;
  if (!AdcWait(AdcChannelSet))
    return 0;
  ADC1->CR |= 1u << 2;
  return AdcWait(AdcConverted) ? ADC1->DR : 0;
}

void HardwareInit(void)
{
  RCC->IOPENR |= 3u;
  RCC->APBENR1 |= 1u << 1 | 1u << 17 | 1u << 19;       // TIM3, USART2, USART4
  RCC->APBENR2 |= 1u | 1u << 11 | 1u << 14 | 1u << 20; // SYSCFG, TIM1, USART1, ADC
  (void)RCC->APBENR2;
  WatchdogInit();
  ClockInit();
  // After a reset the unused USB-C function can load the motor pin with 5 kilohms. Release it.
  SYSCFG_CFGR1 |= 1u << 9;

  SYSTICK->LOAD = CoreHz / 1000 - 1;
  SYSTICK->VAL = 0;
  SYSTICK->CTRL = 7;

  // Set safe positions before the pins start sending pulses.
  TimerInit(TIM3, 4);
  TimerInit(TIM1, 2);
  TIM1->CCR[0] = SupervisorMotorOffUs;
  TIM1->CCR[1] = 1500;
  for (int i = 0; i < 4; ++i)
    TIM3->CCR[i] = 1500;
  TIM1->BDTR = 1u << 15;
  TimerStart(TIM3);
  TimerStart(TIM1);
  PinAlternate(GPIOA, 6, 1); // S1
  PinAlternate(GPIOA, 7, 1); // S2
  PinAlternate(GPIOB, 0, 1); // S3
  PinAlternate(GPIOB, 1, 1); // S4
  PinAlternate(GPIOB, 3, 1); // S5
  PinAlternate(GPIOA, 8, 2); // motor

  PinOutput(GPIOB, 4);
  PinOutput(GPIOB, 5);
  PinOutput(GPIOB, 8);

  // A pull-up keeps an unplugged input quiet.
  PinPullUp(GPIOB, 7);
  PinPullUp(GPIOA, 3);
  PinPullUp(GPIOA, 1);
  PinAlternate(GPIOB, 6, 0);
  PinAlternate(GPIOB, 7, 0);
  PinAlternate(GPIOA, 2, 1);
  PinAlternate(GPIOA, 3, 1);
  PinAlternate(GPIOA, 0, 4);
  PinAlternate(GPIOA, 1, 4);
  UsartInit(USART1, CrsfBaud, UsartRxne);
  UsartInit(USART2, CrsfBaud, UsartRxne);
  UsartInit(USART4, ConsoleBaud, 0);
  NVIC_ISER = 1u << UsarT1Irq | 1u << UsarT2Irq;

  AdcInit();
}

static void Light(unsigned _pin, bool _on)
{
  GPIOB->BSRR = _on ? 1u << _pin : 1u << (_pin + 16);
}

void OutputsWrite(const SupervisorOutput* _out)
{
  TIM1->CCR[0] = _out->motorUs;
  for (int i = 0; i < 4; ++i)
    TIM3->CCR[i] = _out->servoUs[i];
  TIM1->CCR[1] = _out->servoUs[4];
  Light(4, _out->lightOk);
  Light(5, _out->lightPilot);
  Light(8, _out->lightError);
}

uint16_t SupplyMillivolts(void)
{
  // Compares with the internal reference, because the 3.3 V supply is no exact ruler.
  const uint32_t reference = AdcRead(ReferenceChannel);
  if (reference == 0)
    return 0;
  const uint32_t fullScaleMv = 3000u * VREFINT_CAL / reference;
  const uint32_t supplyMv = AdcRead(SupplyChannel) * 2u * fullScaleMv / 4095u; // 10k/10k divider
  return supplyMv < UINT16_MAX ? (uint16_t)supplyMv : UINT16_MAX;
}
