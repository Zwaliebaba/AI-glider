// The STM32G0B1 registers used on board 1. Names follow ST reference manual RM0444.
#ifndef SUPERVISOR_REGISTERS_H
#define SUPERVISOR_REGISTERS_H

#include <stddef.h>
#include <stdint.h>

typedef volatile uint32_t Reg;

// NOLINTBEGIN(readability-identifier-naming): the manual decides these names.
typedef struct
{
  Reg CR, ICSCR, CFGR, PLLCFGR, reserved0, CRRCR, CIER, CIFR, CICR;
  Reg IOPRSTR, AHBRSTR, APBRSTR1, APBRSTR2, IOPENR, AHBENR, APBENR1, APBENR2;
  Reg IOPSMENR, AHBSMENR, APBSMENR1, APBSMENR2, CCIPR, CCIPR2, BDCR, CSR;
} RccRegisters;
typedef struct
{
  Reg MODER, OTYPER, OSPEEDR, PUPDR, IDR, ODR, BSRR, LCKR, AFR[2];
} GpioRegisters;
typedef struct
{
  Reg CR1, CR2, CR3, BRR, GTPR, RTOR, RQR, ISR, ICR, RDR, TDR, PRESC;
} UsartRegisters;
typedef struct
{
  Reg CR1, CR2, SMCR, DIER, SR, EGR, CCMR[2], CCER, CNT, PSC, ARR, RCR, CCR[4], BDTR;
} TimerRegisters;
typedef struct
{
  Reg ISR, IER, CR, CFGR1, CFGR2, SMPR, reserved0[4], CHSELR, reserved1[5], DR;
} AdcRegisters;
typedef struct
{
  Reg KR, PR, RLR, SR, WINR;
} WatchdogRegisters;
typedef struct
{
  Reg CTRL, LOAD, VAL;
} TickRegisters;
// NOLINTEND(readability-identifier-naming)

_Static_assert(offsetof(RccRegisters, CSR) == 0x60, "RCC layout");
_Static_assert(offsetof(RccRegisters, IOPENR) == 0x34, "RCC layout");
_Static_assert(offsetof(GpioRegisters, AFR) == 0x20, "GPIO layout");
_Static_assert(offsetof(UsartRegisters, TDR) == 0x28, "USART layout");
_Static_assert(offsetof(TimerRegisters, CCR) == 0x34, "timer layout");
_Static_assert(offsetof(TimerRegisters, BDTR) == 0x44, "timer layout");
_Static_assert(offsetof(AdcRegisters, CHSELR) == 0x28, "ADC layout");
_Static_assert(offsetof(AdcRegisters, DR) == 0x40, "ADC layout");

#define RCC ((RccRegisters*)0x40021000u)
#define GPIOA ((GpioRegisters*)0x50000000u)
#define GPIOB ((GpioRegisters*)0x50000400u)
#define USART1 ((UsartRegisters*)0x40013800u)
#define USART2 ((UsartRegisters*)0x40004400u)
#define USART4 ((UsartRegisters*)0x40004C00u)
#define TIM1 ((TimerRegisters*)0x40012C00u)
#define TIM3 ((TimerRegisters*)0x40000400u)
#define ADC1 ((AdcRegisters*)0x40012400u)
#define IWDG ((WatchdogRegisters*)0x40003000u)
#define SYSTICK ((TickRegisters*)0xE000E010u)
#define FLASH_ACR (*(Reg*)0x40022000u)
#define ADC_CCR (*(Reg*)0x40012708u)
#define SYSCFG_CFGR1 (*(Reg*)0x40010000u)
// The internal reference as ST measured it at the factory, with a 3.0 V supply.
#define VREFINT_CAL (*(const volatile uint16_t*)0x1FFF75AAu)
#define NVIC_ISER (*(Reg*)0xE000E100u)

#endif
