/*
Copyright (C) 2026 Thiemar Pty Ltd

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/

/*
STM32F446 (RM0390): the registers, interrupts and clocks the firmware uses
that are particular to the family. Included by app/chip/stm32.h.
*/

#pragma once


/* ---- Clocks (system.c): the board's 8 MHz crystal, PLL to 180 MHz -------- */

#define STM32_SYSCLK_HZ 180000000u
#define STM32_HCLK_HZ 180000000u
#define STM32_PCLK1_HZ 45000000u                /* APB1: CAN */
#define STM32_PCLK2_HZ 90000000u                /* APB2: the ADCs */
#define STM32_TIM1_HZ 180000000u                /* APB2 timers at 2 PCLK2 */


/* ---- Interrupts: exception numbers (vector table indexes) ---------------- */

#define STM32_IRQ_ADC (STM32_IRQ_FIRST + 18)    /* ADC1, ADC2 and ADC3 */
#define STM32_IRQ_CAN1RX0 (STM32_IRQ_FIRST + 20)
#define STM32_IRQ_CAN1RX1 (STM32_IRQ_FIRST + 21)
#define STM32_VECTOR_COUNT (STM32_IRQ_FIRST + 97) /* the last line is FMPI2C1 error, 96 */

/* The chip drive's control interrupt (app/chip/stm32f446/drive.cpp) */
#define STM32_IRQ_DRIVE STM32_IRQ_ADC
#define STM32_DRIVE_ISR stm32_adc


/* ---- Memory -------------------------------------------------------------- */

#define STM32_FLASH_BASE 0x08000000
#define STM32_FLASH_SIZE (512u * 1024u)         /* sectors of 4 x 16, 64, 3 x 128 KiB */
#define STM32_UID_BASE 0x1fff7a10               /* 96-bit unique ID */


/* ---- RCC and PWR --------------------------------------------------------- */

#define STM32_RCC_BASE 0x40023800
#define STM32_RCC_CR (STM32_RCC_BASE + 0x00)
#define STM32_RCC_PLLCFGR (STM32_RCC_BASE + 0x04)
#define STM32_RCC_CFGR (STM32_RCC_BASE + 0x08)
#define STM32_RCC_APB1RSTR (STM32_RCC_BASE + 0x20)
#define STM32_RCC_AHB1ENR (STM32_RCC_BASE + 0x30)
#define STM32_RCC_APB1ENR (STM32_RCC_BASE + 0x40)
#define STM32_RCC_APB2ENR (STM32_RCC_BASE + 0x44)

#define RCC_CR_HSEON (1u << 16)
#define RCC_CR_HSERDY (1u << 17)
#define RCC_CR_PLLON (1u << 24)
#define RCC_CR_PLLRDY (1u << 25)
#define RCC_PLLCFGR_PLLM(n) ((n) << 0)
#define RCC_PLLCFGR_PLLN(n) ((n) << 6)
#define RCC_PLLCFGR_PLLP_2 (0u << 16)
#define RCC_PLLCFGR_PLLSRC_HSE (1u << 22)
#define RCC_PLLCFGR_PLLQ(n) ((n) << 24)
#define RCC_PLLCFGR_PLLR(n) ((n) << 28)
#define RCC_CFGR_SW_PLL (2u << 0)
#define RCC_CFGR_SWS_MASK (3u << 2)
#define RCC_CFGR_SWS_PLL (2u << 2)
#define RCC_CFGR_PPRE1_HCLKd4 (5u << 10)
#define RCC_CFGR_PPRE2_HCLKd2 (4u << 13)
#define RCC_AHB1ENR_GPIO_ALL (0xffu << 0)       /* ports A-H */
#define RCC_APB1ENR_CAN1EN (1u << 25)
#define RCC_APB1ENR_PWREN (1u << 28)
#define RCC_APB1ENR_DACEN (1u << 29)
#define RCC_APB1RSTR_CAN1RST (1u << 25)
#define RCC_APB2ENR_TIM1EN (1u << 0)
#define RCC_APB2ENR_ADC1EN (1u << 8)
#define RCC_APB2ENR_ADC2EN (1u << 9)
#define RCC_APB2ENR_ADC3EN (1u << 10)

#define STM32_PWR_BASE 0x40007000
#define STM32_PWR_CR (STM32_PWR_BASE + 0x00)
#define STM32_PWR_CSR (STM32_PWR_BASE + 0x04)

#define PWR_CR_VOS_SCALE1 (3u << 14)
#define PWR_CR_ODEN (1u << 16)
#define PWR_CR_ODSWEN (1u << 17)
#define PWR_CSR_ODRDY (1u << 16)
#define PWR_CSR_ODSWRDY (1u << 17)


/* ---- Flash interface ----------------------------------------------------- */

#define STM32_FLASHIF_BASE 0x40023c00
#define STM32_FLASH_ACR (STM32_FLASHIF_BASE + 0x00)
#define STM32_FLASH_KEYR (STM32_FLASHIF_BASE + 0x04)
#define STM32_FLASH_SR (STM32_FLASHIF_BASE + 0x0c)
#define STM32_FLASH_CR (STM32_FLASHIF_BASE + 0x10)

#define FLASH_ACR_LATENCY_5 (5u << 0)           /* 150-180 MHz at 2.7-3.6 V */
#define FLASH_ACR_PRFTEN (1u << 8)
#define FLASH_ACR_ICEN (1u << 9)
#define FLASH_ACR_DCEN (1u << 10)
#define FLASH_ACR_DCRST (1u << 12)
#define FLASH_SR_EOP (1u << 0)
#define FLASH_SR_ERRORS 0xf2u                   /* PGSERR PGPERR PGAERR WRPERR OPERR */
#define FLASH_SR_BSY (1u << 16)
#define FLASH_CR_PG (1u << 0)
#define FLASH_CR_SER (1u << 1)
#define FLASH_CR_SNB_SHIFT 3
#define FLASH_CR_PSIZE_X16 (1u << 8)
#define FLASH_CR_PSIZE_X32 (2u << 8)
#define FLASH_CR_STRT (1u << 16)
#define FLASH_CR_LOCK (1u << 31)


/* ---- GPIO: ports A-H ----------------------------------------------------- */

/* OSPEEDR: GPIO_SPEED_LOW, _MEDIUM, _FAST (50 MHz at 30 pF) and _HIGH */
#define STM32_GPIO_BASE(port) (0x40020000 + 0x400 * (port))


/* ---- TIM1 ---------------------------------------------------------------- */

#define STM32_TIM1_BASE 0x40010000


/* ---- ADC1, ADC2, ADC3 and their common registers ------------------------- */

#define STM32_ADC1_BASE 0x40012000
#define STM32_ADC2_BASE 0x40012100
#define STM32_ADC3_BASE 0x40012200
#define STM32_ADC1_SR (STM32_ADC1_BASE + 0x00)
#define STM32_ADC1_CR1 (STM32_ADC1_BASE + 0x04)
#define STM32_ADC1_CR2 (STM32_ADC1_BASE + 0x08)
#define STM32_ADC1_SMPR1 (STM32_ADC1_BASE + 0x0c)
#define STM32_ADC1_JOFR1 (STM32_ADC1_BASE + 0x14)
#define STM32_ADC1_SQR1 (STM32_ADC1_BASE + 0x2c)
#define STM32_ADC1_SQR3 (STM32_ADC1_BASE + 0x34)
#define STM32_ADC1_JSQR (STM32_ADC1_BASE + 0x38)
#define STM32_ADC1_JDR1 (STM32_ADC1_BASE + 0x3c)
#define STM32_ADC1_DR (STM32_ADC1_BASE + 0x4c)
#define STM32_ADC2_CR1 (STM32_ADC2_BASE + 0x04)
#define STM32_ADC2_CR2 (STM32_ADC2_BASE + 0x08)
#define STM32_ADC2_SMPR1 (STM32_ADC2_BASE + 0x0c)
#define STM32_ADC2_JOFR1 (STM32_ADC2_BASE + 0x14)
#define STM32_ADC2_JSQR (STM32_ADC2_BASE + 0x38)
#define STM32_ADC2_JDR1 (STM32_ADC2_BASE + 0x3c)
#define STM32_ADC3_CR1 (STM32_ADC3_BASE + 0x04)
#define STM32_ADC3_CR2 (STM32_ADC3_BASE + 0x08)
#define STM32_ADC3_SMPR1 (STM32_ADC3_BASE + 0x0c)
#define STM32_ADC3_JSQR (STM32_ADC3_BASE + 0x38)
#define STM32_ADC3_JDR1 (STM32_ADC3_BASE + 0x3c)
#define STM32_ADC_CCR (STM32_ADC1_BASE + 0x304)

#define ADC_SR_EOC (1u << 1)
#define ADC_SR_JEOC (1u << 2)
#define ADC_CR1_JEOCIE (1u << 7)
#define ADC_CR1_RES_12BIT (0u << 24)
#define ADC_CR2_ADON (1u << 0)
#define ADC_CR2_JEXTSEL_T1CC4 (0u << 16)
#define ADC_CR2_JEXTEN_NONE (0u << 20)
#define ADC_CR2_JEXTEN_RISING (1u << 20)
#define ADC_CR2_JSWSTART (1u << 22)
#define ADC_CR2_SWSTART (1u << 30)
#define ADC_SMPR_15 1u                          /* SMPx values, in ADC cycles */
#define ADC_SMPR_480 7u
#define ADC_SMPR1_SMP11_SHIFT 3
#define ADC_SMPR1_SMP12_SHIFT 6
#define ADC_SMPR1_SMP13_SHIFT 9
#define ADC_SQR3_SQ1_SHIFT 0
#define ADC_JSQR_JSQ4_SHIFT 15
#define ADC_CCR_MULTI_ISM3 (0x15u << 0)         /* triple: injected simultaneous */
#define ADC_CCR_ADCPRE_DIV4 (1u << 16)          /* PCLK2 / 4 */
#define ADC_CCR_TSVREFE (1u << 23)
