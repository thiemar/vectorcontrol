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
STM32F302x6/8 (RM0365): the registers, interrupts and clocks the firmware
uses that are particular to the family. Included by app/chip/stm32.h.
*/

#pragma once


/* ---- Clocks (system.c): the board's 8 MHz crystal, PLL x9 ---------------- */

#define STM32_SYSCLK_HZ 72000000u
#define STM32_HCLK_HZ 72000000u                 /* AHB: TIM1 and the ADC */
#define STM32_PCLK1_HZ 36000000u                /* APB1: CAN, SPI3 */
#define STM32_PCLK2_HZ 72000000u                /* APB2 */
#define STM32_TIM1_HZ 72000000u                 /* APB2 timers at PCLK2 (APB2 / 1) */


/* ---- Interrupts: exception numbers (vector table indexes) ---------------- */

#define STM32_IRQ_ADC12 (STM32_IRQ_FIRST + 18)
#define STM32_IRQ_CAN1RX0 (STM32_IRQ_FIRST + 20) /* shared with USB low priority */
#define STM32_IRQ_CAN1RX1 (STM32_IRQ_FIRST + 21)
#define STM32_VECTOR_COUNT (STM32_IRQ_FIRST + 82) /* the last line is the FPU's, 81 */

/* The chip drive's control interrupt (app/chip/stm32f302/drive.cpp) */
#define STM32_IRQ_DRIVE STM32_IRQ_ADC12
#define STM32_DRIVE_ISR stm32_adc12


/* ---- Memory -------------------------------------------------------------- */

#define STM32_FLASH_BASE 0x08000000
#define STM32_FLASH_PAGE_SIZE 2048u
#define STM32_UID_BASE 0x1ffff7ac               /* 96-bit unique ID */


/* ---- RCC ----------------------------------------------------------------- */

#define STM32_RCC_BASE 0x40021000
#define STM32_RCC_CR (STM32_RCC_BASE + 0x00)
#define STM32_RCC_CFGR (STM32_RCC_BASE + 0x04)
#define STM32_RCC_APB2RSTR (STM32_RCC_BASE + 0x0c)
#define STM32_RCC_APB1RSTR (STM32_RCC_BASE + 0x10)
#define STM32_RCC_AHBENR (STM32_RCC_BASE + 0x14)
#define STM32_RCC_APB2ENR (STM32_RCC_BASE + 0x18)
#define STM32_RCC_APB1ENR (STM32_RCC_BASE + 0x1c)
#define STM32_RCC_CFGR2 (STM32_RCC_BASE + 0x2c)

#define RCC_CR_HSEON (1u << 16)
#define RCC_CR_HSERDY (1u << 17)
#define RCC_CR_PLLON (1u << 24)
#define RCC_CR_PLLRDY (1u << 25)
#define RCC_CFGR_SW_PLL (2u << 0)
#define RCC_CFGR_SWS_MASK (3u << 2)
#define RCC_CFGR_SWS_PLL (2u << 2)
#define RCC_CFGR_PPRE1_HCLKd2 (4u << 8)
#define RCC_CFGR_PLLSRC_HSE_PREDIV (1u << 16)
#define RCC_CFGR_PLLMUL_CLKx9 ((9u - 2u) << 18)
#define RCC_AHBENR_IOPAEN (1u << 17)            /* ports A-F: bits 17-22 */
#define RCC_AHBENR_IOPBEN (1u << 18)
#define RCC_AHBENR_IOP_ALL (0x3fu << 17)
#define RCC_AHBENR_ADC12EN (1u << 28)
#define RCC_APB1ENR_SPI3EN (1u << 15)
#define RCC_APB1ENR_CAN1EN (1u << 25)
#define RCC_APB1ENR_DACEN (1u << 29)
#define RCC_APB1RSTR_CAN1RST (1u << 25)
#define RCC_APB2ENR_SYSCFGEN (1u << 0)
#define RCC_APB2ENR_TIM1EN (1u << 11)


/* ---- Flash interface ----------------------------------------------------- */

#define STM32_FLASHIF_BASE 0x40022000
#define STM32_FLASH_ACR (STM32_FLASHIF_BASE + 0x00)
#define STM32_FLASH_KEYR (STM32_FLASHIF_BASE + 0x04)
#define STM32_FLASH_SR (STM32_FLASHIF_BASE + 0x0c)
#define STM32_FLASH_CR (STM32_FLASHIF_BASE + 0x10)
#define STM32_FLASH_AR (STM32_FLASHIF_BASE + 0x14)

#define FLASH_ACR_LATENCY_2 (2u << 0)           /* 48-72 MHz */
#define FLASH_ACR_PRFTBE (1u << 4)
#define FLASH_SR_BSY (1u << 0)
#define FLASH_SR_PGERR (1u << 2)
#define FLASH_SR_WRPRTERR (1u << 4)
#define FLASH_SR_EOP (1u << 5)
#define FLASH_CR_PG (1u << 0)
#define FLASH_CR_PER (1u << 1)
#define FLASH_CR_STRT (1u << 6)
#define FLASH_CR_LOCK (1u << 7)


/* ---- GPIO: ports A-F ----------------------------------------------------- */

/* OSPEEDR: GPIO_SPEED_LOW 2 MHz, GPIO_SPEED_MEDIUM 10 MHz, GPIO_SPEED_HIGH 50 MHz */

#define STM32_GPIO_BASE(port) (0x48000000 + 0x400 * (port))


/* ---- TIM1: CCR5/CCR6 and their mode register, and the second trigger ----- */

#define STM32_TIM1_BASE 0x40012c00
#define STM32_TIM1_CCMR3 (STM32_TIM1_BASE + 0x54)
#define STM32_TIM1_CCR6 (STM32_TIM1_BASE + 0x5c)

#define ATIM_CCMR3_OC6PE (1u << 11)
#define ATIM_CCMR3_OC6M_SHIFT 12
#define ATIM_CR2_MMS2_CMPOC4R6F (13u << 20)     /* TRGO2: OC4REF rising or OC6REF falling */


/* ---- ADC1 (and the ADC1/ADC2 common registers) --------------------------- */

#define STM32_ADC1_BASE 0x50000000
#define STM32_ADC1_ISR (STM32_ADC1_BASE + 0x00)
#define STM32_ADC1_IER (STM32_ADC1_BASE + 0x04)
#define STM32_ADC1_CR (STM32_ADC1_BASE + 0x08)
#define STM32_ADC1_CFGR (STM32_ADC1_BASE + 0x0c)
#define STM32_ADC1_SMPR1 (STM32_ADC1_BASE + 0x14)
#define STM32_ADC1_SMPR2 (STM32_ADC1_BASE + 0x18)
#define STM32_ADC1_SQR1 (STM32_ADC1_BASE + 0x30)
#define STM32_ADC1_DR (STM32_ADC1_BASE + 0x40)
#define STM32_ADC1_JSQR (STM32_ADC1_BASE + 0x4c)
#define STM32_ADC1_OFR1 (STM32_ADC1_BASE + 0x60)
#define STM32_ADC1_OFR2 (STM32_ADC1_BASE + 0x64)
#define STM32_ADC1_OFR3 (STM32_ADC1_BASE + 0x68)
#define STM32_ADC1_JDR1 (STM32_ADC1_BASE + 0x80)
#define STM32_ADC1_JDR2 (STM32_ADC1_BASE + 0x84)
#define STM32_ADC1_JDR3 (STM32_ADC1_BASE + 0x88)
#define STM32_ADC1_JDR4 (STM32_ADC1_BASE + 0x8c)
#define STM32_ADC12_CCR (STM32_ADC1_BASE + 0x308)

/* ISR and IER share their bits */
#define ADC_INT_ARDY (1u << 0)
#define ADC_INT_EOC (1u << 2)
#define ADC_INT_JEOS (1u << 6)
#define ADC_CR_ADEN (1u << 0)
#define ADC_CR_ADSTART (1u << 2)
#define ADC_CR_JADSTART (1u << 3)
#define ADC_CR_ADVREGEN_MASK (3u << 28)
#define ADC_CR_ADVREGEN_ENABLED (1u << 28)
#define ADC_CR_ADCAL (1u << 31)
#define ADC_CFGR_RES_12BIT (0u << 3)
#define ADC_SMPR_7p5 3u                         /* SMPx values, in ADC cycles */
#define ADC_SMPR_61p5 5u
#define ADC_SMPR_181p5 6u
#define ADC_SQR1_SQ1_SHIFT 6
#define ADC_JSQR_JL(n) (((n) - 1) << 0)
#define ADC_JSQR_JEXTSEL(event) ((event) << 2)
#define ADC_JSQR_JEXTEN_MASK (3u << 6)
#define ADC_JSQR_JEXTEN_NONE (0u << 6)
#define ADC_JSQR_JEXTEN_RISING (1u << 6)
#define ADC_JSQR_JSQ1(ch) ((ch) << 8)
#define ADC_JSQR_JSQ2(ch) ((ch) << 14)
#define ADC_JSQR_JSQ3(ch) ((ch) << 20)
#define ADC_JSQR_JSQ4(ch) ((ch) << 26)
#define ADC_OFR_OFFSETY(offset) ((offset) << 0)
#define ADC_OFR_OFFSETY_CH(ch) ((ch) << 26)
#define ADC_OFR_OFFSETY_EN (1u << 31)
#define ADC_CCR_DUAL_IND (0u << 0)
#define ADC_CCR_CKMODE_SYNCH_DIV1 (1u << 16)    /* HCLK / 1 */
#define ADC_CCR_TSEN (1u << 23)


/* ---- SPI3 (the DRV8305) -------------------------------------------------- */

#define STM32_SPI3_BASE 0x40003c00
#define STM32_SPI3_CR1 (STM32_SPI3_BASE + 0x00)
#define STM32_SPI3_CR2 (STM32_SPI3_BASE + 0x04)
#define STM32_SPI3_SR (STM32_SPI3_BASE + 0x08)
#define STM32_SPI3_DR (STM32_SPI3_BASE + 0x0c)

#define SPI_CR1_CPHA (1u << 0)
#define SPI_CR1_MSTR (1u << 2)
#define SPI_CR1_BR_PCLKd4 (1u << 3)
#define SPI_CR1_SPE (1u << 6)
#define SPI_CR1_SSI (1u << 8)
#define SPI_CR1_SSM (1u << 9)
#define SPI_CR2_DS_16BIT (15u << 8)
#define SPI_CR2_FRXTH (1u << 12)
#define SPI_SR_RXNE (1u << 0)
#define SPI_SR_TXE (1u << 1)
#define SPI_SR_BSY (1u << 7)
