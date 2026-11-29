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
STM32F302x6/8 (RM0365): the CMSIS device header and what the firmware adds
to it for the family: its clocks, its interrupts and its flash. Included by
app/chip/stm32.h.
*/

#pragma once

/* ST's device header for the board's device (STM32F302x8), with Arm's Cortex-M4 core */
#include "stm32f3xx.h"


/* ---- Clocks (system.c): the board's 8 MHz crystal, PLL x9 ---------------- */

#define STM32_SYSCLK_HZ 72000000u
#define STM32_HCLK_HZ 72000000u                 /* AHB: TIM1 and the ADC */
#define STM32_PCLK1_HZ 36000000u                /* APB1: CAN, SPI3 */
#define STM32_PCLK2_HZ 72000000u                /* APB2 */
#define STM32_TIM1_HZ 72000000u                 /* APB2 timers at PCLK2 (APB2 / 1) */


/* ---- Interrupts ---------------------------------------------------------- */

/* The chip drive's control interrupt (app/chip/stm32f302/drive.cpp): ADC1 */
#define STM32_IRQ_DRIVE ADC1_IRQn
#define STM32_DRIVE_ISR stm32_adc12

/* bxCAN and its receive interrupts (can.cpp); FIFO 0's is shared with USB */
#define STM32_CAN CAN
#define STM32_IRQ_CAN_RX0 USB_LP_CAN_RX0_IRQn
#define STM32_IRQ_CAN_RX1 CAN_RX1_IRQn

/* Vector table entries: the last interrupt line is the FPU's */
#define STM32_VECTOR_COUNT STM32_VECTOR(FPU_IRQn + 1)


/* ---- Memory -------------------------------------------------------------- */

#define STM32_FLASH_PAGE_SIZE 2048u

/* TIM1 BDTR as a plain number, for the fault handler's assembly (startup.c) */
#define STM32_TIM1_BDTR_ADDR 0x40012c44


/* ---- GPIO ---------------------------------------------------------------- */

/* OSPEEDR: GPIO_SPEED_LOW 2 MHz, GPIO_SPEED_MEDIUM 10 MHz, GPIO_SPEED_HIGH 50 MHz */
