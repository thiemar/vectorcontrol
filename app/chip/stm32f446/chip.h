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
STM32F446 (RM0390): the CMSIS device header and what the firmware adds to
it for the family: its clocks, its interrupts and its flash. Included by
app/chip/stm32.h.
*/

#pragma once

/* ST's device header for the board's device (STM32F446xx), with Arm's Cortex-M4 core */
#include "stm32f4xx.h"


/* ---- Clocks (system.c): the board's 8 MHz crystal, PLL to 180 MHz -------- */

#define STM32_SYSCLK_HZ 180000000u
#define STM32_HCLK_HZ 180000000u
#define STM32_PCLK1_HZ 45000000u                /* APB1: CAN */
#define STM32_PCLK2_HZ 90000000u                /* APB2: the ADCs */
#define STM32_TIM1_HZ 180000000u                /* APB2 timers at 2 PCLK2 */


/* ---- Interrupts ---------------------------------------------------------- */

/* The chip drive's control interrupt (app/chip/stm32f446/drive.cpp): ADC1-3 */
#define STM32_IRQ_DRIVE ADC_IRQn
#define STM32_DRIVE_ISR stm32_adc

/* bxCAN 1 and its receive interrupts (can.cpp) */
#define STM32_CAN CAN1
#define STM32_IRQ_CAN_RX0 CAN1_RX0_IRQn
#define STM32_IRQ_CAN_RX1 CAN1_RX1_IRQn

/* Vector table entries: the last interrupt line is FMPI2C1's error */
#define STM32_VECTOR_COUNT STM32_VECTOR(FMPI2C1_ER_IRQn + 1)


/* ---- Memory -------------------------------------------------------------- */

#define STM32_FLASH_SIZE (512u * 1024u)         /* sectors of 4 x 16, 64, 3 x 128 KiB */

/* TIM1 BDTR as a plain number, for the fault handler's assembly (startup.c) */
#define STM32_TIM1_BDTR_ADDR 0x40010044


/* ---- GPIO ---------------------------------------------------------------- */

/* OSPEEDR: GPIO_SPEED_LOW, _MEDIUM, _FAST (50 MHz at 30 pF) and _HIGH */
