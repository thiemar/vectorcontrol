/****************************************************************************
 *
 *   Copyright (c) 2012-2015 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/*
 * @file config.h
 *
 * Board configuration, force-included into every firmware source: chip and
 * clock settings, flash layout, pins, motor defaults and protection limits
 */


#pragma once

/************************************************************************************
 * Global platform definitions
 ************************************************************************************/

#define CONFIG_ARCH_CORTEXM4
#define CONFIG_ARCH_FPU
#define CONFIG_ARCH_IRQPRIO
#define CONFIG_ARCH_CHIP_STM32F302K8
#define CONFIG_STM32_STM32F302
#define CONFIG_USEC_PER_TICK 1000
#define CONFIG_IDLETHREAD_STACKSIZE 8192
#define CONFIG_STM32_NOEXT_VECTORS
#define CONFIG_STM32_ADC1
#define JCESC_1_0


/************************************************************************************
 * Included Files
 ************************************************************************************/



#include <stm32.h>

#ifndef __ASSEMBLY__
#include <assert.h>
#include <string.h>
#endif

/************************************************************************************
 * Pre-processor Definitions
 ************************************************************************************/
/* Clocking *************************************************************************/

/* HSI - 8 MHz RC factory-trimmed
 * LSI - 40 KHz RC (30-60KHz, uncalibrated)
 * HSE - On-board crystal frequency is 8MHz
 * LSE - 32.768 kHz
 */

#define STM32_BOARD_XTAL        8000000ul

#define STM32_HSI_FREQUENCY     8000000ul
#define STM32_LSI_FREQUENCY     40000
#define STM32_HSE_FREQUENCY     STM32_BOARD_XTAL
#define STM32_LSE_FREQUENCY     32768

/* PLL source is HSE/1, PLL multipler is 9: PLL frequency is 8MHz (XTAL) x 9 = 72MHz */

#define STM32_CFGR_PLLSRC       RCC_CFGR_PLLSRC
#define STM32_CFGR_PLLXTPRE     0
#define STM32_CFGR_PLLMUL       RCC_CFGR_PLLMUL_CLKx9
#define STM32_PLL_FREQUENCY     (9*STM32_BOARD_XTAL)

/* Use the PLL and set the SYSCLK source to be the PLL */

#define STM32_SYSCLK_SW         RCC_CFGR_SW_PLL
#define STM32_SYSCLK_SWS        RCC_CFGR_SWS_PLL
#define STM32_SYSCLK_FREQUENCY  STM32_PLL_FREQUENCY

/* AHB clock (HCLK) is SYSCLK (72MHz) */

#define STM32_RCC_CFGR_HPRE     RCC_CFGR_HPRE_SYSCLK
#define STM32_HCLK_FREQUENCY    STM32_PLL_FREQUENCY
#define STM32_BOARD_HCLK        STM32_HCLK_FREQUENCY    /* same as above, to satisfy compiler */

/* APB2 clock (PCLK2) is HCLK (72MHz) */

#define STM32_RCC_CFGR_PPRE2    RCC_CFGR_PPRE2_HCLK
#define STM32_PCLK2_FREQUENCY   STM32_HCLK_FREQUENCY

 /* Timer Frequencies, if APBx is set to 1, frequency is same to APBx
 * otherwise frequency is 2xAPBx.
 * Note: TIM1,15-17 are on APB2, others on APB1 */

#define STM32_TIM18_FREQUENCY   STM32_HCLK_FREQUENCY
#define STM32_TIM27_FREQUENCY   STM32_HCLK_FREQUENCY

/* APB2 timer 1 will receive PCLK2. */

#define STM32_APB2_TIM1_CLKIN   (STM32_PCLK2_FREQUENCY)

/* APB1 clock (PCLK1) is HCLK/2 (36MHz) */

#define STM32_RCC_CFGR_PPRE1    RCC_CFGR_PPRE1_HCLKd2
#define STM32_PCLK1_FREQUENCY   (STM32_HCLK_FREQUENCY/2)

/* APB1 timers 2-4 will be twice PCLK1 (I presume the remaining will receive PCLK1) */

#define STM32_APB1_TIM2_CLKIN   (2*STM32_PCLK1_FREQUENCY)
#define STM32_APB1_TIM3_CLKIN   (2*STM32_PCLK1_FREQUENCY)
#define STM32_APB1_TIM4_CLKIN   (2*STM32_PCLK1_FREQUENCY)
#define STM32_APB1_TIM5_CLKIN   (STM32_PCLK1_FREQUENCY)
#define STM32_APB1_TIM6_CLKIN   (STM32_PCLK1_FREQUENCY)
#define STM32_APB1_TIM7_CLKIN   (STM32_PCLK1_FREQUENCY)

/* USB divider -- Divide PLL clock by 1.5 */

#define STM32_CFGR_USBPRE       0

/* Probes unused */
#define PROBE_INIT(mask)
#define PROBE(n,s)
#define PROBE_MARK(n)


/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/*
Flash (64 KiB in 2 KiB pages): the µBL bootloader, the application and the
parameters. The bootloader and application regions are set in
boards/<board>/mubl/board.h; the parameters are the top 4 KiB, which the
bootloader never writes.
*/
#define FLASH_BASE              STM32_FLASH_BASE
#define FLASH_NUMBER_PAGES      32
#define FLASH_PAGE_SIZE         STM32_FLASH_PAGESIZE
#define FLASH_SIZE              (FLASH_NUMBER_PAGES*FLASH_PAGE_SIZE)

#define FLASH_PARAM_ADDRESS 0x0800F000
#define FLASH_PARAM_LENGTH  (2 * FLASH_PAGE_SIZE)


/* High-resolution timer
 */
#define HRT_TIMER               1       /* use timer1 for the HRT */
#define HRT_TIMER_CHANNEL       1       /* use capture/compare channel */

/* CAN ***************************************************************************
 *
 *   GPIO      Function                             MPU        Board
 *                                                  Pin #      Name
 * --------- --------------------------------     ----------------------------
 *
 *   PA[0]     ADC1_IN1                              7         IA
 *   PA[1]     ADC1_IN2                              8         IB
 *   PA[2]     ADC1_IN3                              9         IC
 *   PA[3]     ADC1_IN4                             10         VSENSE
 *   PA[4]     ADC1_IN5                             11         VA
 *   PA[5]     PA05                                 12         SPI3_CS3 (HALL_CS)
 *   PA[6]     ADC1_IN10                            13         VB
 *   PA[7]     ADC1_IN15                            14         VC
 *   PA[8]     TIM1_CH1                             18         PWMA
 *   PA[9]     TIM1_CH2                             19         PWMB
 *   PA[10]    TIM1_CH3                             20         PWMC
 *   PA[11]    PA11/CAN_RX                          21         CAN_RX
 *   PA[12]    PA12/CAN_TX                          22         CAN_TX
 *   PB[0]     PB00                                 15         SPI3_CS (DRV_CS)
 *   PB[3]     SPI3_SCK                             26         SPI3_SCK
 *   PB[4]     SPI3_MISO                            27         SPI3_MISO
 *   PB[5]     SPI3_MOSI                            28         SPI3_MOSI
 *   PB[6]     USART1_TX                            29         USART1_TX
 *   PB[7]     USART1_RX                            30         USART1_RX
 */

#define GPIO_PWMA_ENABLED GPIO_TIM1_CH1OUT_2
#define GPIO_PWMB_ENABLED GPIO_TIM1_CH2OUT_2
#define GPIO_PWMC_ENABLED GPIO_TIM1_CH3OUT_2

#define GPIO_ADC1_CH1 (GPIO_ANALOG | GPIO_PORTA | GPIO_PIN0)
#define GPIO_ADC1_CH2 (GPIO_ANALOG | GPIO_PORTA | GPIO_PIN1)
#define GPIO_ADC1_CH3 (GPIO_ANALOG | GPIO_PORTA | GPIO_PIN2)
#define GPIO_ADC1_CH4 (GPIO_ANALOG | GPIO_PORTA | GPIO_PIN3)
#define GPIO_ADC1_CH5 (GPIO_ANALOG | GPIO_PORTA | GPIO_PIN4)
#define GPIO_ADC1_CH10 (GPIO_ANALOG | GPIO_PORTA | GPIO_PIN6)
#define GPIO_ADC1_CH15 (GPIO_ANALOG | GPIO_PORTA | GPIO_PIN7)

#define GPIO_HALL_CS (GPIO_OUTPUT | GPIO_PUSHPULL | \
                      GPIO_PORTA | GPIO_PIN5 | GPIO_OUTPUT_SET)
#define GPIO_DRV_CS (GPIO_OUTPUT | GPIO_PUSHPULL | \
                     GPIO_PORTB | GPIO_PIN0 | GPIO_OUTPUT_SET)

/************************************************************************************
 * Power stage (app/include/power_stage.h)
 ************************************************************************************/

/* 31.25 kHz PWM, a control step every PWM period (32 us) */
#define BOARD_PWM_FREQUENCY_HZ 31250u
#define BOARD_CONTROL_DIV 1u

/*
1 mOhm shunts and the DRV8305's 20 V/V amplifiers about VREF / 2; 20k:1k
divider. The amplifiers settle within the 500 ns CS_BLANK and their own
settling time.
*/
#define BOARD_ADC_VREF_V 3.3f
#define BOARD_CURRENT_A_PER_V 50.0f
#define BOARD_VBUS_V_PER_V 21.0f
#define BOARD_ADC_PHASE_A_CHANNEL 1u
#define BOARD_ADC_PHASE_B_CHANNEL 2u
#define BOARD_ADC_PHASE_C_CHANNEL 3u
#define BOARD_ADC_VBUS_CHANNEL 4u
#define BOARD_SHUNT_SETTLING_NS 900u

/* The DRV8305 inserts the dead time (88 ns, drv8305_settings.h) */
#define BOARD_DEAD_TIME_NS 0u
#define BOARD_DEAD_TIME_COMP_NS 88u
#define BOARD_DEAD_TIME_BAND_A 0.5f

/*
No EN_GATE line, and in 3-input mode the DRV8305 holds the low sides on
while its INHx inputs are low (TIM1 MOE off): the bridge cannot let the
rotor coast, so a disarmed motor is tracked with the bridge on at zero
current.
*/
#define BOARD_CAN_COAST 0
#define BOARD_GATE_WAKE_US 0u
#define BOARD_GATE_OFF_TO_COAST 0

/* Control core limits (motor_control.h) */
#define BOARD_VBUS_MIN_V 6.0f
#define BOARD_PROBE_MAX_A 20.0f
#define BOARD_PROBE_STILL_A 0.3f
#define BOARD_IDENTIFY_START_FREQUENCY_HZ 2812.5f
#define BOARD_IDENTIFY_MIN_V float(1.0/8.0)
#define BOARD_IDENTIFY_START_V 0.25f
#define BOARD_IDENTIFY_MAX_V 4.0f
#define BOARD_IDENTIFY_MIN_I 0.75f
#define BOARD_IDENTIFY_MAX_I 6.0f

/*
Protection limits (see app/include/protection.h). Placeholders until the
board's ratings are confirmed: the bus trip sits below the DRV8305's 45 V
operating maximum, and the regenerative braking limit starts at the bus
voltage at boot as before. Overcurrent is the DRV8305's VDS protection.
Temperatures are the MCU's internal sensor.
*/
#define BOARD_VBUS_TRIP_V 40.0f
#define BOARD_VBUS_REGEN_MAX_V 40.0f
#define BOARD_TEMP_DERATE_START_DEGC 90.0f
#define BOARD_TEMP_DERATE_END_DEGC 110.0f
#define BOARD_TEMP_DERATE_FLOOR 0.25f

/* board_init and the gate driver hooks (power_stage.h): board.cpp */
