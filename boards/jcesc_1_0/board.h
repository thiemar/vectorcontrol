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
 * @file board.h
 *
 * Board configuration, force-included into every firmware source: the
 * crystal, the flash layout, the pins, and the power stage's constants and
 * limits. The pins are in app/chip/stm32.h's encoding, for gpio_config.
 */


#pragma once

/* The 8 MHz crystal (app/chip/<chip>/system.c) */
#define BOARD_HSE_HZ 8000000u

/*
Flash (64 KiB in 2 KiB pages): the µBL bootloader, the application and the
parameters. The bootloader and application regions are set in
boards/<board>/mubl/board.h; the parameters are the top 4 KiB, which the
bootloader never writes.
*/
#define FLASH_PARAM_ADDRESS 0x0800F000

/* Pins ***************************************************************************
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

#define GPIO_CAN_RX (GPIO_AF(9) | GPIO_SPEED_MEDIUM | GPIO_PORTA | GPIO_PIN(11))
#define GPIO_CAN_TX (GPIO_AF(9) | GPIO_SPEED_MEDIUM | GPIO_PORTA | GPIO_PIN(12))

#define GPIO_PWMA (GPIO_AF(6) | GPIO_SPEED_HIGH | GPIO_PORTA | GPIO_PIN(8))
#define GPIO_PWMB (GPIO_AF(6) | GPIO_SPEED_HIGH | GPIO_PORTA | GPIO_PIN(9))
#define GPIO_PWMC (GPIO_AF(6) | GPIO_SPEED_HIGH | GPIO_PORTA | GPIO_PIN(10))

#define GPIO_ADC1_CH1 (GPIO_ANALOG | GPIO_PORTA | GPIO_PIN(0))
#define GPIO_ADC1_CH2 (GPIO_ANALOG | GPIO_PORTA | GPIO_PIN(1))
#define GPIO_ADC1_CH3 (GPIO_ANALOG | GPIO_PORTA | GPIO_PIN(2))
#define GPIO_ADC1_CH4 (GPIO_ANALOG | GPIO_PORTA | GPIO_PIN(3))

#define GPIO_SPI3_SCK (GPIO_AF(6) | GPIO_PORTB | GPIO_PIN(3))
#define GPIO_SPI3_MISO (GPIO_AF(6) | GPIO_PORTB | GPIO_PIN(4))
#define GPIO_SPI3_MOSI (GPIO_AF(6) | GPIO_PORTB | GPIO_PIN(5))
#define GPIO_DRV_CS (GPIO_OUTPUT | GPIO_OUTPUT_SET | GPIO_PORTB | GPIO_PIN(0))
#define GPIO_HALL_CS (GPIO_OUTPUT | GPIO_OUTPUT_SET | GPIO_PORTA | GPIO_PIN(5))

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
