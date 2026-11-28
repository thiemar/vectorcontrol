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
 * limits. The pins are in app/chip/stm32.h's encoding, for gpio_config; the
 * board's pin table is in board.cpp.
 */


#pragma once

/* The 8 MHz crystal (app/chip/<chip>/system.c) */
#define BOARD_HSE_HZ 8000000u

/*
Flash (512 KiB: sectors of 4 x 16, 64 and 3 x 128 KiB): the µBL bootloader in
sector 0, the parameters in sectors 1-2 and the application in sectors 3-7
(boards/<board>/mubl/board.h). The bootloader never writes the parameters.
*/
#define FLASH_PARAM_ADDRESS 0x08004000

/* Pins **************************************************************************/

/* CAN1 on PB8 (RX) and PB9 (TX) */
#define GPIO_CAN1_RX (GPIO_AF(9) | GPIO_SPEED_FAST | GPIO_PORTB | GPIO_PIN(8))
#define GPIO_CAN1_TX (GPIO_AF(9) | GPIO_SPEED_FAST | GPIO_PORTB | GPIO_PIN(9))

/* TIM1: CH1-3 on PA8-PA10, CH1N-CH3N on PA7, PB0 and PB1 */
#define GPIO_TIM1_CH1 (GPIO_AF(1) | GPIO_SPEED_FAST | GPIO_PORTA | GPIO_PIN(8))
#define GPIO_TIM1_CH2 (GPIO_AF(1) | GPIO_SPEED_FAST | GPIO_PORTA | GPIO_PIN(9))
#define GPIO_TIM1_CH3 (GPIO_AF(1) | GPIO_SPEED_FAST | GPIO_PORTA | GPIO_PIN(10))
#define GPIO_TIM1_CH1N (GPIO_AF(1) | GPIO_SPEED_FAST | GPIO_PORTA | GPIO_PIN(7))
#define GPIO_TIM1_CH2N (GPIO_AF(1) | GPIO_SPEED_FAST | GPIO_PORTB | GPIO_PIN(0))
#define GPIO_TIM1_CH3N (GPIO_AF(1) | GPIO_SPEED_FAST | GPIO_PORTB | GPIO_PIN(1))

/* CURR_SENS1 (PC3, ADC1_IN13), CURR_SENS2 (PC2, ADC2_IN12), VBAT_SENS (PC1, ADC3_IN11) */
#define GPIO_ADC1_IN13 (GPIO_ANALOG | GPIO_PORTC | GPIO_PIN(3))
#define GPIO_ADC2_IN12 (GPIO_ANALOG | GPIO_PORTC | GPIO_PIN(2))
#define GPIO_ADC3_IN11 (GPIO_ANALOG | GPIO_PORTC | GPIO_PIN(1))

/* The DRV8302's open-drain status lines */
#define GPIO_PWRGD (GPIO_INPUT | GPIO_PULLUP | GPIO_PORTC | GPIO_PIN(13))
#define GPIO_OCTW (GPIO_INPUT | GPIO_PULLUP | GPIO_PORTC | GPIO_PIN(14))
#define GPIO_FAULT (GPIO_INPUT | GPIO_PULLUP | GPIO_PORTC | GPIO_PIN(15))

/* The DRV8302's control inputs, and OC_ADJ from DAC1 */
#define GPIO_EN_GATE (GPIO_OUTPUT | GPIO_SPEED_FAST | GPIO_PORTA | GPIO_PIN(5))
#define GPIO_DC_CAL (GPIO_OUTPUT | GPIO_SPEED_FAST | GPIO_PORTA | GPIO_PIN(6))
#define GPIO_GAIN (GPIO_OUTPUT | GPIO_SPEED_FAST | GPIO_PORTB | GPIO_PIN(2))
#define GPIO_OC_ADJ (GPIO_ANALOG | GPIO_PORTA | GPIO_PIN(4))

/************************************************************************************
 * Power stage (app/include/power_stage.h)
 ************************************************************************************/

/* 22.5 kHz PWM, a control step every PWM period (44.4 us) */
#define BOARD_PWM_FREQUENCY_HZ 22500u
#define BOARD_CONTROL_DIV 1u

/*
Two 1 mOhm shunts (phases A and B) and the DRV8302's amplifiers at 10 V/V
(GAIN low) about VREF / 2; 10.4k:660 divider. The amplifiers need 1.5 us to
settle after a low side turns on.
*/
#define BOARD_ADC_VREF_V 3.3f
#define BOARD_CURRENT_A_PER_V 100.0f
#define BOARD_VBUS_V_PER_V float((10400.0 + 660.0) / 660.0)
#define BOARD_ADC_PHASE_A_CHANNEL 13u
#define BOARD_ADC_PHASE_B_CHANNEL 12u
#define BOARD_ADC_VBUS_CHANNEL 11u
#define BOARD_SHUNT_SETTLING_NS 1500u

/* Complementary outputs: TIM1 inserts the dead time */
#define BOARD_DEAD_TIME_NS 800u
#define BOARD_DEAD_TIME_COMP_NS 800u
#define BOARD_DEAD_TIME_BAND_A 0.5f

/*
TIM1 MOE off leaves the six DRV8302 inputs low (pulled down): every FET off,
with EN_GATE still high. A shutdown also drops EN_GATE, which clears a
latched DRV8302 fault; it switches again about 10 ms after EN_GATE rises
(the DRV8302's start-up, not measured on this board).
*/
#define BOARD_CAN_COAST 1
#define BOARD_GATE_WAKE_US 10000u
#define BOARD_GATE_OFF_TO_COAST 0
/* At power-up the earlier firmware gave the DRV8302 100 ms */
#define BOARD_GATE_START_US 100000u

/* DRV8302 overcurrent: OC_ADJ from DAC1 for 100 A through 1 mOhm */
#define BOARD_OC_ADJ_V 0.1f

/* Control core limits (motor_control.h) */
#define BOARD_VBUS_MIN_V 6.0f
#define BOARD_PROBE_MAX_A 20.0f
#define BOARD_PROBE_STILL_A 0.5f
#define BOARD_IDENTIFY_START_FREQUENCY_HZ 2812.5f
#define BOARD_IDENTIFY_MIN_V float(1.0/64.0)
#define BOARD_IDENTIFY_START_V float(1.0/4.0)
#define BOARD_IDENTIFY_MAX_V 2.0f
#define BOARD_IDENTIFY_MIN_I 1.0f
#define BOARD_IDENTIFY_MAX_I 4.0f

/*
Protection limits (see app/include/protection.h). Placeholders until the
board's ratings are confirmed: the bus trip sits below the 55 V the Vbus
divider can measure and the DRV8302's 60 V maximum, and the regenerative
braking limit starts at the bus voltage at boot as before. Overcurrent is
the DRV8302's VDS protection (OC_ADJ).

Temperatures are the MCU's internal sensor (ADC1_IN18), like the other
boards: TEMP_SENS (PC0) is an external sensor of unknown type, which the
earlier firmware converted with the STM32F3 sensor's calibration addresses.
*/
#define BOARD_VBUS_TRIP_V 50.0f
#define BOARD_VBUS_REGEN_MAX_V 50.0f
#define BOARD_TEMP_DERATE_START_DEGC 90.0f
#define BOARD_TEMP_DERATE_END_DEGC 110.0f
#define BOARD_TEMP_DERATE_FLOOR 0.25f

/* board_init and the gate driver hooks (power_stage.h): board.cpp */
