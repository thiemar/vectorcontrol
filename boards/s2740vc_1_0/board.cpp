/*
Copyright (C) 2014-2026 Thiemar Pty Ltd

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
Sapog S2740VC 1.0: board_init and the gate driver hooks (power_stage.h).
Single-input gate drivers with no configuration and no fault output, so
the hooks do nothing; the phase overcurrent trip is the drive's
(BOARD_PHASE_CURRENT_TRIP_A).
*/

#include <cstdint>
#include <stm32.h>
#include <stm32_dac.h>
#include "power_stage.h"

/*
S2740VC 1.0 pin definitions - STM32F302K8

PIN   PORT   NUMBER    FUNCTION
  1      -        -    VDD1
  2      F        0    OSC_IN
  3      F        1    -
  4      -        -    NRST - debug access
  5      -        -    VDDA
  6      -        -    VSSA
  7      A        0    ADC1_IN1 - Phase A current sense
  8      A        1    ADC1_IN2 - Phase B current sense
  9      A        2    ADC1_IN3 - Phase C current sense
 10      A        3    ADC1_IN4 - VSENSE
 11      A        4    DAC1_OUT1 - Vref
 12      A        5    -
 13      A        6    -
 14      A        7    -
 15      B        0    -
 16      -        -    VSS2
 17      -        -    VDD2
 18      A        8    TIM1_CH1 - Phase A PWM
 19      A        9    TIM1_CH2 - Phase B PWM
 20      A       10    TIM1_CH3 - Phase C PWM
 21      A       11    CAN_RX
 22      A       12    CAN_TX
 23      A       13    SWDIO - debug access
 24      A       14    SWCLK - debug access
 25      A       15    -
 26      B        3    TRACESWO - debug access
 27      B        4    -
 28      B        5    -
 29      B        6    /CAN_SILENT
 30      B        7    -
 31      -        -    BOOT0
 32      -        -    VSS1
*/

void board_init(void) {
    putreg32(getreg32(STM32_RCC_AHBENR) | RCC_AHBENR_IOPAEN |
             RCC_AHBENR_IOPBEN | RCC_AHBENR_ADC12EN, STM32_RCC_AHBENR);
    putreg32(getreg32(STM32_RCC_APB1ENR) | RCC_APB1ENR_CAN1EN |
             RCC_APB1ENR_DACEN, STM32_RCC_APB1ENR);
    putreg32(getreg32(STM32_RCC_APB2ENR) | RCC_APB2ENR_TIM1EN |
             RCC_APB2ENR_SYSCFGEN, STM32_RCC_APB2ENR);

    /* CAN from reset; can_init sets it up at the bootloader's bit rate */
    putreg32(getreg32(STM32_RCC_APB1RSTR) | RCC_APB1RSTR_CAN1RST,
             STM32_RCC_APB1RSTR);
    putreg32(getreg32(STM32_RCC_APB1RSTR) & ~RCC_APB1RSTR_CAN1RST,
             STM32_RCC_APB1RSTR);
    stm32_configgpio(GPIO_CAN_RX_2);
    stm32_configgpio(GPIO_CAN_TX_2);
    stm32_configgpio(GPIO_CAN_SILENT);

    /*
    TIM1's outputs: not driven until the drive sets MOE, so the gate
    driver inputs float (every switch off) as they did as inputs
    */
    stm32_configgpio(GPIO_PWMA_ENABLED);
    stm32_configgpio(GPIO_PWMB_ENABLED);
    stm32_configgpio(GPIO_PWMC_ENABLED);

    stm32_configgpio(GPIO_ADC1_CH1);
    stm32_configgpio(GPIO_ADC1_CH2);
    stm32_configgpio(GPIO_ADC1_CH3);
    stm32_configgpio(GPIO_ADC1_CH4);

    /* The shunt amplifiers' reference: DAC1 at mid-scale (1.65 V) */
    stm32_configgpio(GPIO_DAC1_OUT);
    putreg32(DAC_CR_EN, STM32_DAC_CR);
    putreg32(0x800u, STM32_DAC_DHR12R1);
}


void board_gate_init(void) {
}


void board_gate_enable(bool __attribute__((unused)) on) {
}


void board_gate_poll(struct gate_status_t& out) {
    out.fault = 0u;
    out.warning = 0u;
}


void board_gate_clear(void) {
}
