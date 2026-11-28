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
Thiemar miniquad 1.0: board_init and the gate driver hooks (power_stage.h).
A DRV8305 on SPI3 in 3-input mode with EN_GATE on PB7: with MOE off its
INHx inputs read low, which holds the low sides on, so the bridge coasts
only with EN_GATE low (BOARD_GATE_OFF_TO_COAST). The DRV8305 is configured
again after each wake (drv8305.h).
*/

#include <cstdint>
#include <stm32.h>
#include "drive.h"
#include "power_stage.h"
#include "drv8305.h"
#include "drv8305_spi.h"
#include "drv8305_settings.h"


static Drv8305Gate gate_(drv8305_miniquad_1_0_settings, drv8305_spi_read,
                         drv8305_spi_write, drive_gate_awake);


void board_init(void) {
    putreg32(getreg32(STM32_RCC_AHBENR) | RCC_AHBENR_IOPAEN |
             RCC_AHBENR_IOPBEN | RCC_AHBENR_ADC12EN, STM32_RCC_AHBENR);
    putreg32(getreg32(STM32_RCC_APB1ENR) | RCC_APB1ENR_CAN1EN |
             RCC_APB1ENR_SPI3EN, STM32_RCC_APB1ENR);
    putreg32(getreg32(STM32_RCC_APB2ENR) | RCC_APB2ENR_TIM1EN |
             RCC_APB2ENR_SYSCFGEN, STM32_RCC_APB2ENR);

    /* CAN from reset; can_init sets it up at the bootloader's bit rate */
    putreg32(getreg32(STM32_RCC_APB1RSTR) | RCC_APB1RSTR_CAN1RST,
             STM32_RCC_APB1RSTR);
    putreg32(getreg32(STM32_RCC_APB1RSTR) & ~RCC_APB1RSTR_CAN1RST,
             STM32_RCC_APB1RSTR);
    stm32_configgpio(GPIO_CAN_RX_2);
    stm32_configgpio(GPIO_CAN_TX_2_OPENDRAIN);

    /* The DRV8305 disabled until the drive enables it */
    stm32_configgpio(GPIO_EN_GATE);

    stm32_configgpio(GPIO_SPI3_SCK_1);
    stm32_configgpio(GPIO_SPI3_MISO_1);
    stm32_configgpio(GPIO_SPI3_MOSI_1);
    stm32_configgpio(GPIO_DRV_CS);
    drv8305_spi_init();

    /* TIM1's outputs: not driven until the drive sets MOE */
    stm32_configgpio(GPIO_PWMA_ENABLED);
    stm32_configgpio(GPIO_PWMB_ENABLED);
    stm32_configgpio(GPIO_PWMC_ENABLED);

    stm32_configgpio(GPIO_ADC1_CH1);
    stm32_configgpio(GPIO_ADC1_CH2);
    stm32_configgpio(GPIO_ADC1_CH3);
    stm32_configgpio(GPIO_ADC1_CH4);
}


void board_gate_init(void) {
    gate_.configure();
}


void board_gate_enable(bool on) {
    stm32_gpiowrite(GPIO_EN_GATE, on);
}


void board_gate_poll(struct gate_status_t& out) {
    gate_.poll(out);
}


void board_gate_clear(void) {
    gate_.clear();
}
