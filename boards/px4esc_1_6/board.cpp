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
PX4ESC 1.6: board_init and the gate driver hooks (power_stage.h). A DRV8302
with EN_GATE, its overcurrent threshold from DAC1 (OC_ADJ), and two open-
drain status lines: nFAULT (a latched shutdown, cleared by EN_GATE low) and
nOCTW (overcurrent or overtemperature warning).
*/

#include <cstdint>
#include <stm32.h>
#include "drive.h"
#include "power_stage.h"

/*
PX4ESC 1.6 board pin definitions - STM32F446RE

PIN   PORT   NUMBER    FUNCTION
  1      -        -    VBAT
  2      C       13    GPIN - PWRGD
  3      C       14    GPIN - OCTW
  4      C       15    GPIN - FAULT
  5      H        0    OSC_IN
  6      H        1    OSC_OUT
  7      -        -    NRST
  8      C        0    ADC - TEMP_SENS
  9      C        1    ADC - VBAT_SENS
 10      C        2    ADC - CURR_SENS2
 11      C        3    ADC - CURR_SENS1
 12      -        -    VSSA
 13      -        -    VDDA
 14      A        0    ADC - SENS_A
 15      A        1    ADC - SENS_B
 16      A        2    ADC - SENS_C
 17      A        3    GPIN - RC_PWM
 18      -        -    VSS
 19      -        -    VDD
 20      A        4    GPOUT - OC_ADJ
 21      A        5    GPOUT - EN_GATE
 22      A        6    GPOUT - DC_CAL
 23      A        7    TIM1_CH1N
 24      C        4    -
 25      C        5    GPIN - DBG_RX
 26      B        0    TIM1_CH2N
 27      B        1    TIM1_CH3N
 28      B        2    GPOUT - GAIN
 29      B       10    GPOUT - DBG_TX
 30      -        -    VCAP1
 31      -        -    VSS
 32      -        -    VDD
 33      B       12    -
 34      B       13    -
 35      B       14    -
 36      B       15    -
 37      C        6    GPOUT - RPM
 38      C        7    LED_RED
 39      C        8    LED_GREEN
 40      C        9    LED_BLUE
 41      A        8    TIM1_CH1
 42      A        9    TIM1_CH2
 43      A       10    TIM1_CH3
 44      A       11    USB_DM
 45      A       12    USB_DP
 46      A       13    SWDIO - debug access
 47      -        -    VSS
 48      -        -    VDD
 49      A       14    SWCLK - debug access
 50      A       15    -
 51      C       10    -
 52      C       11    -
 53      C       12    GPIO - TP4
 54      D        2    GPIO - TP1
 55      B        3    GPIO - TP2
 56      B        4    GPIO - TP3
 57      B        5    CAN2_RX
 58      B        6    CAN2_TX
 59      B        7    -
 60      -        -    BOOT0
 61      B        8    CAN1_RX
 62      B        9    CAN1_TX
 63      -        -    VSS
 64      -        -    VDD
*/

static uint32_t fault_;


void board_init(void) {
    putreg32(getreg32(STM32_RCC_APB1ENR) | RCC_APB1ENR_CAN1EN |
             RCC_APB1ENR_DACEN, STM32_RCC_APB1ENR);
    putreg32(getreg32(STM32_RCC_APB2ENR) | RCC_APB2ENR_TIM1EN |
             RCC_APB2ENR_ADC1EN | RCC_APB2ENR_ADC2EN | RCC_APB2ENR_ADC3EN,
             STM32_RCC_APB2ENR);

    /* CAN from reset; can_init sets it up at the bootloader's bit rate */
    putreg32(getreg32(STM32_RCC_APB1RSTR) | RCC_APB1RSTR_CAN1RST,
             STM32_RCC_APB1RSTR);
    putreg32(getreg32(STM32_RCC_APB1RSTR) & ~RCC_APB1RSTR_CAN1RST,
             STM32_RCC_APB1RSTR);
    gpio_config(GPIO_CAN1_RX);
    gpio_config(GPIO_CAN1_TX);

    /*
    TIM1's high and low outputs: not driven until the drive sets MOE, so the
    DRV8302's inputs are pulled low (every FET off)
    */
    gpio_config(GPIO_TIM1_CH1);
    gpio_config(GPIO_TIM1_CH2);
    gpio_config(GPIO_TIM1_CH3);
    gpio_config(GPIO_TIM1_CH1N);
    gpio_config(GPIO_TIM1_CH2N);
    gpio_config(GPIO_TIM1_CH3N);

    /* Shunts A (PC3) and B (PC2), and the bus voltage (PC1) */
    gpio_config(GPIO_ADC1_IN13);
    gpio_config(GPIO_ADC2_IN12);
    gpio_config(GPIO_ADC3_IN11);

    gpio_config(GPIO_PWRGD);
    gpio_config(GPIO_OCTW);
    gpio_config(GPIO_FAULT);

    /*
    EN_GATE low until the drive enables it; the amplifiers at 10 V/V (GAIN
    low), not shorted for calibration (DC_CAL low)
    */
    gpio_config(GPIO_EN_GATE);
    gpio_config(GPIO_DC_CAL);
    gpio_config(GPIO_GAIN);

    /* OC_ADJ: the DRV8302's VDS overcurrent threshold */
    gpio_config(GPIO_OC_ADJ);
    putreg32(DAC_CR_EN1, STM32_DAC_CR);
    putreg32(uint32_t(BOARD_OC_ADJ_V / BOARD_ADC_VREF_V * 4096.0f + 0.5f),
             STM32_DAC_DHR12R1);
}


void board_gate_init(void) {
    fault_ = 0u;
}


void board_gate_enable(bool on) {
    gpio_write(GPIO_EN_GATE, on);
}


/* The status lines mean something only while the DRV8302 is awake */
void board_gate_poll(struct gate_status_t& out) {
    const uint32_t awake = drive_gate_awake();
    out.warning = 0u;
    if (awake) {
        const bool fault = !gpio_read(GPIO_FAULT);
        const bool warning = !gpio_read(GPIO_OCTW);
        if (drive_gate_awake() == awake) {
            if (fault && !fault_) {
                fault_ = BOARD_FAULT_DRV8302;
            }
            out.warning = warning ? BOARD_WARNING_DRV8302 : 0u;
        }
    }
    out.fault = fault_;
}


/*
The shutdown that followed the fault took EN_GATE low, which clears the
DRV8302's latch; if the fault is still there it shows again once awake
*/
void board_gate_clear(void) {
    fault_ = 0u;
}
