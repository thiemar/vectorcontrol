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

/* GPIO, SysTick and the bounded wait, the same on both families (stm32.h) */

#include "stm32.h"


static void gpio_field_(volatile uint32_t* reg, uint32_t n, uint32_t width, uint32_t value) {
    const uint32_t shift = n * width;
    const uint32_t mask = ((1u << width) - 1u) << shift;
    *reg = (*reg & ~mask) | (value << shift);
}


/*
Every field of the pin is written, the mode last: the alternate function,
type, speed and pull are in place before the pin switches, and an output
drives its starting level from the first cycle
*/
void gpio_config(uint32_t pin) {
    GPIO_TypeDef* const port = gpio_port(pin);
    const uint32_t n = GPIO_PIN_OF(pin);

    if (GPIO_MODE_OF(pin) == GPIO_MODE_OF(GPIO_OUTPUT)) {
        gpio_write(pin, (pin & GPIO_OUTPUT_SET) != 0u);
    }
    gpio_field_(&port->AFR[n >> 3], n & 7u, 4u, GPIO_AF_OF(pin));
    gpio_field_(&port->OTYPER, n, 1u, (pin & GPIO_OPENDRAIN) != 0u ? 1u : 0u);
    gpio_field_(&port->OSPEEDR, n, 2u, GPIO_SPEED_OF(pin));
    gpio_field_(&port->PUPDR, n, 2u, GPIO_PULL_OF(pin));
    gpio_field_(&port->MODER, n, 2u, GPIO_MODE_OF(pin));
}


void systick_start(void) {
    NVIC_SetPriority(SysTick_IRQn, NVIC_PRIORITY_DEFAULT);
    SysTick->LOAD = STM32_HCLK_HZ / 1000u - 1u;
    SysTick->VAL = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;
}


/* About half a second at the 8 or 16 MHz reset clock, a few cycles an iteration */
#define STM32_WAIT_ITERATIONS 1000000u

void stm32_wait_or_reset(const volatile uint32_t* reg, uint32_t mask, uint32_t value) {
    for (uint32_t n = STM32_WAIT_ITERATIONS; (*reg & mask) != value; n--) {
        if (n == 0u) {
            NVIC_SystemReset();
        }
    }
}
