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

/* GPIO, NVIC, SysTick and reset, the same on both families (stm32.h) */

#include "stm32.h"


static void gpio_field_(uint32_t reg, uint32_t n, uint32_t width, uint32_t value) {
    const uint32_t shift = n * width;
    const uint32_t mask = ((1u << width) - 1u) << shift;
    putreg32((getreg32(reg) & ~mask) | (value << shift), reg);
}


/*
Every field of the pin is written, the mode last: the alternate function,
type, speed and pull are in place before the pin switches, and an output
drives its starting level from the first cycle
*/
void gpio_config(uint32_t pin) {
    const uint32_t base = STM32_GPIO_BASE(GPIO_PORT_OF(pin));
    const uint32_t n = GPIO_PIN_OF(pin);

    if (GPIO_MODE_OF(pin) == GPIO_MODE_OF(GPIO_OUTPUT)) {
        gpio_write(pin, (pin & GPIO_OUTPUT_SET) != 0u);
    }
    gpio_field_(base + GPIO_AFRL + (n >= 8u ? 4u : 0u), n & 7u, 4u, GPIO_AF_OF(pin));
    gpio_field_(base + GPIO_OTYPER, n, 1u, (pin & GPIO_OPENDRAIN) != 0u ? 1u : 0u);
    gpio_field_(base + GPIO_OSPEEDR, n, 2u, GPIO_SPEED_OF(pin));
    gpio_field_(base + GPIO_PUPDR, n, 2u, GPIO_PULL_OF(pin));
    gpio_field_(base + GPIO_MODER, n, 2u, GPIO_MODE_OF(pin));
}


void nvic_enable(uint32_t irq) {
    const uint32_t line = irq - STM32_IRQ_FIRST;
    putreg32(1u << (line & 31u), NVIC_ISER(line >> 5));
}


void nvic_priority(uint32_t irq, uint32_t priority) {
    const uint32_t line = irq - STM32_IRQ_FIRST;
    const uint32_t reg = NVIC_IPR(line >> 2);
    const uint32_t shift = (line & 3u) * 8u;
    putreg32((getreg32(reg) & ~(0xffu << shift)) | ((priority & 0xffu) << shift), reg);
}


void systick_start(void) {
    putreg32((getreg32(SCB_SHPR3) & 0x00ffffffu) | (NVIC_PRIORITY_DEFAULT << 24), SCB_SHPR3);
    putreg32(STM32_HCLK_HZ / 1000u - 1u, SYST_RVR);
    putreg32(0u, SYST_CVR);
    putreg32(SYST_CSR_CLKSOURCE | SYST_CSR_TICKINT | SYST_CSR_ENABLE, SYST_CSR);
}


void system_reset(void) {
    putreg32(SCB_AIRCR_VECTKEY | (getreg32(SCB_AIRCR) & SCB_AIRCR_PRIGROUP_MASK) |
             SCB_AIRCR_SYSRESETREQ, SCB_AIRCR);
#if defined(__arm__)
    __asm volatile("dsb" ::: "memory");
    for (;;) {
    }
#else
    __builtin_trap();
#endif
}


/* About half a second at the 8 or 16 MHz reset clock, a few cycles an iteration */
#define STM32_WAIT_ITERATIONS 1000000u

void stm32_wait_or_reset(uint32_t reg, uint32_t mask, uint32_t value) {
    for (uint32_t n = STM32_WAIT_ITERATIONS; (getreg32(reg) & mask) != value; n--) {
        if (n == 0u) {
            system_reset();
        }
    }
}
