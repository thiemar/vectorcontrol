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
The chip layer's interface: the pin encoding and GPIO, the bounded wait,
SysTick, the clocks and the flash (stm32.c and the family's system.c), with
the vector table and reset handler in startup.c.

The registers and the core come from CMSIS, through the family's chip.h:
ST's device header (third_party/cmsis-device-f3 or cmsis-device-f4, for
the board's VC_DEVICE, such as STM32F302x8) and Arm's Cortex-M4 core
(third_party/CMSIS_6), so a register is TIM1->CCR1 and an interrupt is
NVIC_EnableIRQ(CAN1_RX0_IRQn). The reference manuals are RM0365
(STM32F302x6/8) and RM0390 (STM32F446).
*/

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "chip.h"

#ifdef __cplusplus
extern "C" {
#endif


/*
Priorities for NVIC_SetPriority (four bits on both families): the control
interrupt at the highest, everything else at the default, so it preempts
the CAN receive interrupts and SysTick.
*/
#define NVIC_PRIORITY_HIGHEST 0u
#define NVIC_PRIORITY_DEFAULT 8u

/* A vector table index, from a CMSIS interrupt number */
#define STM32_VECTOR(irqn) (16 + (irqn))


/* ---- GPIO ---------------------------------------------------------------- */

/*
A pin and its configuration in one word, for gpio_config: port and number,
mode, output type, speed (the OSPEEDR value, whose meaning depends on the
family: chip.h), pull, alternate function and the level an output starts
at. For example (GPIO_AF(9) | GPIO_SPEED_MEDIUM | GPIO_PORTA | GPIO_PIN(12)).
*/
#define GPIO_PIN(n) ((uint32_t)(n))             /* 0-15 */
#define GPIO_PORTA (0u << 4)
#define GPIO_PORTB (1u << 4)
#define GPIO_PORTC (2u << 4)
#define GPIO_PORTD (3u << 4)
#define GPIO_INPUT (0u << 8)                    /* MODER values */
#define GPIO_OUTPUT (1u << 8)
#define GPIO_AF(n) ((2u << 8) | ((uint32_t)(n) << 16))
#define GPIO_ANALOG (3u << 8)
#define GPIO_OPENDRAIN (1u << 10)
#define GPIO_SPEED_LOW (0u << 11)
#define GPIO_SPEED_MEDIUM (1u << 11)
#define GPIO_SPEED_FAST (2u << 11)
#define GPIO_SPEED_HIGH (3u << 11)
#define GPIO_PULLUP (1u << 13)
#define GPIO_PULLDOWN (2u << 13)
#define GPIO_OUTPUT_SET (1u << 20)              /* an output starts high */

#define GPIO_PIN_OF(pin) ((pin) & 0xfu)
#define GPIO_PORT_OF(pin) (((pin) >> 4) & 0xfu)
#define GPIO_MODE_OF(pin) (((pin) >> 8) & 3u)
#define GPIO_SPEED_OF(pin) (((pin) >> 11) & 3u)
#define GPIO_PULL_OF(pin) (((pin) >> 13) & 3u)
#define GPIO_AF_OF(pin) (((pin) >> 16) & 0xfu)

/* The pin's port: the ports follow GPIOA every 0x400 on both families */
static inline GPIO_TypeDef* gpio_port(uint32_t pin) {
    return (GPIO_TypeDef*)(GPIOA_BASE + 0x400u * GPIO_PORT_OF(pin));
}

/* Configure a pin; an output's level is set before it drives */
void gpio_config(uint32_t pin);

static inline void gpio_write(uint32_t pin, bool level) {
    gpio_port(pin)->BSRR = 1u << (GPIO_PIN_OF(pin) + (level ? 0u : 16u));
}

static inline bool gpio_read(uint32_t pin) {
    return ((gpio_port(pin)->IDR >> GPIO_PIN_OF(pin)) & 1u) != 0u;
}


/* ---- Core and clocks (stm32.c, the family's system.c) -------------------- */

/* SysTick at 1 kHz from HCLK, at the default priority (its vector: stm32_systick) */
void systick_start(void);

/*
A register's bits under mask reaching value within a bounded wait (about
half a second at the reset clock), or a reset
*/
void stm32_wait_or_reset(const volatile uint32_t* reg, uint32_t mask, uint32_t value);

/*
The family's clocks, from the 8 MHz crystal, and every GPIO port's clock
(system.c). Called by the reset handler with the chip as µBL leaves it: the
reset clock configuration. A crystal that does not start resets the chip,
which then stays in µBL after a few attempts.
*/
void clock_init(void);

/*
Flash (system.c), each operation unlocking the controller, checking its
error flags and locking it again. flash_erase erases the page or sector
starting at addr; flash_write programs size bytes (half-words, an odd last
byte padded with 0xff) into erased flash at an even addr. Both return false
on an error or a bad address. The flash stalls every fetch while it works.
*/
bool flash_erase(uint32_t addr);
bool flash_write(uint32_t addr, const void* data, size_t size);


#ifdef __cplusplus
}
#endif
