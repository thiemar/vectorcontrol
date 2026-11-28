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
The chip support the firmware uses, and nothing more: register access, the
Cortex-M4 core registers, the peripherals the STM32F302 and the STM32F446
share (bxCAN, TIM1, DAC, IWDG, DBGMCU), the pin encoding, and the start-up,
GPIO, NVIC, SysTick, reset and flash functions (startup.c, stm32.c and the
family's system.c). The family's own registers, interrupts and clocks are in
app/chip/<chip>/chip.h.

A register is an address, read and written with getreg32 and putreg32 (a
host build may define its own). Addresses have no integer suffix, so the
fault handler's assembly can use them (startup.c). The names follow the
reference manuals: RM0365 (STM32F302x6/8) and RM0390 (STM32F446).
*/

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifndef getreg32
#define getreg32(a) (*(volatile uint32_t*)(uintptr_t)(a))
#define putreg32(v, a) (*(volatile uint32_t*)(uintptr_t)(a) = (v))
#define putreg16(v, a) (*(volatile uint16_t*)(uintptr_t)(a) = (v))
#endif

#include "chip.h"

#ifdef __cplusplus
extern "C" {
#endif


/* ---- Cortex-M4 core (ARMv7-M Architecture Reference Manual) ------------- */

#define NVIC_ISER(n) (0xe000e100 + 4 * (n))     /* set-enable, 32 lines a word */
#define NVIC_IPR(n) (0xe000e400 + 4 * (n))      /* priority, 4 lines a word */
#define SCB_VTOR 0xe000ed08
#define SCB_AIRCR 0xe000ed0c
#define SCB_SHPR3 0xe000ed20                    /* PendSV and SysTick priority */
#define SCB_CPACR 0xe000ed88
#define SYST_CSR 0xe000e010
#define SYST_RVR 0xe000e014
#define SYST_CVR 0xe000e018

#define SCB_AIRCR_VECTKEY (0x5fau << 16)
#define SCB_AIRCR_PRIGROUP_MASK (7u << 8)
#define SCB_AIRCR_SYSRESETREQ (1u << 2)
#define SCB_CPACR_CP10_CP11_FULL (0xfu << 20)   /* the FPU */
#define SYST_CSR_ENABLE (1u << 0)
#define SYST_CSR_TICKINT (1u << 1)
#define SYST_CSR_CLKSOURCE (1u << 2)            /* HCLK */

/*
Priorities (four bits, in the top of the byte): the control interrupt at the
highest, everything else at the default, so it preempts the CAN receive
interrupts and SysTick.
*/
#define NVIC_PRIORITY_HIGHEST 0x00u
#define NVIC_PRIORITY_DEFAULT 0x80u

/* The first interrupt line's exception number: STM32_IRQ_* count from here */
#define STM32_IRQ_FIRST 16
#define STM32_IRQ_SYSTICK 15


/* ---- DBGMCU, IWDG, DAC (same addresses on both families) ---------------- */

#define STM32_DBGMCU_APB1_FZ 0xe0042008
#define DBGMCU_APB1_IWDGSTOP (1u << 12)

#define STM32_IWDG_BASE 0x40003000
#define STM32_IWDG_KR (STM32_IWDG_BASE + 0x00)
#define STM32_IWDG_PR (STM32_IWDG_BASE + 0x04)
#define STM32_IWDG_RLR (STM32_IWDG_BASE + 0x08)
#define STM32_IWDG_SR (STM32_IWDG_BASE + 0x0c)
#define IWDG_KR_KEY_RELOAD 0xaaaau
#define IWDG_KR_KEY_ENABLE 0x5555u              /* write access to PR and RLR */
#define IWDG_KR_KEY_START 0xccccu

#define STM32_DAC_BASE 0x40007400
#define STM32_DAC_CR (STM32_DAC_BASE + 0x00)
#define STM32_DAC_DHR12R1 (STM32_DAC_BASE + 0x08)
#define DAC_CR_EN1 (1u << 0)


/* ---- bxCAN: CAN1 (the same peripheral and address on both families) ----- */

#define STM32_CAN1_BASE 0x40006400
#define STM32_CAN1_MCR (STM32_CAN1_BASE + 0x000)
#define STM32_CAN1_MSR (STM32_CAN1_BASE + 0x004)
#define STM32_CAN1_TSR (STM32_CAN1_BASE + 0x008)
#define STM32_CAN1_RF0R (STM32_CAN1_BASE + 0x00c)
#define STM32_CAN1_RF1R (STM32_CAN1_BASE + 0x010)
#define STM32_CAN1_IER (STM32_CAN1_BASE + 0x014)
#define STM32_CAN1_ESR (STM32_CAN1_BASE + 0x018)
#define STM32_CAN1_BTR (STM32_CAN1_BASE + 0x01c)
/* Transmit mailbox m (0-2) and receive FIFO m (0-1) */
#define STM32_CAN1_TIR(m) (STM32_CAN1_BASE + 0x180 + ((m) << 4))
#define STM32_CAN1_TDTR(m) (STM32_CAN1_BASE + 0x184 + ((m) << 4))
#define STM32_CAN1_TDLR(m) (STM32_CAN1_BASE + 0x188 + ((m) << 4))
#define STM32_CAN1_TDHR(m) (STM32_CAN1_BASE + 0x18c + ((m) << 4))
#define STM32_CAN1_RIR(m) (STM32_CAN1_BASE + 0x1b0 + ((m) << 4))
#define STM32_CAN1_RDTR(m) (STM32_CAN1_BASE + 0x1b4 + ((m) << 4))
#define STM32_CAN1_RDLR(m) (STM32_CAN1_BASE + 0x1b8 + ((m) << 4))
#define STM32_CAN1_RDHR(m) (STM32_CAN1_BASE + 0x1bc + ((m) << 4))
/* Filters: bank b, register i (1 or 2) */
#define STM32_CAN1_FMR (STM32_CAN1_BASE + 0x200)
#define STM32_CAN1_FM1R (STM32_CAN1_BASE + 0x204)
#define STM32_CAN1_FS1R (STM32_CAN1_BASE + 0x20c)
#define STM32_CAN1_FFA1R (STM32_CAN1_BASE + 0x214)
#define STM32_CAN1_FA1R (STM32_CAN1_BASE + 0x21c)
#define STM32_CAN1_FIR(b, i) (STM32_CAN1_BASE + 0x240 + ((b) << 3) + (((i) - 1) << 2))

#define CAN_MCR_INRQ (1u << 0)
#define CAN_MCR_TXFP (1u << 2)
#define CAN_MCR_AWUM (1u << 5)
#define CAN_MCR_ABOM (1u << 6)
#define CAN_MCR_DBF (1u << 16)
#define CAN_MSR_INAK (1u << 0)
#define CAN_TSR_TME0 (1u << 26)
#define CAN_TSR_TME1 (1u << 27)
#define CAN_TSR_TME2 (1u << 28)
#define CAN_RFR_FMP_MASK (3u << 0)
#define CAN_RFR_FOVR (1u << 4)
#define CAN_RFR_RFOM (1u << 5)
#define CAN_IER_FMPIE0 (1u << 1)
#define CAN_IER_FMPIE1 (1u << 4)
#define CAN_ESR_LEC_MASK (7u << 4)
#define CAN_TIR_TXRQ (1u << 0)
#define CAN_TIR_IDE (1u << 2)
#define CAN_TIR_EXID_SHIFT 3
#define CAN_TDTR_DLC_MASK 0xfu
#define CAN_RIR_IDE (1u << 2)
#define CAN_RIR_EXID_SHIFT 3
#define CAN_RIR_EXID_MASK (0x1fffffffu << CAN_RIR_EXID_SHIFT)
#define CAN_RDTR_DLC_SHIFT 0
#define CAN_RDTR_DLC_MASK (0xfu << CAN_RDTR_DLC_SHIFT)
#define CAN_FMR_FINIT (1u << 0)


/* ---- TIM1, the advanced-control timer (STM32_TIM1_BASE: chip.h) --------- */

#define STM32_TIM1_CR1 (STM32_TIM1_BASE + 0x00)
#define STM32_TIM1_CR2 (STM32_TIM1_BASE + 0x04)
#define STM32_TIM1_SR (STM32_TIM1_BASE + 0x10)
#define STM32_TIM1_EGR (STM32_TIM1_BASE + 0x14)
#define STM32_TIM1_CCMR1 (STM32_TIM1_BASE + 0x18)
#define STM32_TIM1_CCMR2 (STM32_TIM1_BASE + 0x1c)
#define STM32_TIM1_CCER (STM32_TIM1_BASE + 0x20)
#define STM32_TIM1_PSC (STM32_TIM1_BASE + 0x28)
#define STM32_TIM1_ARR (STM32_TIM1_BASE + 0x2c)
#define STM32_TIM1_RCR (STM32_TIM1_BASE + 0x30)
#define STM32_TIM1_CCR1 (STM32_TIM1_BASE + 0x34)
#define STM32_TIM1_CCR2 (STM32_TIM1_BASE + 0x38)
#define STM32_TIM1_CCR3 (STM32_TIM1_BASE + 0x3c)
#define STM32_TIM1_CCR4 (STM32_TIM1_BASE + 0x40)
#define STM32_TIM1_BDTR (STM32_TIM1_BASE + 0x44)

#define ATIM_CR1_CEN (1u << 0)
#define ATIM_CR1_CENTER1 (1u << 5)              /* centre-aligned mode 1 */
#define ATIM_CR1_2TCKINT (1u << 8)              /* CKD: tDTS = 2 tCK_INT */
#define ATIM_CR2_MMS_UPDATE (2u << 4)           /* TRGO on the update event */
#define ATIM_SR_UIF (1u << 0)
#define ATIM_EGR_UG (1u << 0)
#define ATIM_CCMR_MODE_PWM1 6u                  /* OCxM values */
#define ATIM_CCMR_MODE_PWM2 7u
#define ATIM_CCMR1_OC1PE (1u << 3)
#define ATIM_CCMR1_OC1M_SHIFT 4
#define ATIM_CCMR1_OC2PE (1u << 11)
#define ATIM_CCMR1_OC2M_SHIFT 12
#define ATIM_CCMR2_OC3PE (1u << 3)
#define ATIM_CCMR2_OC3M_SHIFT 4
#define ATIM_CCMR2_OC4PE (1u << 11)
#define ATIM_CCMR2_OC4M_SHIFT 12
#define ATIM_CCER_CC1E (1u << 0)
#define ATIM_CCER_CC1NE (1u << 2)
#define ATIM_CCER_CC2E (1u << 4)
#define ATIM_CCER_CC2NE (1u << 6)
#define ATIM_CCER_CC3E (1u << 8)
#define ATIM_CCER_CC3NE (1u << 10)
#define ATIM_CCER_CC4E (1u << 12)
#define ATIM_BDTR_MOE (1u << 15)


/* ---- GPIO (STM32_GPIO_BASE(port): chip.h) -------------------------------- */

#define GPIO_MODER 0x00
#define GPIO_OTYPER 0x04
#define GPIO_OSPEEDR 0x08
#define GPIO_PUPDR 0x0c
#define GPIO_IDR 0x10
#define GPIO_BSRR 0x18
#define GPIO_AFRL 0x20                          /* AFRH follows */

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

/* Configure a pin; an output's level is set before it drives */
void gpio_config(uint32_t pin);

static inline void gpio_write(uint32_t pin, bool level) {
    putreg32(1u << (GPIO_PIN_OF(pin) + (level ? 0u : 16u)),
             STM32_GPIO_BASE(GPIO_PORT_OF(pin)) + GPIO_BSRR);
}

static inline bool gpio_read(uint32_t pin) {
    return ((getreg32(STM32_GPIO_BASE(GPIO_PORT_OF(pin)) + GPIO_IDR) >>
             GPIO_PIN_OF(pin)) & 1u) != 0u;
}


/* ---- Core functions (stm32.c, the family's system.c) --------------------- */

static inline void irq_disable(void) {
#if defined(__arm__)
    __asm volatile("cpsid i" ::: "memory");
#endif
}

static inline void irq_enable(void) {
#if defined(__arm__)
    __asm volatile("cpsie i" ::: "memory");
#endif
}

/* An interrupt line, by its exception number (STM32_IRQ_*) */
void nvic_enable(uint32_t irq);
void nvic_priority(uint32_t irq, uint32_t priority);

/* SysTick at 1 kHz from HCLK, at the default priority (its vector: stm32_systick) */
void systick_start(void);

/* Reset the chip, keeping the priority grouping */
void system_reset(void) __attribute__((noreturn));

/*
A register's bits under mask reaching value within a bounded wait (about
half a second at the reset clock), or a reset
*/
void stm32_wait_or_reset(uint32_t reg, uint32_t mask, uint32_t value);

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
