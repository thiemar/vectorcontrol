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
The application's vector table, its reset handler and its fault handler.

µBL starts the application with the chip in its reset configuration, the
vector table pointed at this one, and the stack pointer from its first
entry. The reset handler enables the FPU, sets up the clocks, zeroes .bss,
copies .data, runs the static constructors and calls main.
*/

#include <stddef.h>
#include <stdint.h>
#include "stm32.h"

#define APP_STR_(x) #x
#define APP_STR(x) APP_STR_(x)

_Static_assert(STM32_TIM1_BDTR_ADDR == TIM1_BASE + offsetof(TIM_TypeDef, BDTR),
               "the fault handler's TIM1 BDTR address");

/* app.ld */
extern uint32_t __stack;
extern uint32_t _sbss, _ebss, _sdata, _edata, _eronly;
extern void (*const __init_array_start[])(void);
extern void (*const __init_array_end[])(void);

int main(void);

/* hal.cpp: switches the board's gate drive off and waits for the watchdog */
void hal_fault_stop(void) __attribute__((noreturn));

/* The handlers: hal.cpp, can.cpp and the chip drive */
void stm32_systick(void);
void stm32_can1rx0(void);
void stm32_can1rx1(void);
void STM32_DRIVE_ISR(void);


/*
Every fault and unused vector lands here. The handler must work whatever
state the fault left behind, including a corrupted stack, so it touches no
memory first: interrupts off, TIM1 BDTR cleared (MOE off, so the timer stops
driving the bridge), the stack pointer reset, and only then the board's gate
drive shutdown in C (tools/check_fault_vectors.py checks the table).
*/
void __attribute__((naked, noreturn, used)) app_unhandled_vector(void) {
    __asm volatile (
        "cpsid i\n\t"
        "ldr r0, =" APP_STR(STM32_TIM1_BDTR_ADDR) "\n\t"
        "movs r1, #0\n\t"
        "str r1, [r0]\n\t"
        "ldr r0, =__stack\n\t"
        "mov sp, r0\n\t"
        "b hal_fault_stop\n\t"
        ".ltorg\n\t"
    );
}


void __attribute__((noreturn, used)) app_reset(void);


typedef void (*const vector_t)(void);

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Woverride-init"

/* Every entry but the stack, the reset handler and the four handlers is the fault handler */
__attribute__((section(".app_vectors"), used))
vector_t app_vectors[STM32_VECTOR_COUNT] = {
    [0 ... STM32_VECTOR_COUNT - 1] = app_unhandled_vector,
    [0] = (vector_t)&__stack,
    [1] = app_reset,
    [STM32_VECTOR(SysTick_IRQn)] = stm32_systick,
    [STM32_VECTOR(STM32_IRQ_DRIVE)] = STM32_DRIVE_ISR,
    [STM32_VECTOR(STM32_IRQ_CAN_RX0)] = stm32_can1rx0,
    [STM32_VECTOR(STM32_IRQ_CAN_RX1)] = stm32_can1rx1,
};

#pragma GCC diagnostic pop


void app_reset(void) {
    SCB->VTOR = (uint32_t)(uintptr_t)app_vectors;

    /* The FPU (CP10 and CP11, full access), before any floating-point instruction */
    SCB->CPACR |= (3u << 20) | (3u << 22);
    __DSB();
    __ISB();

    clock_init();

    for (uint32_t* d = &_sbss; d < &_ebss;) {
        *d++ = 0u;
    }
    const uint32_t* s = &_eronly;
    for (uint32_t* d = &_sdata; d < &_edata;) {
        *d++ = *s++;
    }
    for (void (*const* f)(void) = __init_array_start; f < __init_array_end; f++) {
        (*f)();
    }

    (void)main();
    for (;;) {
    }
}
