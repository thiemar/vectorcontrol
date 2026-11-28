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


#include <cstdint>
#include <cstring>
#include <stm32.h>
#include <irq.h>
#include <up_progmem.h>
#include "hal.h"
#include "can.h"
#include "drive.h"
#include "power_stage.h"
#include "configuration.h"


static volatile uint32_t time_ms_;


/*
Every fault handler ends here (app_vectors.c): the bridge off, then wait
for the watchdog to reset the chip.
*/
extern "C" void __attribute__((noreturn)) hal_fault_stop(void) {
    irqdisable();
    drive_emergency_off();
    while (1);
}


/* The arch layer's SysTick hook, unused: the vector is stm32_systick below */
extern "C" void sched_process_timer(void) {
}


/*
SysTick, at CONFIG_USEC_PER_TICK (1 ms): the clock and nothing else. It used
to run the gate driver's SPI polling and the ADC housekeeping as well
(review issue 18); those are the main loop's now.
*/
extern "C" void stm32_systick(void) {
    time_ms_ = time_ms_ + 1u;
}


uint32_t hal_time_ms(void) {
    return time_ms_;
}


void hal_init(uint32_t can_bitrate) {
    up_cxxinitialize();
    board_init();

    /* The cycle counter, for the drive's interrupt timing */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /*
    CAN at the bit rate the bootloader detected (main.cpp, boot.h); the
    bootloader reset the peripheral, and board_init enabled its clock and
    pins.
    */
    (void)can_init((int)can_bitrate);

    time_ms_ = 0u;
    up_timer_initialize();
    irqenable();
}


void hal_unique_id(uint8_t out[16]) {
    /* Reference manuals: unique device ID register (96 bits) */
#if defined(CONFIG_STM32_STM32F446)
    const uint8_t* uid = (const uint8_t*)0x1FFF7A10u;
#else
    const uint8_t* uid = (const uint8_t*)0x1FFFF7ACu;
#endif
    for (size_t i = 0; i < 16u; i++) {
        out[i] = i < 12u ? uid[i] : 0u;
    }
}


/*
Independent watchdog, reloading at 312 counts of the divided LSI clock:
- F302: LSI about 40 kHz (30-50 kHz) / 64, so about 0.5 s (0.4-0.67 s);
- F446: LSI about 32 kHz (17-47 kHz) / 128, so about 1.25 s (0.85-2.3 s),
  longer because erasing the 16 KB parameter sector can take up to 0.8 s.
Once started it cannot be stopped; a system reset (which is how the
bootloader is entered) turns it off again. It is frozen while the core is
halted by a debugger.
*/
void hal_watchdog_start(void) {
#if defined(CONFIG_STM32_STM32F446)
    const uint32_t prescaler = 5u; /* LSI / 128 */
#else
    const uint32_t prescaler = 4u; /* LSI / 64 */
#endif

    putreg32(getreg32(STM32_DBGMCU_APB1_FZ) | DBGMCU_APB1_IWDGSTOP,
             STM32_DBGMCU_APB1_FZ);

    putreg32(IWDG_KR_KEY_START, STM32_IWDG_KR);
    putreg32(IWDG_KR_KEY_ENABLE, STM32_IWDG_KR);
    putreg32(prescaler, STM32_IWDG_PR);
    putreg32(312u, STM32_IWDG_RLR);
    /* Wait for the prescaler and reload values to be taken */
    while (getreg32(STM32_IWDG_SR) & 0x3u);
    putreg32(IWDG_KR_KEY_RELOAD, STM32_IWDG_KR);
}


void hal_watchdog_kick(void) {
    putreg32(IWDG_KR_KEY_RELOAD, STM32_IWDG_KR);
}


void hal_restart(void) {
    drive_emergency_off();
    up_systemreset();
    while (1);
}


/*
Parameter storage (configuration.h): the flash at FLASH_PARAM_ADDRESS, outside
the region the bootloader writes (boards/<board>/mubl/board.h). The
supervisor only asks for a write with the bridge off (review issue 19):
erasing stalls every fetch from flash, the control interrupt's included.
*/
const void* configuration_storage(void) {
    return (const void*)FLASH_PARAM_ADDRESS;
}


void configuration_storage_write(const void* data, size_t size) {
    const size_t page = up_progmem_getpage((size_t)FLASH_PARAM_ADDRESS);

    /* The erase stalls the main loop; give it a full watchdog period */
    hal_watchdog_kick();
    up_progmem_erasepage(page);
    up_progmem_write((size_t)FLASH_PARAM_ADDRESS, data, size);
    hal_watchdog_kick();
}
