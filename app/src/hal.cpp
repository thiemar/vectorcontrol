/*
Copyright (C) 2014-2015 Thiemar Pty Ltd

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

#include <cstdlib>
#include <cstdint>
#include <cassert>
#include <cstring>
#include <stm32.h>

#include <irq.h>
#include <up_progmem.h>
#include "hal.h"
#include "can.h"
#include "svm.h"
#include "perf.h"
#include "protection.h"
#include "configuration.h"


/* Hardware states */
static volatile enum hal_pwm_state_t pwm_state_;


/* Low-frequency (SysTick) control task callback */
static volatile hal_callback_t low_frequency_task_;
/* High-frequency (ADC update) control task callback */
static volatile hal_control_callback_t high_frequency_task_;


/* ADC measurements */
static volatile float vbus_v_;
static volatile float temp_degc_;


/* If true, phases A and B are swapped to reverse the directon of the motor */
static volatile bool phase_reverse_;


/* If fault is true, there's been a hardware issue */
static volatile uint32_t fault_;


static void hal_init_sys_();
static void hal_init_tim_();
static void hal_init_adc_();
static void hal_run_calibration_();
static bool hal_adc_periodic_();
/*
Board-specific gate drive shutdown, safe to call from a fault handler with
interrupts disabled: clears TIM1 MOE and, where the board has one, drops
EN_GATE so the bridge coasts.
*/
static void hal_bridge_off_from_fault_(void);


extern "C" void
__attribute__((noreturn))
hal_fault_stop(void) {
    irqdisable();
    hal_bridge_off_from_fault_();
    pwm_state_ = HAL_PWM_STATE_OFF;

    /* Wait here; the independent watchdog resets the chip. */
    while (1);
}


void
__attribute__((noreturn))
__esc_assert_func (
    const char __attribute__((unused)) *file,
    int __attribute__((unused)) line,
    const char __attribute__((unused)) *func,
    const char __attribute__((unused)) *failedexpr
) {
    hal_fault_stop();
}


extern "C" void sched_process_timer(void) {
    /* Dummy function */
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


extern "C" void stm32_systick(void) {
    /*
    Get the latest bus voltage or temperature, depending on what was requested
    */
    hal_adc_periodic_();

    /* Run the user task, if defined */
    if (low_frequency_task_) {
        low_frequency_task_();
    }
}


static void hal_init_sys_() {
    /* Enable DWT count-down */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}


void hal_get_unique_id(uint8_t out[16]) {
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
Parameter storage (configuration.h): the flash at FLASH_PARAM_ADDRESS, outside
the region the bootloader writes (boards/<board>/mubl/board.h).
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
}


float hal_get_temperature_degc(void) {
    return temp_degc_;
}


bool hal_get_fault(void) {
    return bool(fault_);
}


uint32_t hal_get_fault_detail(void) {
    return fault_;
}


void hal_set_low_frequency_callback(hal_callback_t callback) {
    esc_assert(!callback || !low_frequency_task_);
    low_frequency_task_ = callback;
}


void hal_set_high_frequency_callback(hal_control_callback_t callback) {
    esc_assert(!callback || !high_frequency_task_);
    high_frequency_task_ = callback;
}


void hal_set_pwm_reverse(bool reverse) {
    if (pwm_state_ != HAL_PWM_STATE_RUNNING) {
        phase_reverse_ = reverse;
    }
}


void hal_restart(void) {
    hal_set_pwm_state(HAL_PWM_STATE_LOW);
    up_systemreset();
}


/*
The board's half of the HAL: pins, timers, ADC and gate driver, from
boards/<board>/board.cpp (that directory is on the include path). It is
compiled here, as part of this translation unit, because it uses the static
state and helpers above.
*/
#include "board.cpp"
