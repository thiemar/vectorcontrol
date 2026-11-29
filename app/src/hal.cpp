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

#include "hal.h"

#include <cstdint>
#include <cstring>

#include "cmsis_device.h"
#include "configuration.h"
#include "drive.h"
#include "mucore/arch/cortex_m/fault.hpp"
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/hal/interfaces.hpp"
#include "mucore/hal/platform.hpp"
#include "power_stage.h"

#if defined(STM32F302x8)
#include "mucore/chip/stm32f3/chip.hpp"
#elif defined(STM32F446xx)
#include "mucore/chip/stm32f4/chip.hpp"
#else
#error "Unsupported target MCU for vectorcontrol hal.cpp"
#endif

// Invoked by µcore at the start of every Cortex-M fault or unhandled core
// exception (interrupts masked, valid stack guaranteed) before recording the
// fault and resetting: immediately drop TIM1 MOE and disable the gate driver.
extern "C" void mucore_on_fault() {
  TIM1->BDTR = 0U;
  drive_emergency_off();
}

extern "C" void __attribute__((noreturn)) hal_fault_stop(void) {
  __disable_irq();
  TIM1->BDTR = 0U;
  drive_emergency_off();
  for (;;) {
  }
}

uint32_t hal_time_ms(void) {
  return static_cast<uint32_t>(mucore::platform::time_us() / 1000ULL);
}

void hal_init(uint32_t can_bitrate) {
  board_init();

#if defined(STM32F302x8)
  mucore::stm32f3::timebase::init(mucore::irq::prio_device);
#elif defined(STM32F446xx)
  mucore::stm32f4::tick::start(mucore::irq::prio_device);
#endif

  (void)board_can().open(can_bitrate, mucore::hal::CanMode::normal);
  __enable_irq();
}

void hal_unique_id(uint8_t out[16]) {
  std::memset(out, 0, 16);
  (void)mucore::platform::unique_id(out, 12);
}

void hal_watchdog_start(void) {
#if defined(STM32F446xx)
  // Longer timeout (~1.25 s) because erasing a 16 KiB F4 sector can take
  // up to 0.5 s.
  mucore::platform::watchdog_start(1250U);
#else
  mucore::platform::watchdog_start(500U);
#endif
}

void hal_watchdog_kick(void) { mucore::platform::watchdog_kick(); }

void hal_restart(void) {
  drive_emergency_off();
  mucore::platform::reset();
}

const void* configuration_storage(void) {
  return reinterpret_cast<const void*>(FLASH_PARAM_ADDRESS);
}

void configuration_storage_write(const void* data, size_t size) {
  hal_watchdog_kick();
  auto& flash = board_param_flash();
  if (flash.erase_page(0)) {
    (void)flash.program(0, 0, static_cast<const uint8_t*>(data), size);
  }
  hal_watchdog_kick();
}
