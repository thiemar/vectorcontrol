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
Thiemar miniquad 1.0 (STM32F302K8): board_init, CAN/flash objects, and gate
driver hooks (power_stage.h). DRV8305 on SPI3 in 3-input mode with EN_GATE on
PB7 (BOARD_GATE_OFF_TO_COAST) and open-drain CAN TX on PA12.
*/

#include <cstdint>

#include "cmsis_device.h"
#include "drive.h"
#include "drv8305.h"
#include "drv8305_settings.h"
#include "drv8305_spi.h"
#include "mucore/chip/stm32f3/peripherals.hpp"
#include "mucore/hal/platform.hpp"
#include "power_stage.h"

namespace {

using namespace mucore::stm32f3;

static_assert(BOARD_HSE_HZ == 8000000U,
              "clock configuration expects an 8 MHz crystal");

constexpr ClockConfig kClockCfg = {8000000U, false, 1U, 9U};

constexpr Pin kPinCanRx = {GPIOA, 11, 9};
constexpr Pin kPinCanTx = {GPIOA, 12, 9};

constexpr Pin kPinPwmA = {GPIOA, 8, 6};
constexpr Pin kPinPwmB = {GPIOA, 9, 6};
constexpr Pin kPinPwmC = {GPIOA, 10, 6};

constexpr Pin kPinAdcIa = {GPIOA, 0, 0};
constexpr Pin kPinAdcIb = {GPIOA, 1, 0};
constexpr Pin kPinAdcIc = {GPIOA, 2, 0};
constexpr Pin kPinAdcVbus = {GPIOA, 3, 0};

constexpr Pin kPinSpi3Sck = {GPIOB, 3, 6};
constexpr Pin kPinSpi3Miso = {GPIOB, 4, 6};
constexpr Pin kPinSpi3Mosi = {GPIOB, 5, 6};
constexpr Pin kPinDrvCs = {GPIOB, 0, 0};
constexpr Pin kPinEnGate = {GPIOB, 7, 0};

// Open-drain CAN TX as configured in mubl/board.h.
BxCan g_can(kPinCanRx, kPinCanTx, Pin{}, true, mucore::irq::prio_device, true);
InternalFlash g_param_flash(FLASH_PARAM_ADDRESS, 2U);

Drv8305Gate g_gate(drv8305_miniquad_1_0_settings, drv8305_spi_read,
                   drv8305_spi_write, drive_gate_awake);

}  // namespace

void board_init(void) {
  clock::init(kClockCfg);
  if (!clock::hse_active()) {
    mucore::platform::reset();
  }

  RCC->AHBENR |= RCC_AHBENR_ADC1EN;
  RCC->APB1ENR |= RCC_APB1ENR_SPI3EN;
  RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_SYSCFGEN;
  (void)RCC->APB2ENR;

  // DRV8305 disabled until the drive enables it.
  gpio::output(kPinEnGate, false);

  gpio::alternate(kPinSpi3Sck, gpio::Pull::none, gpio::Speed::low);
  gpio::alternate(kPinSpi3Miso, gpio::Pull::none, gpio::Speed::low);
  gpio::alternate(kPinSpi3Mosi, gpio::Pull::none, gpio::Speed::low);
  gpio::output(kPinDrvCs, true);
  drv8305_spi_init(kPinDrvCs);

  // TIM1 outputs: not driven until the drive sets MOE.
  gpio::alternate(kPinPwmA, gpio::Pull::none, gpio::Speed::high);
  gpio::alternate(kPinPwmB, gpio::Pull::none, gpio::Speed::high);
  gpio::alternate(kPinPwmC, gpio::Pull::none, gpio::Speed::high);

  gpio::analog(kPinAdcIa);
  gpio::analog(kPinAdcIb);
  gpio::analog(kPinAdcIc);
  gpio::analog(kPinAdcVbus);
}

mucore::hal::CanBus& board_can(void) { return g_can; }

mucore::hal::FlashStorage& board_param_flash(void) { return g_param_flash; }

void board_gate_init(void) { g_gate.configure(); }

void board_gate_enable(bool on) { gpio::write(kPinEnGate, on); }

void board_gate_poll(struct gate_status_t& out) { g_gate.poll(out); }

void board_gate_clear(void) { g_gate.clear(); }
