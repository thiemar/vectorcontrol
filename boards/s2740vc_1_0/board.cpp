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
Sapog S2740VC 1.0 (STM32F302K8): board_init, CAN/flash objects, and the gate
driver hooks (power_stage.h). Single-input gate drivers with no configuration
and no fault output; the phase overcurrent trip is in the drive
(BOARD_PHASE_CURRENT_TRIP_A).
*/

#include <cstdint>

#include "cmsis_device.h"
#include "mucore/chip/stm32f3/peripherals.hpp"
#include "mucore/hal/platform.hpp"
#include "power_stage.h"

namespace {

using namespace mucore::stm32f3;

static_assert(BOARD_HSE_HZ == 8000000U,
              "clock configuration expects an 8 MHz crystal");

// 8 MHz crystal -> 72 MHz SYSCLK, 36 MHz PCLK1, 72 MHz PCLK2.
constexpr ClockConfig kClockCfg = {8000000U, false, 1U, 9U};

constexpr Pin kPinCanRx = {GPIOA, 11, 9};
constexpr Pin kPinCanTx = {GPIOA, 12, 9};
constexpr Pin kPinCanSilent = {GPIOB, 6, 0};

constexpr Pin kPinPwmA = {GPIOA, 8, 6};
constexpr Pin kPinPwmB = {GPIOA, 9, 6};
constexpr Pin kPinPwmC = {GPIOA, 10, 6};

constexpr Pin kPinAdcIa = {GPIOA, 0, 0};
constexpr Pin kPinAdcIb = {GPIOA, 1, 0};
constexpr Pin kPinAdcIc = {GPIOA, 2, 0};
constexpr Pin kPinAdcVbus = {GPIOA, 3, 0};
constexpr Pin kPinDacVref = {GPIOA, 4, 0};

BxCan g_can(kPinCanRx, kPinCanTx, kPinCanSilent, true);
InternalFlash g_param_flash(FLASH_PARAM_ADDRESS, 2U);

}  // namespace

void board_init(void) {
  clock::init(kClockCfg);
  if (!clock::hse_active()) {
    mucore::platform::reset();
  }

  RCC->AHBENR |= RCC_AHBENR_ADC1EN;
  RCC->APB1ENR |= RCC_APB1ENR_DAC1EN;
  RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_SYSCFGEN;
  (void)RCC->APB2ENR;

  // TIM1 outputs: not driven until the drive sets MOE, so gate driver inputs
  // stay Hi-Z (all switches off).
  gpio::alternate(kPinPwmA, gpio::Pull::none, gpio::Speed::high);
  gpio::alternate(kPinPwmB, gpio::Pull::none, gpio::Speed::high);
  gpio::alternate(kPinPwmC, gpio::Pull::none, gpio::Speed::high);

  gpio::analog(kPinAdcIa);
  gpio::analog(kPinAdcIb);
  gpio::analog(kPinAdcIc);
  gpio::analog(kPinAdcVbus);

  // Shunt amplifiers' reference: DAC1 at mid-scale (1.65 V).
  gpio::analog(kPinDacVref);
  DAC1->CR = DAC_CR_EN1;
  DAC1->DHR12R1 = 0x800U;
}

mucore::hal::CanBus& board_can(void) { return g_can; }

mucore::hal::FlashStorage& board_param_flash(void) { return g_param_flash; }

void board_gate_init(void) {}

void board_gate_enable(bool /*on*/) {}

void board_gate_poll(struct gate_status_t& out) {
  out.fault = 0U;
  out.warning = 0U;
}

void board_gate_clear(void) {}
