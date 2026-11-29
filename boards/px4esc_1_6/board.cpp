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
PX4ESC 1.6 (STM32F446RE): board_init, CAN/flash objects, and gate driver hooks
(power_stage.h). DRV8302 with EN_GATE, OC_ADJ from DAC1, and open-drain
nFAULT / nOCTW status lines.
*/

#include <cstdint>

#include "cmsis_device.h"
#include "drive.h"
#include "mucore/chip/stm32f4/peripherals.hpp"
#include "mucore/hal/platform.hpp"
#include "power_stage.h"

namespace {

using namespace mucore::stm32f4;

static_assert(BOARD_HSE_HZ == 8000000U,
              "clock configuration expects an 8 MHz crystal");

// 8 MHz crystal / 4 * 180 / 2 = 180 MHz SYSCLK (Over-Drive, 5 WS),
// APB1 = 45 MHz, APB2 = 90 MHz.
constexpr ClockConfig kClockCfg = {
    8000000U, false, 4U, 180U, 2U, 7U, 2U, 4U, 2U, 5U, true,
};

constexpr Pin kPinCan1Rx = pin('B', 8, 9);
constexpr Pin kPinCan1Tx = pin('B', 9, 9);

constexpr Pin kPinTim1Ch1 = pin('A', 8, 1);
constexpr Pin kPinTim1Ch2 = pin('A', 9, 1);
constexpr Pin kPinTim1Ch3 = pin('A', 10, 1);
constexpr Pin kPinTim1Ch1N = pin('A', 7, 1);
constexpr Pin kPinTim1Ch2N = pin('B', 0, 1);
constexpr Pin kPinTim1Ch3N = pin('B', 1, 1);

constexpr Pin kPinAdcIa = pin('C', 3);    // ADC1_IN13
constexpr Pin kPinAdcIb = pin('C', 2);    // ADC2_IN12
constexpr Pin kPinAdcVbus = pin('C', 1);  // ADC3_IN11

constexpr Pin kPinPwrgd = pin('C', 13);
constexpr Pin kPinOctw = pin('C', 14);
constexpr Pin kPinFault = pin('C', 15);

constexpr Pin kPinEnGate = pin('A', 5);
constexpr Pin kPinDcCal = pin('A', 6);
constexpr Pin kPinGain = pin('B', 2);
constexpr Pin kPinOcAdj = pin('A', 4);

BxCan g_can(kPinCan1Rx, kPinCan1Tx);
// Sectors 1-2 (16 KiB each) at FLASH_PARAM_ADDRESS (0x08004000).
FlashStorage g_param_flash(FLASH_PARAM_ADDRESS, 1U, 16384U, 2U);

uint32_t g_fault = 0U;

}  // namespace

void board_init(void) {
  clock::init(kClockCfg);
  if (clock::hse_fallback()) {
    mucore::platform::reset();
  }

  RCC->APB1ENR |= RCC_APB1ENR_DACEN;
  RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_ADC1EN | RCC_APB2ENR_ADC2EN |
                  RCC_APB2ENR_ADC3EN;
  (void)RCC->APB2ENR;

  // TIM1 high and low outputs: not driven until the drive sets MOE.
  gpio::alternate(kPinTim1Ch1, gpio::Pull::none, gpio::Speed::high);
  gpio::alternate(kPinTim1Ch2, gpio::Pull::none, gpio::Speed::high);
  gpio::alternate(kPinTim1Ch3, gpio::Pull::none, gpio::Speed::high);
  gpio::alternate(kPinTim1Ch1N, gpio::Pull::none, gpio::Speed::high);
  gpio::alternate(kPinTim1Ch2N, gpio::Pull::none, gpio::Speed::high);
  gpio::alternate(kPinTim1Ch3N, gpio::Pull::none, gpio::Speed::high);

  // Shunts A (PC3), B (PC2), and bus voltage (PC1).
  gpio::analog(kPinAdcIa);
  gpio::analog(kPinAdcIb);
  gpio::analog(kPinAdcVbus);

  gpio::input(kPinPwrgd, gpio::Pull::up);
  gpio::input(kPinOctw, gpio::Pull::up);
  gpio::input(kPinFault, gpio::Pull::up);

  // EN_GATE low until the drive enables it; amplifiers at 10 V/V (GAIN low),
  // not shorted for calibration (DC_CAL low).
  gpio::output(kPinEnGate, false, gpio::Speed::high);
  gpio::output(kPinDcCal, false, gpio::Speed::high);
  gpio::output(kPinGain, false, gpio::Speed::high);

  // OC_ADJ: DRV8302 VDS overcurrent threshold via DAC1.
  gpio::analog(kPinOcAdj);
  DAC1->CR = DAC_CR_EN1;
  DAC1->DHR12R1 =
      static_cast<uint32_t>(BOARD_OC_ADJ_V / BOARD_ADC_VREF_V * 4096.0f + 0.5f);
}

mucore::hal::CanBus& board_can(void) { return g_can; }

mucore::hal::FlashStorage& board_param_flash(void) { return g_param_flash; }

void board_gate_init(void) { g_fault = 0U; }

void board_gate_enable(bool on) { gpio::write(kPinEnGate, on); }

void board_gate_poll(struct gate_status_t& out) {
  const uint32_t awake = drive_gate_awake();
  out.warning = 0U;
  if (awake != 0U) {
    const bool fault = !gpio::read(kPinFault);
    const bool warning = !gpio::read(kPinOctw);
    if (drive_gate_awake() == awake) {
      if (fault && g_fault == 0U) {
        g_fault = BOARD_FAULT_DRV8302;
      }
      out.warning = warning ? BOARD_WARNING_DRV8302 : 0U;
    }
  }
  out.fault = g_fault;
}

void board_gate_clear(void) { g_fault = 0U; }
