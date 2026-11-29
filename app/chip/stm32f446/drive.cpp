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
The power stage drive for the STM32F446 board (PX4ESC 1.6, drive.h): TIM1
with complementary outputs and its own dead time, ADC1-3 in triple
injected simultaneous mode (shunt A, shunt B and the bus voltage at the
same instant), and the control interrupt.

TIM1 counts up and down between 0 and TOP = ARR at 45 MHz (PSC 3), with
RCR = 2 BOARD_CONTROL_DIV - 1 so the update event (UEV) comes every control
period at the trough. OC1-3 are PWM mode 1 (high side on while CNT < CCR),
the low-side window centred on the peak. OC4 (PWM mode 1, CCR4 = TOP - 1)
rises just after the peak, which triggers the injected conversions.

ADC clock PCLK2 / 4 = 22.5 MHz, 15-cycle samples. The MCU's temperature
sensor (ADC1_IN18) is a regular conversion of ADC1 that the main loop
starts and reads.
*/

#include "drive.h"

#include <algorithm>
#include <cstdint>

#include "cmsis_device.h"
#include "drive_board.h"
#include "hal.h"
#include "motor_control_step.h"
#include "mucore/arch/cortex_m/irq.hpp"
#include "mucore/hal/platform.hpp"
#include "protection.h"

static_assert(BOARD_CONTROL_DIV == 1U || BOARD_CONTROL_DIV == 2U,
              "one or two PWM periods per control period");

namespace {

constexpr uint32_t kDriveTimClkHz = 180000000U;  // APB2 timers at 2 * PCLK2
constexpr uint32_t kDriveTimPsc = 4U;
constexpr uint32_t kDriveTimHz = kDriveTimClkHz / kDriveTimPsc;  // 45 MHz
constexpr uint32_t kDriveAdcHz = 90000000U / 4U;                 // 22.5 MHz
constexpr uint32_t kDriveAdcTempChannel = 18U;

constexpr uint32_t kAdcSmpr15 = 1U;
constexpr uint32_t kAdcSmpr480 = 7U;

constexpr uint32_t kPeriodTicks = kDriveTimHz / BOARD_PWM_FREQUENCY_HZ;
static_assert(kPeriodTicks * BOARD_PWM_FREQUENCY_HZ == kDriveTimHz &&
                  !(kPeriodTicks & 1U),
              "a whole, even number of ticks per period");
constexpr int32_t kTop = static_cast<int32_t>(kPeriodTicks / 2U);
constexpr int32_t kOff = kTop + 1;  // a compare value never reached

constexpr float kPwmPeriodS = 1.0f / static_cast<float>(BOARD_PWM_FREQUENCY_HZ);
constexpr float kTs = static_cast<float>(BOARD_CONTROL_DIV) * kPwmPeriodS;

// Dead time in units of tDTS = 2 / 180 MHz (CKD = 2), below 128 so the
// generator counts linearly.
constexpr uint32_t kDeadTimeDts = static_cast<uint32_t>(
    (static_cast<uint64_t>(BOARD_DEAD_TIME_NS) * (kDriveTimClkHz / 2U) +
     500000000U) /
    1000000000U);
static_assert(kDeadTimeDts < 128U, "dead time in the generator's linear range");

constexpr int32_t kDeadTicks = static_cast<int32_t>(
    (static_cast<uint64_t>(BOARD_DEAD_TIME_NS) * kDriveTimHz + 999999999U) /
    1000000000U);
constexpr int32_t kSettleTicks = static_cast<int32_t>(
    (static_cast<uint64_t>(BOARD_SHUNT_SETTLING_NS) * kDriveTimHz +
     999999999U) /
    1000000000U);
constexpr int32_t kSampleTicks = static_cast<int32_t>(
    (static_cast<uint64_t>(17U) * kDriveTimHz + kDriveAdcHz - 1U) /
    kDriveAdcHz);
constexpr int32_t kMaxAbTicks =
    std::min(kTop + 1 - kDeadTicks - kSettleTicks, kTop - 1 - kSampleTicks);

constexpr float kAmpsPerLsb =
    BOARD_ADC_VREF_V / 4096.0f * BOARD_CURRENT_A_PER_V;
constexpr float kVoltsPerLsb = BOARD_ADC_VREF_V / 4096.0f * BOARD_VBUS_V_PER_V;
constexpr float kVbusAlpha = kTs / 0.5e-3f;

#ifdef BOARD_PHASE_CURRENT_TRIP_A
constexpr int32_t kTripLsb =
    static_cast<int32_t>(BOARD_PHASE_CURRENT_TRIP_A / kAmpsPerLsb);
#endif

constexpr struct modulator_config_t kModulator =
    drive_board_modulator(static_cast<float>(kTop), kPwmPeriodS);
constexpr uint32_t kWakeSteps = drive_wake_steps(kTs);

struct drive_isr_t {
  MotorControl* core;
  float amps_per_lsb;       // kAmpsPerLsb
  float beta_amps_per_lsb;  // and / sqrt(3), for i_a + 2 i_b
  float volts_per_lsb;      // kVoltsPerLsb
  float vbus_alpha;         // kVbusAlpha
  struct drive_bridge_state_t bridge;
  float vbus_v;
  float inv_vbus;          // 1 / max(vbus_v, 1), from the last step
  uint32_t pending_fault;  // from the trip, for the next step
  volatile uint32_t overruns;
  volatile uint32_t cycles_max;
} isr_;

float temp_degc_;

inline void drive_outputs_(bool on) {
  TIM1->BDTR = kDeadTimeDts | (on ? TIM_BDTR_MOE : 0U);
}

inline void drive_limit_ab_(uint16_t t[3]) {
  const int32_t over = static_cast<int32_t>(std::max(t[0], t[1])) - kMaxAbTicks;
  if (over > 0) {
    const int32_t shift = std::min(
        over, static_cast<int32_t>(std::min(t[0], std::min(t[1], t[2]))));
    for (uint32_t p = 0; p < 3U; p++) {
      t[p] = static_cast<uint16_t>(t[p] - shift);
    }
    t[0] = static_cast<uint16_t>(
        std::min(static_cast<int32_t>(t[0]), kMaxAbTicks));
    t[1] = static_cast<uint16_t>(
        std::min(static_cast<int32_t>(t[1]), kMaxAbTicks));
  }
}

inline uint32_t drive_compare_(uint16_t ticks) {
  return static_cast<int32_t>(ticks) >= kTop ? static_cast<uint32_t>(kOff)
                                             : static_cast<uint32_t>(ticks);
}

// The control interrupt: ADC1 end of injected conversion, every PWM period.
void stm32_adc(void) {
  struct drive_isr_t& d = isr_;
  const uint32_t start = hal_cycles();

  const int32_t a = static_cast<int16_t>(ADC1->JDR1);
  const int32_t b = static_cast<int16_t>(ADC2->JDR1);
  const uint32_t vbus_lsb = ADC3->JDR1;
  ADC1->SR = ~ADC_SR_JEOC;

  const bool step = (TIM1->SR & TIM_SR_UIF) != 0U;
  if (LIKELY(step)) {
    TIM1->SR = ~TIM_SR_UIF;
  }

#ifdef BOARD_PHASE_CURRENT_TRIP_A
  if (UNLIKELY(protection_phase_overcurrent_lsb(a, b, kTripLsb))) {
    drive_outputs_(false);
    d.bridge.outputs_on = false;
    d.pending_fault = CONTROL_FAULT_PHASE_OVERCURRENT;
  }
#endif

  if (UNLIKELY(!step)) {
    return;
  }

  struct drive_sample_t in;
  in.i_ab_a[0] = static_cast<float>(a) * d.amps_per_lsb;
  in.i_ab_a[1] = static_cast<float>(a + 2 * b) * d.beta_amps_per_lsb;
  d.vbus_v += (static_cast<float>(vbus_lsb) * d.volts_per_lsb - d.vbus_v) *
              d.vbus_alpha;
  in.vbus_v = d.vbus_v;
  in.fault = d.pending_fault;
  d.pending_fault = 0U;
  in.bridge_ready = drive_bridge_ready(d.bridge);

  struct drive_output_t out;
  d.core->step(in, out);

  struct modulator_output_t m;
  if (LIKELY(drive_bridge_apply(d.bridge, out.bridge, kWakeSteps,
                                [](bool on) { drive_outputs_(on); }))) {
    modulator_update(kModulator, out.v_ab_v, out.i_ab_a, d.inv_vbus, m);
    drive_limit_ab_(m.ticks);
  } else {
    m.ticks[0] = m.ticks[1] = m.ticks[2] = static_cast<uint16_t>(kTop / 2);
  }

  TIM1->CCR1 = drive_compare_(m.ticks[0]);
  TIM1->CCR2 = drive_compare_(m.ticks[1]);
  TIM1->CCR3 = drive_compare_(m.ticks[2]);

  if (UNLIKELY((TIM1->SR & TIM_SR_UIF) != 0U)) {
    d.overruns = d.overruns + 1U;
  }

  d.core->finish();
  d.inv_vbus = 1.0f / std::max(d.vbus_v, 1.0f);

  const uint32_t cycles = hal_cycles() - start;
  if (cycles > d.cycles_max) {
    d.cycles_max = cycles;
  }
}

void drive_init_timer_(void) {
  // Centre-aligned mode 1; dead time clock 2 / CK_INT (CKD = 0b01).
  TIM1->CR1 = TIM_CR1_CMS_0 | TIM_CR1_CKD_0;
  TIM1->PSC = kDriveTimPsc - 1U;
  TIM1->ARR = static_cast<uint32_t>(kTop);
  TIM1->RCR = 2U * BOARD_CONTROL_DIV - 1U;

  TIM1->CCMR1 = TIM_CCMR1_OC1PE | (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC2PE |
                (6U << TIM_CCMR1_OC2M_Pos);
  TIM1->CCMR2 = TIM_CCMR2_OC3PE | (6U << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC4PE |
                (6U << TIM_CCMR2_OC4M_Pos);

  TIM1->CCR1 = static_cast<uint32_t>(kTop / 2);
  TIM1->CCR2 = static_cast<uint32_t>(kTop / 2);
  TIM1->CCR3 = static_cast<uint32_t>(kTop / 2);
  TIM1->CCR4 = static_cast<uint32_t>(kTop - 1);

  TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | TIM_CCER_CC2NE |
               TIM_CCER_CC3E | TIM_CCER_CC3NE | TIM_CCER_CC4E;
  drive_outputs_(false);
  TIM1->CR2 = 2U << TIM_CR2_MMS_Pos;

  TIM1->CR1 |= TIM_CR1_CEN;
  TIM1->EGR = TIM_EGR_UG;
  TIM1->SR = ~TIM_SR_UIF;
}

void drive_init_adc_(void) {
  // PCLK2 / 4; temperature sensor on; independent until configured.
  ADC123_COMMON->CCR = ADC_CCR_ADCPRE_0 | ADC_CCR_TSVREFE;

  ADC1->CR1 = 0U;
  ADC2->CR1 = 0U;
  ADC3->CR1 = 0U;

  // ADC1 starts the injected group for all three (T1CC4 = 0); trigger off yet.
  ADC1->CR2 = 0U;

  const uint32_t smpr1 = (kAdcSmpr15 << ADC_SMPR1_SMP11_Pos) |
                         (kAdcSmpr15 << ADC_SMPR1_SMP12_Pos) |
                         (kAdcSmpr15 << ADC_SMPR1_SMP13_Pos);
  static_assert(
      BOARD_ADC_PHASE_A_CHANNEL >= 11U && BOARD_ADC_PHASE_A_CHANNEL <= 13U &&
          BOARD_ADC_PHASE_B_CHANNEL >= 11U &&
          BOARD_ADC_PHASE_B_CHANNEL <= 13U && BOARD_ADC_VBUS_CHANNEL >= 11U &&
          BOARD_ADC_VBUS_CHANNEL <= 13U,
      "channels 11-13 (SMPR1)");
  // Channel 18 is SMP18 at bits 24-26.
  ADC1->SMPR1 = smpr1 | (kAdcSmpr480 << ADC_SMPR1_SMP18_Pos);
  ADC2->SMPR1 = smpr1;
  ADC3->SMPR1 = smpr1;

  // Regular (ADC1): temperature sensor, one conversion.
  ADC1->SQR1 = 0U;
  ADC1->SQR3 = kDriveAdcTempChannel << ADC_SQR3_SQ1_Pos;

  // Injected: one conversion each (JL = 0 converts JSQ4).
  ADC1->JSQR = BOARD_ADC_PHASE_A_CHANNEL << ADC_JSQR_JSQ4_Pos;
  ADC2->JSQR = BOARD_ADC_PHASE_B_CHANNEL << ADC_JSQR_JSQ4_Pos;
  ADC3->JSQR = BOARD_ADC_VBUS_CHANNEL << ADC_JSQR_JSQ4_Pos;

  ADC1->CR2 |= ADC_CR2_ADON;
  ADC2->CR2 |= ADC_CR2_ADON;
  ADC3->CR2 |= ADC_CR2_ADON;
  mucore::platform::delay_us(10U);

  // Triple injected simultaneous mode (0x15), once configured.
  ADC123_COMMON->CCR |= 0x15U << ADC_CCR_MULTI_Pos;
}

float drive_temperature_raw_(void) {
  // Calibration at 30 and 110 degC, 3.3 V (STM32F446 datasheet).
  const float cal_30 = static_cast<float>(
      *reinterpret_cast<const volatile uint16_t*>(0x1FFF7A2CU));
  const float cal_110 = static_cast<float>(
      *reinterpret_cast<const volatile uint16_t*>(0x1FFF7A2EU));
  const float raw = static_cast<float>(ADC1->DR & 0xFFFU);
  ADC1->CR2 |= ADC_CR2_SWSTART;
  return 30.0f + (raw - cal_30) * (80.0f / (cal_110 - cal_30));
}

void drive_calibrate_(void) {
  uint32_t sum[3] = {0U, 0U, 0U};

  for (uint32_t k = 0; k < 4096U; k++) {
    ADC1->SR = ~ADC_SR_JEOC;
    ADC1->CR2 |= ADC_CR2_JSWSTART;
    while ((ADC1->SR & ADC_SR_JEOC) == 0U) {
    }
    sum[0] += ADC1->JDR1;
    sum[1] += ADC2->JDR1;
    sum[2] += ADC3->JDR1;
  }
  ADC1->SR = ~ADC_SR_JEOC;

  ADC1->JOFR1 = (sum[0] + 2048U) >> 12U;
  ADC2->JOFR1 = (sum[1] + 2048U) >> 12U;
  isr_.vbus_v = static_cast<float>(sum[2]) * (kVoltsPerLsb / 4096.0f);
  isr_.inv_vbus = 1.0f / std::max(isr_.vbus_v, 1.0f);

  ADC1->CR2 |= ADC_CR2_SWSTART;
  while ((ADC1->SR & ADC_SR_EOC) == 0U) {
  }
  temp_degc_ = drive_temperature_raw_();
}

}  // namespace

void drive_limits(struct control_limits_t& out) {
  drive_board_limits(out, kTs, kPwmPeriodS,
                     std::min(0.95f, static_cast<float>(kMaxAbTicks) /
                                         static_cast<float>(kTop)));
}

void drive_emergency_off(void) {
  drive_outputs_(false);
  board_gate_enable(false);
}

uint32_t drive_overruns(void) { return isr_.overruns; }

uint32_t drive_cycles_max(void) { return isr_.cycles_max; }

uint32_t drive_gate_awake(void) { return drive_bridge_awake(isr_.bridge); }

float drive_temperature_degc(void) {
  if ((ADC1->SR & ADC_SR_EOC) != 0U) {
    temp_degc_ += (drive_temperature_raw_() - temp_degc_) * (1.0f / 64.0f);
  }
  return temp_degc_;
}

void drive_start(MotorControl& core) {
  isr_.core = &core;
  isr_.amps_per_lsb = kAmpsPerLsb;
  isr_.beta_amps_per_lsb = static_cast<float>(
      static_cast<double>(BOARD_ADC_VREF_V) / 4096.0 *
      static_cast<double>(BOARD_CURRENT_A_PER_V) / 1.7320508075688772);
  isr_.volts_per_lsb = kVoltsPerLsb;
  isr_.vbus_alpha = kVbusAlpha;
  isr_.pending_fault = 0U;
  isr_.overruns = 0U;
  isr_.cycles_max = 0U;
  drive_bridge_init(isr_.bridge, true);

  drive_init_timer_();
  drive_init_adc_();

  board_gate_enable(true);
  mucore::platform::delay_us(BOARD_GATE_START_US);
  board_gate_init();

  drive_calibrate_();
  if (BOARD_GATE_OFF_TO_COAST) {
    board_gate_enable(false);
    isr_.bridge.gate_on = false;
  }

  // Hardware triggers from TIM1 OC4 from now on, at NVIC priority 0.
  ADC1->CR1 |= ADC_CR1_JEOCIE;
  mucore::irq::attach(ADC_IRQn, stm32_adc, 0U);
  TIM1->SR = ~TIM_SR_UIF;
  ADC1->CR2 |= ADC_CR2_JEXTEN_0;
}
