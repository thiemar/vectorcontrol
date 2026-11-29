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
The power stage drive for the STM32F302 boards (drive.h): TIM1 with three
single-ended PWM outputs (the gate drivers insert the dead time), ADC1 with
three phase shunts and the bus voltage as one injected sequence, and the
control interrupt.

TIM1 counts up and down between 0 and TOP = ARR (one PWM period is 2 TOP
ticks at 72 MHz), with RCR = 2 BOARD_CONTROL_DIV - 1 so the update event
(UEV) comes every control period at the trough. OC1-3 are PWM mode 1: the
high side is on while CNT < CCR, so the low-side window is centred on the
peak. Every compare register is preloaded and loads at the UEV.

The shunt samples: OC4 (PWM mode 2) rises when the counter passes CCR4
counting up, OC6 (PWM mode 2) falls when it passes CCR6 counting down, and
TRGO2 pulses on either (MMS2 = OC4REF rising or OC6REF falling); TRGO2
triggers the injected sequence. Each step parks one of the two above TOP
(no edge) and sets the other, so the sample point changes at the UEV with
the duties it was chosen for.

ADC1 runs from HCLK (72 MHz, the same as TIM1): A, B and C at 7.5 cycles
each, then the bus voltage at 61.5; the temperature sensor is a regular
conversion that the main loop starts and reads, which the injected
sequence interrupts and restarts when it has to.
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
static_assert(BOARD_DEAD_TIME_NS == 0U,
              "STM32F302 boards: the gate driver inserts the dead time");

namespace {

constexpr uint32_t kDriveTimHz = 72000000U;  // TIM1 on APB2 at HCLK
constexpr uint32_t kDriveAdcHz = 72000000U;  // ADC1 synchronous, HCLK / 1
constexpr uint32_t kDriveAdcTempChannel = 16U;
constexpr uint32_t kDriveTriggerTim1Trgo2 = 8U;  // JEXTSEL for ADC1 injected

constexpr uint32_t kAdcSmpr7p5 = 3U;
constexpr uint32_t kAdcSmpr61p5 = 5U;
constexpr uint32_t kAdcSmpr181p5 = 6U;

constexpr uint32_t kPeriodTicks = kDriveTimHz / BOARD_PWM_FREQUENCY_HZ;
static_assert(kPeriodTicks * BOARD_PWM_FREQUENCY_HZ == kDriveTimHz &&
                  !(kPeriodTicks & 1U),
              "a whole, even number of ticks per period");
constexpr int32_t kTop = static_cast<int32_t>(kPeriodTicks / 2U);
constexpr int32_t kOff = kTop + 1;  // a compare value never reached

constexpr float kPwmPeriodS = 1.0f / static_cast<float>(BOARD_PWM_FREQUENCY_HZ);
constexpr float kTs = static_cast<float>(BOARD_CONTROL_DIV) * kPwmPeriodS;

// Shunt sampling in timer ticks: settling after a low side turns on, and the
// injected conversions that need the shunts (trigger latency ~3 cycles, then
// A, B, and C at 7.5 + 12.5 cycles each, last conversion excluded).
constexpr int32_t kSettleTicks = static_cast<int32_t>(
    (static_cast<uint64_t>(BOARD_SHUNT_SETTLING_NS) * kDriveTimHz +
     999999999U) /
    1000000000U);
constexpr int32_t kSampleTicks = static_cast<int32_t>(
    (static_cast<uint64_t>(51U) * kDriveTimHz + kDriveAdcHz - 1U) /
    kDriveAdcHz);

constexpr float kAmpsPerLsb =
    BOARD_ADC_VREF_V / 4096.0f * BOARD_CURRENT_A_PER_V;
constexpr float kVoltsPerLsb = BOARD_ADC_VREF_V / 4096.0f * BOARD_VBUS_V_PER_V;
// Bus voltage low-pass, about 0.5 ms.
constexpr float kVbusAlpha = kTs / 0.5e-3f;

#ifdef BOARD_PHASE_CURRENT_TRIP_A
constexpr int32_t kTripLsb =
    static_cast<int32_t>(BOARD_PHASE_CURRENT_TRIP_A / kAmpsPerLsb);
static_assert(kTripLsb < 2047, "the trip is inside the ADC range");
#endif

constexpr struct modulator_config_t kModulator =
    drive_board_modulator(static_cast<float>(kTop), kPwmPeriodS);
constexpr uint32_t kWakeSteps = drive_wake_steps(kTs);

// Control interrupt state in one block so the interrupt reaches all of it from
// one base address, with scale factors in RAM rather than the flash literal
// pool.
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
  uint32_t skip;           // highest duty in force at this sample
  uint32_t skip_next;      // and from the next UEV
  volatile uint32_t overruns;
  volatile uint32_t cycles_max;
} isr_;

float temp_degc_;

inline void drive_outputs_(bool on) { TIM1->BDTR = on ? TIM_BDTR_MOE : 0U; }

inline void drive_sample_point_(const struct modulator_output_t& m,
                                int32_t& out_ccr4, int32_t& out_ccr6) {
  const int32_t hi = m.ticks[m.max_phase];
  const int32_t mid = m.ticks[m.mid_phase];
  const int32_t first = hi + kSettleTicks;  // middle window
  const int32_t last = 2 * kTop - hi - kSampleTicks;
  int32_t u;

  if (first <= last) {
    u = std::min(last, std::max(first, kTop - kSampleTicks / 2));
  } else if (hi - mid >= kSettleTicks + kSampleTicks ||
             hi - mid > 2 * (kTop - hi)) {
    u = hi - kSampleTicks;
  } else {
    u = first;
  }
  u = std::min(2 * kTop - 1, std::max(int32_t{1}, u));

  if (u <= kTop) {
    out_ccr4 = u;
    out_ccr6 = kOff;
  } else {
    out_ccr4 = kOff;
    out_ccr6 = 2 * kTop - u;
  }
}

inline uint32_t drive_compare_(uint16_t ticks) {
  return static_cast<int32_t>(ticks) >= kTop ? static_cast<uint32_t>(kOff)
                                             : static_cast<uint32_t>(ticks);
}

// The control interrupt: ADC1 end of injected sequence, every PWM period.
void stm32_adc12(void) {
  struct drive_isr_t& d = isr_;
  const uint32_t start = hal_cycles();

  const int32_t a = static_cast<int16_t>(ADC1->JDR1);
  const int32_t b = static_cast<int16_t>(ADC1->JDR2);
  const int32_t c = static_cast<int16_t>(ADC1->JDR3);
  const uint32_t vbus_lsb = ADC1->JDR4;
  ADC1->ISR = ADC_ISR_JEOS;

  // First sample after UEV: the last step's duties are in force.
  const bool step = (TIM1->SR & TIM_SR_UIF) != 0U;
  if (LIKELY(step)) {
    TIM1->SR = ~TIM_SR_UIF;
    d.skip = d.skip_next;
  }

  // Rebuild the phase with the shortest low-side window from the other two.
  const int32_t ia = d.skip == 0U ? -b - c : a;
  const int32_t ib = d.skip == 1U ? -a - c : b;

#ifdef BOARD_PHASE_CURRENT_TRIP_A
  if (UNLIKELY(protection_phase_overcurrent_lsb(ia, ib, kTripLsb))) {
    drive_outputs_(false);
    d.bridge.outputs_on = false;
    d.pending_fault = CONTROL_FAULT_PHASE_OVERCURRENT;
  }
#endif

  if (UNLIKELY(!step)) {
    return;
  }

  struct drive_sample_t in;
  in.i_ab_a[0] = static_cast<float>(ia) * d.amps_per_lsb;
  in.i_ab_a[1] = static_cast<float>(ia + 2 * ib) * d.beta_amps_per_lsb;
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
  } else {
    m.ticks[0] = m.ticks[1] = m.ticks[2] = static_cast<uint16_t>(kTop / 2);
    m.max_phase = 0U;
    m.mid_phase = 1U;
  }

  int32_t ccr4 = 0;
  int32_t ccr6 = 0;
  drive_sample_point_(m, ccr4, ccr6);
  TIM1->CCR1 = drive_compare_(m.ticks[0]);
  TIM1->CCR2 = drive_compare_(m.ticks[1]);
  TIM1->CCR3 = drive_compare_(m.ticks[2]);
  TIM1->CCR4 = static_cast<uint32_t>(ccr4);
  TIM1->CCR6 = static_cast<uint32_t>(ccr6);
  d.skip_next = m.max_phase;

  // Past the next UEV: these duties load a period late.
  if (UNLIKELY((TIM1->SR & TIM_SR_UIF) != 0U)) {
    d.overruns = d.overruns + 1U;
  }

  // The rest of the step, which does not change the output (inline too).
  d.core->finish();
  // Modulator scale for the next step, off the path to the duties.
  d.inv_vbus = 1.0f / std::max(d.vbus_v, 1.0f);

  const uint32_t cycles = hal_cycles() - start;
  if (cycles > d.cycles_max) {
    d.cycles_max = cycles;
  }
}

void drive_init_timer_(void) {
  // Centre-aligned mode 1, no prescaler.
  TIM1->CR1 = TIM_CR1_CMS_0;
  TIM1->PSC = 0U;
  TIM1->ARR = static_cast<uint32_t>(kTop);
  TIM1->RCR = 2U * BOARD_CONTROL_DIV - 1U;

  TIM1->CCMR1 = TIM_CCMR1_OC1PE | (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC2PE |
                (6U << TIM_CCMR1_OC2M_Pos);
  TIM1->CCMR2 = TIM_CCMR2_OC3PE | (6U << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC4PE |
                (7U << TIM_CCMR2_OC4M_Pos);
  TIM1->CCMR3 = TIM_CCMR3_OC6PE | (7U << TIM_CCMR3_OC6M_Pos);

  // Zero vector, and a sample just before the peak.
  TIM1->CCR1 = static_cast<uint32_t>(kTop / 2);
  TIM1->CCR2 = static_cast<uint32_t>(kTop / 2);
  TIM1->CCR3 = static_cast<uint32_t>(kTop / 2);
  TIM1->CCR4 = static_cast<uint32_t>(kTop - kSampleTicks / 2);
  TIM1->CCR6 = static_cast<uint32_t>(kOff);

  // Outputs 1-3 enabled, active high; MOE off until the bridge is switched on.
  TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E;
  TIM1->BDTR = 0U;
  // MMS = UPDATE (2), MMS2 = OC4REF rising or OC6REF falling (13).
  TIM1->CR2 = (2U << TIM_CR2_MMS_Pos) | (13U << TIM_CR2_MMS2_Pos);

  // Start, then re-initialise so every UEV comes at the trough.
  TIM1->CR1 |= TIM_CR1_CEN;
  TIM1->EGR = TIM_EGR_UG;
  TIM1->SR = ~TIM_SR_UIF;
}

void drive_init_adc_(void) {
  // Voltage regulator on: 10 us worst case.
  ADC1->CR = (ADC1->CR & ~ADC_CR_ADVREGEN_Msk) | ADC_CR_ADVREGEN_0;
  mucore::platform::delay_us(10U);

  // Synchronous HCLK / 1; temperature sensor on.
  ADC1_COMMON->CCR = ADC_CCR_CKMODE_0 | ADC_CCR_TSEN;

  // Single conversions, 12 bits right-aligned, software trigger.
  ADC1->CFGR = 0U;

  // Calibrate (single-ended), then wait a little (errata ES0255 2.2.4).
  ADC1->CR |= ADC_CR_ADCAL;
  while ((ADC1->CR & ADC_CR_ADCAL) != 0U) {
  }
  mucore::platform::delay_us(1U);

  ADC1->CR |= ADC_CR_ADEN;
  while ((ADC1->ISR & ADC_ISR_ADRDY) == 0U) {
  }

  static_assert(
      BOARD_ADC_PHASE_A_CHANNEL < 10U && BOARD_ADC_PHASE_B_CHANNEL < 10U &&
          BOARD_ADC_PHASE_C_CHANNEL < 10U && BOARD_ADC_VBUS_CHANNEL < 10U,
      "channels in SMPR1");
  ADC1->SMPR1 = (kAdcSmpr7p5 << (BOARD_ADC_PHASE_A_CHANNEL * 3U)) |
                (kAdcSmpr7p5 << (BOARD_ADC_PHASE_B_CHANNEL * 3U)) |
                (kAdcSmpr7p5 << (BOARD_ADC_PHASE_C_CHANNEL * 3U)) |
                (kAdcSmpr61p5 << (BOARD_ADC_VBUS_CHANNEL * 3U));
  ADC1->SMPR2 = kAdcSmpr181p5 << ((kDriveAdcTempChannel - 10U) * 3U);

  // Regular: temperature sensor, one conversion.
  ADC1->SQR1 = kDriveAdcTempChannel << ADC_SQR1_SQ1_Pos;

  // Injected: A, B, C, Vbus; hardware trigger off until offsets are calibrated.
  ADC1->JSQR = (3U << ADC_JSQR_JL_Pos) |
               (kDriveTriggerTim1Trgo2 << ADC_JSQR_JEXTSEL_Pos) |
               (BOARD_ADC_PHASE_A_CHANNEL << ADC_JSQR_JSQ1_Pos) |
               (BOARD_ADC_PHASE_B_CHANNEL << ADC_JSQR_JSQ2_Pos) |
               (BOARD_ADC_PHASE_C_CHANNEL << ADC_JSQR_JSQ3_Pos) |
               (BOARD_ADC_VBUS_CHANNEL << ADC_JSQR_JSQ4_Pos);
}

float drive_temperature_raw_(void) {
  // Calibration at 30 and 110 degC, 3.3 V (STM32F302x8 datasheet).
  const float cal_30 = static_cast<float>(
      *reinterpret_cast<const volatile uint16_t*>(0x1FFFF7B8U));
  const float cal_110 = static_cast<float>(
      *reinterpret_cast<const volatile uint16_t*>(0x1FFFF7C2U));
  const float raw = static_cast<float>(ADC1->DR);
  ADC1->CR |= ADC_CR_ADSTART;
  return 30.0f + (raw - cal_30) * (80.0f / (cal_110 - cal_30));
}

void drive_calibrate_(void) {
  uint32_t sum[4] = {0U, 0U, 0U, 0U};

  ADC1->ISR = ADC_ISR_JEOS;
  for (uint32_t k = 0; k < 4096U; k++) {
    ADC1->CR |= ADC_CR_JADSTART;
    while ((ADC1->ISR & ADC_ISR_JEOS) == 0U) {
    }
    ADC1->ISR = ADC_ISR_JEOS;
    sum[0] += ADC1->JDR1;
    sum[1] += ADC1->JDR2;
    sum[2] += ADC1->JDR3;
    sum[3] += ADC1->JDR4;
  }
  while ((ADC1->CR & ADC_CR_JADSTART) != 0U) {
  }

  const uint32_t channel[3] = {BOARD_ADC_PHASE_A_CHANNEL,
                               BOARD_ADC_PHASE_B_CHANNEL,
                               BOARD_ADC_PHASE_C_CHANNEL};
  volatile uint32_t* const ofr[3] = {&ADC1->OFR1, &ADC1->OFR2, &ADC1->OFR3};
  for (uint32_t p = 0; p < 3U; p++) {
    *ofr[p] = ADC_OFR1_OFFSET1_EN | (channel[p] << ADC_OFR1_OFFSET1_CH_Pos) |
              ((sum[p] + 2048U) >> 12U);
  }
  isr_.vbus_v = static_cast<float>(sum[3]) * (kVoltsPerLsb / 4096.0f);
  isr_.inv_vbus = 1.0f / std::max(isr_.vbus_v, 1.0f);

  ADC1->CR |= ADC_CR_ADSTART;
  while ((ADC1->ISR & ADC_ISR_EOC) == 0U) {
  }
  temp_degc_ = drive_temperature_raw_();
}

}  // namespace

void drive_limits(struct control_limits_t& out) {
  drive_board_limits(out, kTs, kPwmPeriodS, 0.95f);
}

void drive_emergency_off(void) {
  drive_outputs_(false);
  board_gate_enable(false);
}

uint32_t drive_overruns(void) { return isr_.overruns; }

uint32_t drive_cycles_max(void) { return isr_.cycles_max; }

uint32_t drive_gate_awake(void) { return drive_bridge_awake(isr_.bridge); }

float drive_temperature_degc(void) {
  if ((ADC1->ISR & ADC_ISR_EOC) != 0U) {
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
  isr_.skip = isr_.skip_next = 0U;
  isr_.overruns = 0U;
  isr_.cycles_max = 0U;
  drive_bridge_init(isr_.bridge, true);

  drive_init_timer_();
  drive_init_adc_();

  // Gate driver awake (its amplifiers too), and configured.
  board_gate_enable(true);
  mucore::platform::delay_us(BOARD_GATE_START_US);
  board_gate_init();

  drive_calibrate_();
  if (BOARD_GATE_OFF_TO_COAST) {
    board_gate_enable(false);
    isr_.bridge.gate_on = false;
  }

  // Hardware triggers from TIM1_TRGO2 from now on, at NVIC priority 0.
  ADC1->JSQR = (ADC1->JSQR & ~ADC_JSQR_JEXTEN_Msk) | ADC_JSQR_JEXTEN_0;
  ADC1->ISR = ADC_ISR_JEOS;
  ADC1->IER = ADC_IER_JEOSIE;
  mucore::irq::attach(ADC1_IRQn, stm32_adc12, 0U);
  TIM1->SR = ~TIM_SR_UIF;
  ADC1->CR |= ADC_CR_JADSTART;
}
