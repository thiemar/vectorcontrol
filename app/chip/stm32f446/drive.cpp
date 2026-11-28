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

Two shunts: phases A and B are sampled at the peak, so their low-side
windows must cover the dead time, the amplifiers' settling and the sample.
Where A or B would need a longer duty, the common mode is moved down (the
line voltages stay the same) as far as the lowest phase allows, so the
limit applies only from about 0.9 modulation up (control_limits_t).

ADC clock PCLK2 / 4 = 22.5 MHz, 15-cycle samples. The MCU's temperature
sensor (ADC1_IN18) is a regular conversion of ADC1 that the main loop
starts and reads.
*/

#include <cstdint>
#include <algorithm>
#include <stm32.h>
#include <stm32_adc.h>
#include <irq.h>
#include "hal.h"
#include "drive.h"
#include "drive_board.h"
#include "motor_control_step.h"
#include "protection.h"


static_assert(BOARD_CONTROL_DIV == 1u || BOARD_CONTROL_DIV == 2u,
              "one or two PWM periods per control period");

#define DRIVE_TIM_CLK_HZ STM32_APB2_TIM1_CLKIN   /* 180 MHz: dead time */
#define DRIVE_TIM_PSC 4u
#define DRIVE_TIM_HZ (DRIVE_TIM_CLK_HZ / DRIVE_TIM_PSC)   /* counter: 45 MHz */
#define DRIVE_ADC_HZ (STM32_PCLK2_FREQUENCY / 4u)         /* 22.5 MHz */
#define DRIVE_ADC_TEMP_CHANNEL 18u

static constexpr uint32_t kPeriodTicks = DRIVE_TIM_HZ / BOARD_PWM_FREQUENCY_HZ;
static_assert(kPeriodTicks * BOARD_PWM_FREQUENCY_HZ == DRIVE_TIM_HZ &&
              !(kPeriodTicks & 1u), "a whole, even number of ticks per period");
static constexpr int32_t kTop = int32_t(kPeriodTicks / 2u);
static constexpr int32_t kOff = kTop + 1;   /* a compare value never reached */

static constexpr float kPwmPeriodS = 1.0f / float(BOARD_PWM_FREQUENCY_HZ);
static constexpr float kTs = float(BOARD_CONTROL_DIV) * kPwmPeriodS;

/*
Dead time in units of tDTS = 2 / 180 MHz (CKD = 2), below 128 so the
generator counts linearly. (The old code counted it in the 45 MHz counter
clock, so the board ran with a quarter of the 800 ns it meant to.)
*/
static constexpr uint32_t kDeadTimeDts =
    uint32_t((uint64_t(BOARD_DEAD_TIME_NS) * (DRIVE_TIM_CLK_HZ / 2u) +
              500000000u) / 1000000000u);
static_assert(kDeadTimeDts < 128u, "dead time in the generator's linear range");

/*
The longest duty phases A and B may have: the low side must be on, after
the dead time and the settling, before the sample just after the peak, and
stay on to its end (2 ADC cycles of trigger latency, 15 of sampling)
*/
static constexpr int32_t kDeadTicks =
    int32_t((uint64_t(BOARD_DEAD_TIME_NS) * DRIVE_TIM_HZ + 999999999u) /
            1000000000u);
static constexpr int32_t kSettleTicks =
    int32_t((uint64_t(BOARD_SHUNT_SETTLING_NS) * DRIVE_TIM_HZ + 999999999u) /
            1000000000u);
static constexpr int32_t kSampleTicks =
    int32_t((uint64_t(17u) * DRIVE_TIM_HZ + DRIVE_ADC_HZ - 1u) / DRIVE_ADC_HZ);
static constexpr int32_t kMaxAbTicks =
    std::min(kTop + 1 - kDeadTicks - kSettleTicks, kTop - 1 - kSampleTicks);

static constexpr float kAmpsPerLsb =
    BOARD_ADC_VREF_V / 4096.0f * BOARD_CURRENT_A_PER_V;
static constexpr float kVoltsPerLsb =
    BOARD_ADC_VREF_V / 4096.0f * BOARD_VBUS_V_PER_V;
static constexpr float kVbusAlpha = kTs / 0.5e-3f;

#ifdef BOARD_PHASE_CURRENT_TRIP_A
static constexpr int32_t kTripLsb =
    int32_t(BOARD_PHASE_CURRENT_TRIP_A / kAmpsPerLsb);
#endif

static constexpr struct modulator_config_t kModulator =
    drive_board_modulator(float(kTop), kPwmPeriodS);
static constexpr uint32_t kWakeSteps = drive_wake_steps(kTs);


/*
Control interrupt state, in one block so that the interrupt reaches all of
it from one address, with its scale factors (from RAM, not the flash
literal pool)
*/
static struct drive_isr_t {
    MotorControl* core;
    float amps_per_lsb;           /* kAmpsPerLsb */
    float beta_amps_per_lsb;      /* and / sqrt(3), for i_a + 2 i_b */
    float volts_per_lsb;          /* kVoltsPerLsb */
    float vbus_alpha;             /* kVbusAlpha */
    struct drive_bridge_state_t bridge;
    float vbus_v;
    float inv_vbus;               /* 1 / max(vbus_v, 1), from the last step */
    uint32_t pending_fault;       /* from the trip, for the next step */
    volatile uint32_t overruns;
    volatile uint32_t cycles_max;
} isr_;

/* Main loop state */
static float temp_degc_;


static inline void drive_outputs_(bool on) {
    putreg32(kDeadTimeDts | (on ? ATIM_BDTR_MOE : 0u), STM32_TIM1_BDTR);
}


void drive_limits(struct control_limits_t& out) {
    drive_board_limits(out, kTs, kPwmPeriodS,
                       std::min(0.95f, float(kMaxAbTicks) / float(kTop)));
}


void drive_emergency_off(void) {
    drive_outputs_(false);
    board_gate_enable(false);
}


uint32_t drive_overruns(void) {
    return isr_.overruns;
}


uint32_t drive_cycles_max(void) {
    return isr_.cycles_max;
}


uint32_t drive_gate_awake(void) {
    return drive_bridge_awake(isr_.bridge);
}


/* Keep A and B within kMaxAbTicks, moving the common mode first */
static inline void drive_limit_ab_(uint16_t t[3]) {
    const int32_t over = int32_t(std::max(t[0], t[1])) - kMaxAbTicks;
    if (over > 0) {
        const int32_t shift =
            std::min(over, int32_t(std::min(t[0], std::min(t[1], t[2]))));
        for (uint32_t p = 0; p < 3u; p++) {
            t[p] = uint16_t(t[p] - shift);
        }
        t[0] = uint16_t(std::min(int32_t(t[0]), kMaxAbTicks));
        t[1] = uint16_t(std::min(int32_t(t[1]), kMaxAbTicks));
    }
}


/* Compare value for a duty: 100 % above TOP, not one tick short of it */
static inline uint32_t drive_compare_(uint16_t ticks) {
    return int32_t(ticks) >= kTop ? uint32_t(kOff) : uint32_t(ticks);
}


/* The control interrupt: ADC1 end of injected conversion, every PWM period */
extern "C" void stm32_adc(void) {
    struct drive_isr_t& d = isr_;
    const uint32_t start = hal_cycles();

    const int32_t a = int16_t(getreg32(STM32_ADC1_JDR1));
    const int32_t b = int16_t(getreg32(STM32_ADC2_JDR1));
    const uint32_t vbus_lsb = getreg32(STM32_ADC3_JDR1);
    putreg32(~ADC_SR_JEOC, STM32_ADC1_SR);

    const bool step = getreg32(STM32_TIM1_SR) & ATIM_SR_UIF;
    if (LIKELY(step)) {
        putreg32(~ATIM_SR_UIF, STM32_TIM1_SR);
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
    in.i_ab_a[0] = float(a) * d.amps_per_lsb;
    in.i_ab_a[1] = float(a + 2 * b) * d.beta_amps_per_lsb;
    d.vbus_v += (float(vbus_lsb) * d.volts_per_lsb - d.vbus_v) * d.vbus_alpha;
    in.vbus_v = d.vbus_v;
    in.fault = d.pending_fault;
    d.pending_fault = 0u;
    in.bridge_ready = drive_bridge_ready(d.bridge);

    struct drive_output_t out;
    d.core->step(in, out);

    struct modulator_output_t m;
    if (LIKELY(drive_bridge_apply(d.bridge, out.bridge, kWakeSteps,
                                  [](bool on) { drive_outputs_(on); }))) {
        modulator_update(kModulator, out.v_ab_v, out.i_ab_a, d.inv_vbus, m);
        drive_limit_ab_(m.ticks);
    } else {
        m.ticks[0] = m.ticks[1] = m.ticks[2] = uint16_t(kTop / 2);
    }

    putreg32(drive_compare_(m.ticks[0]), STM32_TIM1_CCR1);
    putreg32(drive_compare_(m.ticks[1]), STM32_TIM1_CCR2);
    putreg32(drive_compare_(m.ticks[2]), STM32_TIM1_CCR3);

    if (UNLIKELY(getreg32(STM32_TIM1_SR) & ATIM_SR_UIF)) {
        d.overruns = d.overruns + 1u;
    }

    /* The rest of the step, which does not change the output (inline too) */
    d.core->finish();
    /* The modulator's scale for the next step, off the path to the duties */
    d.inv_vbus = 1.0f / std::max(d.vbus_v, 1.0f);

    const uint32_t cycles = hal_cycles() - start;
    if (cycles > d.cycles_max) {
        d.cycles_max = cycles;
    }
}


static void drive_delay_us_(uint32_t us) {
    const uint32_t start = hal_cycles();
    while (hal_cycles() - start < us * (STM32_HCLK_FREQUENCY / 1000000u));
}


static void drive_init_timer_(void) {
    /* Centre-aligned mode 1; dead time clock 2 / CK_INT */
    putreg32(ATIM_CR1_CENTER1 | ATIM_CR1_2TCKINT, STM32_TIM1_CR1);
    putreg32(DRIVE_TIM_PSC - 1u, STM32_TIM1_PSC);
    putreg32(uint32_t(kTop), STM32_TIM1_ARR);
    putreg32(2u * BOARD_CONTROL_DIV - 1u, STM32_TIM1_RCR);

    putreg32(ATIM_CCMR1_OC1PE | (ATIM_CCMR_MODE_PWM1 << ATIM_CCMR1_OC1M_SHIFT) |
             ATIM_CCMR1_OC2PE | (ATIM_CCMR_MODE_PWM1 << ATIM_CCMR1_OC2M_SHIFT),
             STM32_TIM1_CCMR1);
    putreg32(ATIM_CCMR2_OC3PE | (ATIM_CCMR_MODE_PWM1 << ATIM_CCMR2_OC3M_SHIFT) |
             ATIM_CCMR2_OC4PE | (ATIM_CCMR_MODE_PWM1 << ATIM_CCMR2_OC4M_SHIFT),
             STM32_TIM1_CCMR2);

    putreg32(uint32_t(kTop / 2), STM32_TIM1_CCR1);
    putreg32(uint32_t(kTop / 2), STM32_TIM1_CCR2);
    putreg32(uint32_t(kTop / 2), STM32_TIM1_CCR3);
    putreg32(uint32_t(kTop - 1), STM32_TIM1_CCR4);

    /*
    High and low outputs enabled, active high; MOE off, so the timer does
    not drive them (OSSI = 0) until the bridge is switched on. OC4 makes the
    ADC trigger only.
    */
    putreg32(ATIM_CCER_CC1E | ATIM_CCER_CC1NE | ATIM_CCER_CC2E |
             ATIM_CCER_CC2NE | ATIM_CCER_CC3E | ATIM_CCER_CC3NE |
             ATIM_CCER_CC4E, STM32_TIM1_CCER);
    drive_outputs_(false);
    putreg32(ATIM_CR2_MMS_UPDATE, STM32_TIM1_CR2);

    /* Start, then re-initialise so every UEV comes at the trough */
    putreg32(getreg32(STM32_TIM1_CR1) | ATIM_CR1_CEN, STM32_TIM1_CR1);
    putreg32(ATIM_EGR_UG, STM32_TIM1_EGR);
    putreg32(~ATIM_SR_UIF, STM32_TIM1_SR);
}


static void drive_init_adc_(void) {
    /* PCLK2 / 4; the temperature sensor on; independent until configured */
    putreg32(ADC_CCR_ADCPRE_DIV4 | ADC_CCR_TSVREFE, STM32_ADC_CCR);

    putreg32(ADC_CR1_RES_12BIT, STM32_ADC1_CR1);
    putreg32(ADC_CR1_RES_12BIT, STM32_ADC2_CR1);
    putreg32(ADC_CR1_RES_12BIT, STM32_ADC3_CR1);

    /* ADC1 starts the injected group for all three; no trigger yet */
    putreg32(ADC_CR2_JEXTSEL_T1CC4 | ADC_CR2_JEXTEN_NONE, STM32_ADC1_CR2);

    /*
    15 cycles for the shunts and the bus (simultaneous conversions sample
    together); 480 for the temperature sensor, which needs 10 us
    */
    const uint32_t smpr1 = (ADC_SMPR_15 << ADC_SMPR1_SMP11_SHIFT) |
                           (ADC_SMPR_15 << ADC_SMPR1_SMP12_SHIFT) |
                           (ADC_SMPR_15 << ADC_SMPR1_SMP13_SHIFT);
    static_assert(BOARD_ADC_PHASE_A_CHANNEL >= 11u &&
                  BOARD_ADC_PHASE_A_CHANNEL <= 13u &&
                  BOARD_ADC_PHASE_B_CHANNEL >= 11u &&
                  BOARD_ADC_PHASE_B_CHANNEL <= 13u &&
                  BOARD_ADC_VBUS_CHANNEL >= 11u &&
                  BOARD_ADC_VBUS_CHANNEL <= 13u, "channels 11-13 (SMPR1)");
    /* Channel 18 is bits 24-26 (the arch header's shift is wrong) */
    putreg32(smpr1 | (ADC_SMPR_480 << 24u), STM32_ADC1_SMPR1);
    putreg32(smpr1, STM32_ADC2_SMPR1);
    putreg32(smpr1, STM32_ADC3_SMPR1);

    /* Regular (ADC1): the temperature sensor, one conversion */
    putreg32(0u, STM32_ADC1_SQR1);
    putreg32(DRIVE_ADC_TEMP_CHANNEL << ADC_SQR3_SQ1_SHIFT, STM32_ADC1_SQR3);

    /* Injected: one conversion each (JL = 0 converts JSQ4) */
    putreg32(BOARD_ADC_PHASE_A_CHANNEL << ADC_JSQR_JSQ4_SHIFT, STM32_ADC1_JSQR);
    putreg32(BOARD_ADC_PHASE_B_CHANNEL << ADC_JSQR_JSQ4_SHIFT, STM32_ADC2_JSQR);
    putreg32(BOARD_ADC_VBUS_CHANNEL << ADC_JSQR_JSQ4_SHIFT, STM32_ADC3_JSQR);

    putreg32(getreg32(STM32_ADC1_CR2) | ADC_CR2_ADON, STM32_ADC1_CR2);
    putreg32(getreg32(STM32_ADC2_CR2) | ADC_CR2_ADON, STM32_ADC2_CR2);
    putreg32(getreg32(STM32_ADC3_CR2) | ADC_CR2_ADON, STM32_ADC3_CR2);
    drive_delay_us_(10u);

    /* Triple injected simultaneous mode, once configured */
    putreg32(getreg32(STM32_ADC_CCR) | ADC_CCR_MULTI_ISM3, STM32_ADC_CCR);
}


static float drive_temperature_raw_(void) {
    /* Calibration at 30 and 110 degC, 3.3 V (STM32F446 datasheet) */
    const float cal_30 = float(*(volatile const uint16_t*)0x1FFF7A2Cu);
    const float cal_110 = float(*(volatile const uint16_t*)0x1FFF7A2Eu);
    const float raw = float(getreg32(STM32_ADC1_DR) & 0xFFFu);
    putreg32(getreg32(STM32_ADC1_CR2) | ADC_CR2_SWSTART, STM32_ADC1_CR2);
    return 30.0f + (raw - cal_30) * (80.0f / (cal_110 - cal_30));
}


float drive_temperature_degc(void) {
    if (getreg32(STM32_ADC1_SR) & ADC_SR_EOC) {
        temp_degc_ += (drive_temperature_raw_() - temp_degc_) * (1.0f / 64.0f);
    }
    return temp_degc_;
}


/*
Offsets: 4096 software-triggered conversions with the bridge off (about
6 ms), averaged into the injected offset registers, so the shunt results
are signed and centred on zero
*/
static void drive_calibrate_(void) {
    uint32_t sum[3] = {0u, 0u, 0u};

    for (uint32_t k = 0; k < 4096u; k++) {
        putreg32(~ADC_SR_JEOC, STM32_ADC1_SR);
        putreg32(getreg32(STM32_ADC1_CR2) | ADC_CR2_JSWSTART, STM32_ADC1_CR2);
        while (!(getreg32(STM32_ADC1_SR) & ADC_SR_JEOC));
        sum[0] += getreg32(STM32_ADC1_JDR1);
        sum[1] += getreg32(STM32_ADC2_JDR1);
        sum[2] += getreg32(STM32_ADC3_JDR1);
    }
    putreg32(~ADC_SR_JEOC, STM32_ADC1_SR);

    putreg32((sum[0] + 2048u) >> 12u, STM32_ADC1_JOFR1);
    putreg32((sum[1] + 2048u) >> 12u, STM32_ADC2_JOFR1);
    isr_.vbus_v = float(sum[2]) * (kVoltsPerLsb / 4096.0f);
    isr_.inv_vbus = 1.0f / std::max(isr_.vbus_v, 1.0f);

    putreg32(getreg32(STM32_ADC1_CR2) | ADC_CR2_SWSTART, STM32_ADC1_CR2);
    while (!(getreg32(STM32_ADC1_SR) & ADC_SR_EOC));
    temp_degc_ = drive_temperature_raw_();
}


void drive_start(MotorControl& core) {
    isr_.core = &core;
    isr_.amps_per_lsb = kAmpsPerLsb;
    isr_.beta_amps_per_lsb = float(BOARD_ADC_VREF_V / 4096.0 *
                                   BOARD_CURRENT_A_PER_V / 1.7320508075688772);
    isr_.volts_per_lsb = kVoltsPerLsb;
    isr_.vbus_alpha = kVbusAlpha;
    isr_.pending_fault = 0u;
    isr_.overruns = 0u;
    isr_.cycles_max = 0u;
    drive_bridge_init(isr_.bridge, true);

    drive_init_timer_();
    drive_init_adc_();

    /* The gate driver awake (its amplifiers too), and configured */
    board_gate_enable(true);
    drive_delay_us_(BOARD_GATE_START_US);
    board_gate_init();

    drive_calibrate_();
    if (BOARD_GATE_OFF_TO_COAST) {
        board_gate_enable(false);
        isr_.bridge.gate_on = false;
    }

    /* Hardware triggers from TIM1 OC4 from now on, the interrupt at each */
    putreg32(getreg32(STM32_ADC1_CR1) | ADC_CR1_JEOCIE, STM32_ADC1_CR1);
    up_prioritize_irq(STM32_IRQ_ADC, NVIC_SYSH_PRIORITY_MAX);
    up_enable_irq(STM32_IRQ_ADC);
    putreg32(~ATIM_SR_UIF, STM32_TIM1_SR);
    putreg32(getreg32(STM32_ADC1_CR2) | ADC_CR2_JEXTEN_RISING, STM32_ADC1_CR2);
}
