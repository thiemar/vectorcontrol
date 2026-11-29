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
the duties it was chosen for. (The old code flipped CC4P, which is not
preloaded, so for a period the new polarity met the old compare value.)

ADC1 runs from HCLK (72 MHz, the same as TIM1): A, B and C at 7.5 cycles
each, then the bus voltage at 61.5; the temperature sensor is a regular
conversion that the main loop starts and reads, which the injected
sequence interrupts and restarts when it has to.
*/

#include <cstdint>
#include <algorithm>
#include <stm32.h>
#include "hal.h"
#include "drive.h"
#include "drive_board.h"
#include "motor_control_step.h"
#include "protection.h"


static_assert(BOARD_CONTROL_DIV == 1u || BOARD_CONTROL_DIV == 2u,
              "one or two PWM periods per control period");
static_assert(BOARD_DEAD_TIME_NS == 0u,
              "STM32F302 boards: the gate driver inserts the dead time");

#define DRIVE_TIM_HZ 72000000u          /* TIM1 on APB2 at HCLK */
#define DRIVE_ADC_HZ 72000000u          /* ADC12 synchronous, HCLK / 1 */
#define DRIVE_ADC_TEMP_CHANNEL 16u
#define DRIVE_TRIGGER_TIM1_TRGO2 8u     /* JEXTSEL for ADC1 injected */

/* Output compare modes (OCxM) and sample times (SMPx), in ADC cycles */
static constexpr uint32_t kOcPwm1 = 6u;
static constexpr uint32_t kOcPwm2 = 7u;
static constexpr uint32_t kSmp7p5 = 3u;
static constexpr uint32_t kSmp61p5 = 5u;
static constexpr uint32_t kSmp181p5 = 6u;

static constexpr uint32_t kPeriodTicks = DRIVE_TIM_HZ / BOARD_PWM_FREQUENCY_HZ;
static_assert(kPeriodTicks * BOARD_PWM_FREQUENCY_HZ == DRIVE_TIM_HZ &&
              !(kPeriodTicks & 1u), "a whole, even number of ticks per period");
static constexpr int32_t kTop = int32_t(kPeriodTicks / 2u);
static constexpr int32_t kOff = kTop + 1;   /* a compare value never reached */

static constexpr float kPwmPeriodS = 1.0f / float(BOARD_PWM_FREQUENCY_HZ);
static constexpr float kTs = float(BOARD_CONTROL_DIV) * kPwmPeriodS;

/*
Shunt sampling in timer ticks: the settling after a low side turns on, and
the injected conversions that need the shunts (trigger latency about 3
cycles, then A, B and C at 7.5 + 12.5 cycles each, the last one's
conversion excluded)
*/
static constexpr int32_t kSettleTicks =
    int32_t((uint64_t(BOARD_SHUNT_SETTLING_NS) * DRIVE_TIM_HZ + 999999999u) /
            1000000000u);
static constexpr int32_t kSampleTicks =
    int32_t((uint64_t(51u) * DRIVE_TIM_HZ + DRIVE_ADC_HZ - 1u) / DRIVE_ADC_HZ);

static constexpr float kAmpsPerLsb =
    BOARD_ADC_VREF_V / 4096.0f * BOARD_CURRENT_A_PER_V;
static constexpr float kVoltsPerLsb =
    BOARD_ADC_VREF_V / 4096.0f * BOARD_VBUS_V_PER_V;
/* Bus voltage low-pass, about 0.5 ms */
static constexpr float kVbusAlpha = kTs / 0.5e-3f;

#ifdef BOARD_PHASE_CURRENT_TRIP_A
static constexpr int32_t kTripLsb =
    int32_t(BOARD_PHASE_CURRENT_TRIP_A / kAmpsPerLsb);
static_assert(kTripLsb < 2047, "the trip is inside the ADC range");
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
    uint32_t skip;                /* highest duty in force at this sample */
    uint32_t skip_next;           /* and from the next UEV */
    volatile uint32_t overruns;
    volatile uint32_t cycles_max;
} isr_;

/* Main loop state */
static float temp_degc_;


static inline void drive_outputs_(bool on) {
    TIM1->BDTR = on ? TIM_BDTR_MOE : 0u;
}


void drive_limits(struct control_limits_t& out) {
    drive_board_limits(out, kTs, kPwmPeriodS, 0.95f);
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


/*
The sample point for the duties of the next period, in ticks from the UEV
(the trough; the peak is at TOP). The two lower phases must have had their
low sides on for the settling time, and stay on through the conversions,
with no phase switching in between: in the middle window, between the
highest phase's low side turning on (at hi counting up) and off (at hi
counting down), centred on the peak where the mean current is; or, if that
window is too short, before the highest phase switches, once the middle one
has settled. With neither long enough (two phases near 100 %, past about
0.9 modulation), the longer of the two.
*/
static inline void drive_sample_point_(const struct modulator_output_t& m,
                                       int32_t& out_ccr4, int32_t& out_ccr6) {
    const int32_t hi = m.ticks[m.max_phase];
    const int32_t mid = m.ticks[m.mid_phase];
    const int32_t first = hi + kSettleTicks;         /* middle window */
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
    u = std::min(2 * kTop - 1, std::max(int32_t(1), u));

    if (u <= kTop) {
        out_ccr4 = u;
        out_ccr6 = kOff;
    } else {
        out_ccr4 = kOff;
        out_ccr6 = 2 * kTop - u;
    }
}


/* Compare value for a duty: 100 % above TOP, not one tick short of it */
static inline uint32_t drive_compare_(uint16_t ticks) {
    return int32_t(ticks) >= kTop ? uint32_t(kOff) : uint32_t(ticks);
}


/* The control interrupt: ADC1 end of injected sequence, every PWM period */
extern "C" void stm32_adc12(void) {
    struct drive_isr_t& d = isr_;
    const uint32_t start = hal_cycles();

    const int32_t a = int16_t(ADC1->JDR1);
    const int32_t b = int16_t(ADC1->JDR2);
    const int32_t c = int16_t(ADC1->JDR3);
    const uint32_t vbus_lsb = ADC1->JDR4;
    ADC1->ISR = ADC_ISR_JEOS;

    /* The first sample after the UEV: the last step's duties are in force */
    const bool step = TIM1->SR & TIM_SR_UIF;
    if (LIKELY(step)) {
        TIM1->SR = ~TIM_SR_UIF;
        d.skip = d.skip_next;
    }

    /*
    The phase with the shortest low-side window, from the other two (the
    third phase is only ever needed through these two)
    */
    const int32_t ia = d.skip == 0u ? -b - c : a;
    const int32_t ib = d.skip == 1u ? -a - c : b;

#ifdef BOARD_PHASE_CURRENT_TRIP_A
    /*
    No hardware overcurrent protection on this board: a phase over the trip
    switches the bridge off at once, and the core latches the fault at its
    next step
    */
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
    in.i_ab_a[0] = float(ia) * d.amps_per_lsb;
    in.i_ab_a[1] = float(ia + 2 * ib) * d.beta_amps_per_lsb;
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
    } else {
        m.ticks[0] = m.ticks[1] = m.ticks[2] = uint16_t(kTop / 2);
        m.max_phase = 0u;
        m.mid_phase = 1u;
    }

    int32_t ccr4, ccr6;
    drive_sample_point_(m, ccr4, ccr6);
    TIM1->CCR1 = drive_compare_(m.ticks[0]);
    TIM1->CCR2 = drive_compare_(m.ticks[1]);
    TIM1->CCR3 = drive_compare_(m.ticks[2]);
    TIM1->CCR4 = uint32_t(ccr4);
    TIM1->CCR6 = uint32_t(ccr6);
    d.skip_next = m.max_phase;

    /* Past the next UEV: these duties load a period late */
    if (UNLIKELY(TIM1->SR & TIM_SR_UIF)) {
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
    while (hal_cycles() - start < us * (STM32_HCLK_HZ / 1000000u));
}


static void drive_init_timer_(void) {
    /* Centre-aligned mode 1, no prescaler */
    TIM1->CR1 = TIM_CR1_CMS_0;
    TIM1->PSC = 0u;
    TIM1->ARR = uint32_t(kTop);
    TIM1->RCR = 2u * BOARD_CONTROL_DIV - 1u;

    TIM1->CCMR1 = TIM_CCMR1_OC1PE | (kOcPwm1 << TIM_CCMR1_OC1M_Pos) |
                  TIM_CCMR1_OC2PE | (kOcPwm1 << TIM_CCMR1_OC2M_Pos);
    TIM1->CCMR2 = TIM_CCMR2_OC3PE | (kOcPwm1 << TIM_CCMR2_OC3M_Pos) |
                  TIM_CCMR2_OC4PE | (kOcPwm2 << TIM_CCMR2_OC4M_Pos);
    TIM1->CCMR3 = TIM_CCMR3_OC6PE | (kOcPwm2 << TIM_CCMR3_OC6M_Pos);

    /* The zero vector, and a sample just before the peak */
    TIM1->CCR1 = uint32_t(kTop / 2);
    TIM1->CCR2 = uint32_t(kTop / 2);
    TIM1->CCR3 = uint32_t(kTop / 2);
    TIM1->CCR4 = uint32_t(kTop - kSampleTicks / 2);
    TIM1->CCR6 = uint32_t(kOff);

    /*
    Outputs 1-3 enabled, active high; MOE off, so the timer does not drive
    them (OSSI = 0) until the bridge is switched on. OC4 and OC6 only make
    the ADC trigger; their pins are not used.
    */
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E;
    TIM1->BDTR = 0u;
    TIM1->CR2 = TIM_CR2_MMS_1 /* TRGO: update */ |
                (13u << TIM_CR2_MMS2_Pos) /* TRGO2: OC4REF rising or OC6REF falling */;

    /*
    Start, then re-initialise: the counter restarts from 0 with the
    repetition counter reloaded, so every UEV comes at the trough
    */
    TIM1->CR1 |= TIM_CR1_CEN;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = ~TIM_SR_UIF;
}


static void drive_init_adc_(void) {
    /* Voltage regulator on: 10 us worst case */
    ADC1->CR = (ADC1->CR & ~ADC_CR_ADVREGEN) | ADC_CR_ADVREGEN_0;
    drive_delay_us_(10u);

    /* Independent mode, clocked from HCLK / 1; the temperature sensor on */
    ADC1_COMMON->CCR = ADC_CCR_CKMODE_0 /* HCLK / 1 */ | ADC_CCR_TSEN;   /* DUAL 0: independent */

    /* Single conversions, 12 bits right-aligned, software trigger */
    ADC1->CFGR = 0u;                            /* RES 0: 12 bits */

    /* Calibrate (single-ended), then wait a little (errata ES0255 2.2.4) */
    ADC1->CR |= ADC_CR_ADCAL;
    while (ADC1->CR & ADC_CR_ADCAL);
    drive_delay_us_(1u);

    ADC1->CR |= ADC_CR_ADEN;
    while (!(ADC1->ISR & ADC_ISR_ADRDY));

    static_assert(BOARD_ADC_PHASE_A_CHANNEL < 10u &&
                  BOARD_ADC_PHASE_B_CHANNEL < 10u &&
                  BOARD_ADC_PHASE_C_CHANNEL < 10u &&
                  BOARD_ADC_VBUS_CHANNEL < 10u, "channels in SMPR1");
    ADC1->SMPR1 = (kSmp7p5 << (BOARD_ADC_PHASE_A_CHANNEL * 3u)) |
                  (kSmp7p5 << (BOARD_ADC_PHASE_B_CHANNEL * 3u)) |
                  (kSmp7p5 << (BOARD_ADC_PHASE_C_CHANNEL * 3u)) |
                  (kSmp61p5 << (BOARD_ADC_VBUS_CHANNEL * 3u));
    ADC1->SMPR2 = kSmp181p5 << ((DRIVE_ADC_TEMP_CHANNEL - 10u) * 3u);

    /* Regular: the temperature sensor, one conversion */
    ADC1->SQR1 = DRIVE_ADC_TEMP_CHANNEL << ADC_SQR1_SQ1_Pos;

    /* Injected: A, B, C, Vbus; the trigger off until the offsets are known */
    ADC1->JSQR = ((4u - 1u) << ADC_JSQR_JL_Pos) |
                 (DRIVE_TRIGGER_TIM1_TRGO2 << ADC_JSQR_JEXTSEL_Pos) |   /* JEXTEN 0: none yet */
                 (BOARD_ADC_PHASE_A_CHANNEL << ADC_JSQR_JSQ1_Pos) |
                 (BOARD_ADC_PHASE_B_CHANNEL << ADC_JSQR_JSQ2_Pos) |
                 (BOARD_ADC_PHASE_C_CHANNEL << ADC_JSQR_JSQ3_Pos) |
                 (BOARD_ADC_VBUS_CHANNEL << ADC_JSQR_JSQ4_Pos);
}


/* The temperature conversion: raw reading, then start the next */
static float drive_temperature_raw_(void) {
    /* Calibration at 30 and 110 degC, 3.3 V (STM32F302x8 datasheet) */
    const float cal_30 = float(*(volatile const uint16_t*)0x1FFFF7B8u);
    const float cal_110 = float(*(volatile const uint16_t*)0x1FFFF7C2u);
    const float raw = float(ADC1->DR);
    ADC1->CR |= ADC_CR_ADSTART;
    return 30.0f + (raw - cal_30) * (80.0f / (cal_110 - cal_30));
}


float drive_temperature_degc(void) {
    if (ADC1->ISR & ADC_ISR_EOC) {
        temp_degc_ += (drive_temperature_raw_() - temp_degc_) * (1.0f / 64.0f);
    }
    return temp_degc_;
}


/*
Offsets: 4096 software-triggered sequences with the bridge off (about 9 ms),
averaged and written to the ADC's offset registers, so the phase results are
signed and centred on zero. The bus voltage and temperature filters start
from their first readings.
*/
static void drive_calibrate_(void) {
    uint32_t sum[4] = {0u, 0u, 0u, 0u};

    ADC1->ISR = ADC_ISR_JEOS;
    for (uint32_t k = 0; k < 4096u; k++) {
        ADC1->CR |= ADC_CR_JADSTART;
        while (!(ADC1->ISR & ADC_ISR_JEOS));
        ADC1->ISR = ADC_ISR_JEOS;
        sum[0] += ADC1->JDR1;
        sum[1] += ADC1->JDR2;
        sum[2] += ADC1->JDR3;
        sum[3] += ADC1->JDR4;
    }
    while (ADC1->CR & ADC_CR_JADSTART);

    const uint32_t channel[3] = {BOARD_ADC_PHASE_A_CHANNEL,
                                 BOARD_ADC_PHASE_B_CHANNEL,
                                 BOARD_ADC_PHASE_C_CHANNEL};
    /* OFR2 and OFR3 have OFR1's layout */
    volatile uint32_t* const ofr[3] = {&ADC1->OFR1, &ADC1->OFR2, &ADC1->OFR3};
    for (uint32_t p = 0; p < 3u; p++) {
        *ofr[p] = ADC_OFR1_OFFSET1_EN | (channel[p] << ADC_OFR1_OFFSET1_CH_Pos) |
                  ((sum[p] + 2048u) >> 12u);
    }
    isr_.vbus_v = float(sum[3]) * (kVoltsPerLsb / 4096.0f);
    isr_.inv_vbus = 1.0f / std::max(isr_.vbus_v, 1.0f);

    ADC1->CR |= ADC_CR_ADSTART;
    while (!(ADC1->ISR & ADC_ISR_EOC));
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
    isr_.skip = isr_.skip_next = 0u;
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

    /* Hardware triggers from TIM1_TRGO2 from now on, the interrupt at each */
    ADC1->JSQR = (ADC1->JSQR & ~ADC_JSQR_JEXTEN) | ADC_JSQR_JEXTEN_0;
    ADC1->ISR = ADC_ISR_JEOS;
    ADC1->IER = ADC_IER_JEOSIE;
    NVIC_SetPriority(STM32_IRQ_DRIVE, NVIC_PRIORITY_HIGHEST);
    NVIC_EnableIRQ(STM32_IRQ_DRIVE);
    TIM1->SR = ~TIM_SR_UIF;
    ADC1->CR |= ADC_CR_JADSTART;
}
