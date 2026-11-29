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

#include <algorithm>
#include <cmath>
#include "fixed.h"
#include "park.h"
#include "identifier.h"


/* Test lengths: AC tests run this many cycles (at least AC_MIN_SAMPLES) */
#define ID_AC_CYCLES 16.0f
#define ID_AC_MIN_SAMPLES 512u
#define ID_DC_SECONDS 0.02f
#define ID_MAX_RETRIES 6u

/* Parameter ranges (configuration.cpp: mot_rs, mot_ls) */
#define ID_R_MIN 1e-3f
#define ID_R_MAX 20.0f
#define ID_L_MIN 1e-6f
#define ID_L_MAX 1e-2f


bool MotorIdentifier::plausible(float rs_r, float ls_h, float t_s) {
    return rs_r >= ID_R_MIN && rs_r <= ID_R_MAX &&
           ls_h >= ID_L_MIN && ls_h <= ID_L_MAX &&
           rs_r * t_s < 0.5f * ls_h;
}


/*
sin and cos by their series, for |x| up to pi / 2 (to about 1e-7): the
tests' rotations, once, in the main context. sin_cos (fixed.h) is good to
about 1e-3, which a phasor turned by it every step would accumulate.
*/
static void series_sin_cos_(float& out_s, float& out_c, float x) {
    const float x2 = x * x;
    out_s = x * (1.0f - x2 / 6.0f * (1.0f - x2 / 20.0f * (1.0f - x2 / 42.0f *
            (1.0f - x2 / 72.0f * (1.0f - x2 / 110.0f)))));
    out_c = 1.0f - x2 / 2.0f * (1.0f - x2 / 12.0f * (1.0f - x2 / 30.0f *
            (1.0f - x2 / 56.0f * (1.0f - x2 / 90.0f))));
}


void MotorIdentifier::configure(float t_s, float pwm_period_s,
                                const struct identifier_limits_t& limits) {
    /*
    The output applies from the next update event, P / 2 before the next
    sample, for a whole period: its middle is 3 T / 2 - P / 2 after this
    sample. The newest output covers w of a sampling interval.
    */
    const float lead = 1.5f - 0.5f * pwm_period_s / t_s;
    const float w = 0.5f * pwm_period_s / t_s;

    t_s_ = t_s;
    limits_ = limits;
    phase_ = PHASE_FAILED;
    test_ = &tests_[4];

    for (uint32_t k = 0; k < 4u; k++) {
        struct test_t& x = tests_[k];
        const float f = limits.start_frequency_hz / float(1u << k);
        const float d = float(2.0 * M_PI) * f * t_s;
        series_sin_cos_(x.step_s, x.step_c, d);
        series_sin_cos_(x.half_s, x.half_c, 0.5f * d);
        series_sin_cos_(x.lead_s, x.lead_c, d * lead);
        /* end_test_ has the model */
        x.k_r = (1.0f - w) * x.step_c + w;
        x.k_i = -(1.0f - w) * x.step_s;
        x.l_scale = t_s / (2.0f * x.half_s);
        x.samples = std::max<uint32_t>(ID_AC_MIN_SAMPLES,
                                       uint32_t(ID_AC_CYCLES / (f * t_s)));
    }

    /* DC: along alpha, so no phase current is near zero */
    struct test_t& dc = tests_[4];
    dc.step_s = dc.half_s = dc.lead_s = 0.0f;
    dc.step_c = dc.half_c = dc.lead_c = 1.0f;
    dc.k_r = dc.k_i = dc.l_scale = 0.0f;
    dc.samples = uint32_t(ID_DC_SECONDS / t_s);

    for (uint32_t k = 0; k < 5u; k++) {
        /* The second half of a test is averaged */
        inv_counts_[k] = 1.0f / float(tests_[k].samples - tests_[k].samples / 2u);
    }
    floor_a_ = std::max(limits.min_current_a, 0.25f * limits.max_current_a);
}


void MotorIdentifier::start(void) {
    phase_ = PHASE_AC;
    ac_index_ = 0u;
    retries_ = 0u;
    v_ = limits_.start_voltage_v;
    phasor_[0] = 0.0f;
    phasor_[1] = 1.0f;
    rs_r_ = ls_h_ = 0.0f;
    begin_test_();
}


void MotorIdentifier::begin_test_(void) {
    samples_ = 0u;
    acc_[0] = acc_[1] = 0.0f;
    if (phase_ == PHASE_AC) {
        test_ = &tests_[ac_index_];
        inv_count_ = inv_counts_[ac_index_];
    } else {
        test_ = &tests_[4];
        inv_count_ = inv_counts_[4];
        phasor_[0] = 0.0f;
        phasor_[1] = 1.0f;
    }
}


/* (s, c) turned by the rotation (rs, rc) */
static inline void turn_(float& out_s, float& out_c, float s, float c,
                         float rs, float rc) {
    out_s = s * rc + c * rs;
    out_c = c * rc - s * rs;
}


void MotorIdentifier::update(const float i_ab[2], float out_v_ab[2],
                             float out_i_ab[2]) {
    float s, c;

    out_i_ab[0] = i_ab[0];
    out_i_ab[1] = i_ab[1];
    if (phase_ >= PHASE_DONE) {
        out_v_ab[0] = out_v_ab[1] = 0.0f;
        return;
    }

    const float i_sq = i_ab[0] * i_ab[0] + i_ab[1] * i_ab[1];
    const float i_max = limits_.max_current_a;

    if (i_sq > 4.0f * i_max * i_max) {
        /* A single sample far over: halve the voltage and start again */
        lower_or_fail_(true);
    } else {
        const struct test_t& x = *test_;
        if (samples_ >= x.samples / 2u) {
            /* The current in the frame of the last output's angle plus half a step */
            turn_(s, c, phasor_[0], phasor_[1], x.half_s, x.half_c);
            acc_[0] += i_ab[0] * c + i_ab[1] * s;
            acc_[1] += i_ab[1] * c - i_ab[0] * s;
        }
        if (++samples_ >= x.samples) {
            end_test_();
        }
    }

    if (phase_ >= PHASE_DONE) {
        out_v_ab[0] = out_v_ab[1] = 0.0f;
        return;
    }

    /* The next output's angle, its magnitude held at one */
    const struct test_t& x = *test_;
    turn_(s, c, phasor_[0], phasor_[1], x.step_s, x.step_c);
    const float norm = 1.5f - 0.5f * (s * s + c * c);
    phasor_[0] = s = s * norm;
    phasor_[1] = c = c * norm;
    const float v = phase_ == PHASE_DC2 ? 2.0f * v_ : v_;
    out_v_ab[0] = v * c;
    out_v_ab[1] = v * s;

    /*
    The current over the next output, for the drive's dead-time
    compensation. In an AC test it turns with the voltage, and is given at
    least the test's lowest current: within the compensation band the dead
    time acts as a resistance far larger than a low-resistance winding's,
    and a small test voltage would hold the current there. Below a quarter
    of that the measured current's direction is noise, and the voltage's is
    used (a current held by the dead time is in phase with it). In a DC test
    it is given well beyond the compensation band, so the compensation is the
    same in both DC tests and cancels with the dead time in R.
    */
    if (phase_ == PHASE_AC) {
        const float floor_a = floor_a_;
        if (i_sq > 0.0625f * floor_a * floor_a) {
            const float scale = i_sq < floor_a * floor_a ?
                                floor_a / std::sqrt(i_sq) : 1.0f;
            out_i_ab[0] = scale * (i_ab[0] * x.lead_c - i_ab[1] * x.lead_s);
            out_i_ab[1] = scale * (i_ab[0] * x.lead_s + i_ab[1] * x.lead_c);
        } else {
            turn_(s, c, s, c, x.half_s, x.half_c);
            out_i_ab[0] = floor_a * c;
            out_i_ab[1] = floor_a * s;
        }
    } else {
        out_i_ab[0] = 4.0f * i_max;
        out_i_ab[1] = 0.0f;
    }
}


void MotorIdentifier::end_test_(void) {
    const float i_d = acc_[0] * inv_count_, i_q = acc_[1] * inv_count_;
    const float i_min = limits_.min_current_a;
    const float i_max = limits_.max_current_a;
    const bool ac = phase_ == PHASE_AC;
    float high, low;

    if (phase_ == PHASE_DC2) {
        /* Twice the first DC test's voltage: within the overcurrent guard */
        dc_v_[1] = 2.0f * v_;
        dc_i_[1] = i_d;
        finish_();
        return;
    }

    /*
    The fundamental's amplitude (AC) or the current along the vector (DC),
    squared
    */
    const float level_sq = ac ? i_d * i_d + i_q * i_q : i_d * i_d;
    high = ac ? i_max : 0.5f * i_max;   /* DC1: room for DC2 */
    /* AC: a quarter of the limit, so the dead time's error is small */
    low = ac ? floor_a_ : i_min;
    if (!ac && v_ <= limits_.min_voltage_v) {
        /* A low-resistance motor at the lowest voltage: DC2 to 2 i_max */
        high = i_max;
    }
    if (v_ >= limits_.max_voltage_v) {
        /* A high-impedance motor at the highest voltage: less will do */
        low = 0.25f * i_min;
    }

    if (level_sq > high * high || level_sq < low * low) {
        lower_or_fail_(level_sq > high * high);
        return;
    }

    retries_ = 0u;
    if (ac) {
        /*
        The model the observer uses, between samples k-1 and k:

            L (i_k - i_k-1) / T + R (i_k + i_k-1) / 2
                = (1 - w) v_k-2 + w v_k-1

        For v_k = V e^(j k d) and the current A in the frame of v_k-1 plus
        d / 2, that is
            j (2 L / T) sin(d / 2) + R cos(d / 2) = V K / A,
            K = (1 - w) e^(-j d) + w
        so L comes from the imaginary part. A voltage error in phase with
        the current (the dead time, the switches' drop) changes the real part,
        R, and leaves L alone (to the extent the error follows the current).
        */
        const struct test_t& x = *test_;
        inductance_[ac_index_] = v_ * (x.k_i * i_d - x.k_r * i_q) *
                                 x.l_scale / level_sq;
        if (++ac_index_ >= 4u) {
            /* The DC tests start low: the AC voltage can be far too much */
            phase_ = PHASE_DC1;
            v_ = limits_.min_voltage_v;
        }
    } else {
        dc_v_[0] = v_;
        dc_i_[0] = i_d;
        phase_ = PHASE_DC2;
    }
    begin_test_();
}


void MotorIdentifier::lower_or_fail_(bool high) {
    if (phase_ == PHASE_DC2 || retries_ >= ID_MAX_RETRIES ||
            (high && v_ <= limits_.min_voltage_v) ||
            (!high && v_ >= limits_.max_voltage_v)) {
        phase_ = PHASE_FAILED;
        return;
    }
    v_ = high ? std::max(limits_.min_voltage_v, 0.5f * v_) :
                std::min(limits_.max_voltage_v, 2.0f * v_);
    retries_++;
    begin_test_();
}


void MotorIdentifier::finish_(void) {
    float w, sum_wx, di;

    /*
    L: the four tests weighted by w^2 (a least-squares line w L through the
    reactances), as the higher frequencies measure it best; the weights sum
    to 1 + 1/4 + 1/16 + 1/64
    */
    sum_wx = 0.0f;
    w = 1.0f;
    for (uint32_t k = 0; k < 4u; k++) {
        sum_wx += w * inductance_[k];
        w *= 0.25f;
    }
    ls_h_ = sum_wx * (64.0f / 85.0f);

    /* R: the DC slope, which the dead-time drop does not bias */
    di = dc_i_[1] - dc_i_[0];
    rs_r_ = std::abs(di) > 1e-3f ? (dc_v_[1] - dc_v_[0]) / di : 0.0f;

    phase_ = plausible(rs_r_, ls_h_, t_s_) ? PHASE_DONE : PHASE_FAILED;
}
