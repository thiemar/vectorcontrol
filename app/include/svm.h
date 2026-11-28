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

#pragma once

#include <cstdint>
#include <algorithm>
#include "fixed.h"


/*
Space-vector modulation and the per-phase corrections around it, for the
chip drives (app/src/stm32f30x/drive.cpp, app/src/stm32f4/drive.cpp).
Portable and inline: the drives call it from the control interrupt, and the
host tests check it.

Units as in motor_control.h: v_ab is a line-to-line amplitude, so |v| = Vbus
is the edge of linear modulation. Min-max injection centres the three phase
voltages in the bus: duty_p = 1/2 + (v_p - (max + min) / 2) / Vbus, with v_p
the phase voltages (amplitude |v| / sqrt(3)).

Dead time (review issue 14): while both switches of a leg are off, the
phase current's direction sets the leg voltage, so a phase sourcing current
loses dead_time / P of its duty and one sinking current gains it. The
correction adds that back per phase from the current expected over the
period (the control core supplies it), ramping linearly through zero over
the band where the expected current's sign is uncertain. It used to be a
dead band on alpha and beta separately, which does not follow the phases.

Phase currents: with three low-side shunts, the phase with the highest duty
has the shortest low-side window at the sample, so its reading is left out
and rebuilt from the other two (they sum to zero); the drive passes the
index from the duties that were in force at the sample.
*/


struct modulator_config_t {
    float full_ticks;            /* compare value for 100 % duty */
    float dead_time_frac;        /* dead time / PWM period: duty per phase */
    float inv_band_a;            /* 1 / the current over which it ramps */
};


struct modulator_output_t {
    uint16_t ticks[3];           /* compare values, phases A, B, C */
    uint8_t max_phase;           /* the phase with the highest duty */
    uint8_t mid_phase;           /* and the next */
};


static inline float modulator_clamp_(float x, float lo, float hi) {
    return std::min(hi, std::max(lo, x));
}


/* Phase quantities from alpha-beta (amplitude invariant) */
static inline void modulator_phases_(float out[3], const float ab[2]) {
    out[0] = ab[0];
    out[1] = -0.5f * ab[0] + 0.866025404f * ab[1];
    out[2] = -0.5f * ab[0] - 0.866025404f * ab[1];
}


inline void modulator_update(const struct modulator_config_t& config,
                             const float v_ab_v[2], const float i_ab_a[2],
                             float inv_vbus,
                             struct modulator_output_t& out) {
    float v[3], i[3], d[3];
    uint8_t hi, mid, lo;

    /* Phase voltages, per unit of the bus */
    const float k = float(1.0 / 1.7320508075688772) * inv_vbus;
    const float ab[2] = {v_ab_v[0] * k, v_ab_v[1] * k};
    modulator_phases_(v, ab);
    modulator_phases_(i, i_ab_a);

    /* Order the phases by voltage */
    hi = 0u;
    lo = 0u;
    if (v[1] > v[hi]) { hi = 1u; }
    if (v[2] > v[hi]) { hi = 2u; }
    if (v[1] < v[lo]) { lo = 1u; }
    if (v[2] < v[lo]) { lo = 2u; }
    if (hi == lo) {
        /* All equal (the zero vector) */
        lo = 2u;
        hi = 0u;
    }
    mid = uint8_t(3u - hi - lo);

    const float offset = 0.5f - 0.5f * (v[hi] + v[lo]);
    for (uint32_t p = 0; p < 3u; p++) {
        d[p] = v[p] + offset +
               config.dead_time_frac *
               modulator_clamp_(i[p] * config.inv_band_a, -1.0f, 1.0f);
        d[p] = modulator_clamp_(d[p], 0.0f, 1.0f);
        out.ticks[p] = uint16_t(d[p] * config.full_ticks + 0.5f);
    }
    out.max_phase = hi;
    out.mid_phase = mid;
}


/*
Phase currents (A, B, C, from the shunts) to alpha-beta, leaving out the
phase that had the highest duty: i_alpha = i_a, i_beta = (i_a + 2 i_b) /
sqrt(3), with i_a + i_b + i_c = 0.
*/
inline void modulator_currents(float out_i_ab[2], const float i[3],
                               uint8_t skip_phase) {
    float a = i[0], b = i[1];
    if (skip_phase == 0u) {
        a = -i[1] - i[2];
    } else if (skip_phase == 1u) {
        b = -i[0] - i[2];
    }
    out_i_ab[0] = a;
    out_i_ab[1] = float(1.0 / 1.7320508075688772) * (a + 2.0f * b);
}
