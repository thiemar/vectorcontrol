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
chip drives (app/chip/stm32f302/drive.cpp, app/chip/stm32f446/drive.cpp).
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
    uint8_t mid_phase;           /* and the next (distinct, also on ties) */
};


/*
Branch-free on the Cortex-M4 (FPv4 has no VMAXNM): max(a, b) is
(a + b + |a - b|) / 2, and a clamp to [-1, 1] is (|x + 1| - |x - 1|) / 2.
*/
static inline float modulator_unit_clamp_(float x) {
    return 0.5f * (std::abs(x + 1.0f) - std::abs(x - 1.0f));
}


/* Compare value for a duty d (in compare ticks), rounded, within [0, full] */
static inline uint16_t modulator_ticks_(float d_ticks, int32_t full) {
    int32_t t = int32_t(d_ticks + 0.5f);   /* toward zero: -0.5 .. 0 is 0 too */
    t = t < 0 ? 0 : t;
    return uint16_t(t > full ? full : t);
}


/*
Always inlined: the drives pass a constant configuration, so on a board
without dead-time compensation the correction drops out at compile time.
*/
inline void __attribute__((always_inline)) modulator_update(
        const struct modulator_config_t& config, const float v_ab_v[2],
        const float i_ab_a[2], float inv_vbus,
        struct modulator_output_t& out) {
    const float full = config.full_ticks;
    const int32_t full_i = int32_t(full);

    /* Phase voltages in compare ticks (per unit of the bus, times full) */
    const float k = float(1.0 / 1.7320508075688772) * inv_vbus * full;
    const float va = v_ab_v[0] * k;
    const float vb = v_ab_v[1] * (k * 0.866025404f);
    const float v0 = va;
    const float v1 = vb - 0.5f * va;
    const float v2 = -vb - 0.5f * va;

    /* Min-max injection: centre the highest and lowest in the bus */
    const float s01 = v0 + v1, d01 = std::abs(v0 - v1);
    const float hi01 = 0.5f * (s01 + d01), lo01 = 0.5f * (s01 - d01);
    const float offset = 0.5f * full -
        0.25f * (s01 + 2.0f * v2 + std::abs(hi01 - v2) - std::abs(lo01 - v2));

    float d0 = v0 + offset, d1 = v1 + offset, d2 = v2 + offset;
    if (config.dead_time_frac != 0.0f) {
        /* The current expected over the period, per phase */
        const float ka = i_ab_a[0] * config.inv_band_a;
        const float kb = i_ab_a[1] * (config.inv_band_a * 0.866025404f);
        const float dt = config.dead_time_frac * full;
        d0 += dt * modulator_unit_clamp_(ka);
        d1 += dt * modulator_unit_clamp_(kb - 0.5f * ka);
        d2 += dt * modulator_unit_clamp_(-kb - 0.5f * ka);
    }

    out.ticks[0] = modulator_ticks_(d0, full_i);
    out.ticks[1] = modulator_ticks_(d1, full_i);
    out.ticks[2] = modulator_ticks_(d2, full_i);

    /*
    The phases by duty, after the dead-time correction (which can reorder
    two phases at nearly the same voltage): the highest has the shortest
    low-side window
    */
    const uint32_t t0 = out.ticks[0], t1 = out.ticks[1], t2 = out.ticks[2];
    uint8_t mx = 0u, mid;
    if (t1 > t0) {
        mx = t2 > t1 ? 2u : 1u;
        mid = mx == 2u ? 1u : (t2 >= t0 ? 2u : 0u);
    } else if (t2 > t0) {
        mx = 2u;
        mid = 0u;
    } else {
        mid = t1 >= t2 ? 1u : 2u;
    }
    out.max_phase = mx;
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
