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

#include <algorithm>
#include <cmath>
#include <cstdint>
#include "fixed.h"
#include "park.h"



/*
The observer's constants (MotorControl::derive). The core keeps them, in the
parameter bank in use, and the observer reads them through a pointer, so a
change of parameters is a pointer, not a copy, in the control interrupt.
*/
struct observer_config_t {
    float t_s;
    float t_ht;           /* T / pi: rad/s to half-turns per step */
    float l_t;            /* L / T */
    float r_2;            /* R / 2 */
    float lpf;            /* v_q and back-EMF low-pass, per step */
    float pll_kp_ht;      /* angle correction, half-turns per unit angle error */
    float pll_ki;         /* speed correction (rad/s) per unit angle error */
    float phi_k;          /* flux linkage adaptation, per step */
    float phi_min, phi_max;
    float emf_floor_v;    /* the angle error's normaliser is at least this */
    float force_rad_per_s;
    float omega_max_rad_per_s;
};


/*
Rotor angle and speed from the back-EMF, after:

Wang, T.; Dong, S.; Yong, T.; Wang, Y.; Chen, Z. (2015)
"A High Dynamic Performance PMSM Sensorless Algorithm Based on Rotor
Position Tracking Observer"

In the frame of the estimated angle the back-EMF is
e_dq = w phi (-sin(theta - theta_est), cos(theta - theta_est)). Normalised
by w phi, -e_d is the sine of the angle error, which a type-2 phase-locked
loop drives to zero: the angle advances by w T plus a proportional
correction, and the speed integrates the error.

The back-EMF comes from the motor model in the stationary frame, over the
interval between two samples:

    L (i_k - i_k-1) = T (v_mean - R (i_k + i_k-1) / 2 - e_mean)

which needs no cross-coupling term. The earlier firmware took e_d from
filtered d-q values as v_d - R i_d + w L i_q, which leaves out L di_d/dt
and the extra frame rotation of each angle correction: at low speed and
high current those feed the correction back into the error (in simulation
the loop oscillated at 80 Hz below about 1.5 V of back-EMF).

Timing (one sample per control period T; the PWM period P divides T): the
current is sampled at the PWM peak that follows each timer update event,
P / 2 after it, and a voltage computed after sample k takes effect at the
next update event, T - P / 2 later, for a whole control period. So between
samples k-1 and k the bridge applied v[k-2] for T - P / 2 and v[k-1] for
P / 2; the core passes that mean. e_mean is centred
on the middle of the interval, so it is transformed at theta_k - w T / 2,
and nothing is left to an implicit delay term (the earlier firmware
subtracted w T from the angle error, which was only right at no load:
review issue 10).

The update also gives the angle at the next sample, with its sin and cos,
which the next update uses for its transforms (one sin_cos per update). The
core runs the current loop at that predicted angle and updates the observer
after the output is written (MotorControl::finish), so the update is off the
path to the output.

The flux linkage phi is adapted from e_q (review issue 16: the w L i_d term
the earlier firmware left out is part of the stationary-frame model) while
the rotor turns fast enough.

The update takes the same time whatever its inputs: the core runs it at
every control step, in every state (with zero inputs while the bridge is
off), and the choices in it are selects, not branches.
*/
class RotorObserver {
public:
    void configure(const struct observer_config_t* config) {
        config_ = config;
    }

    /* At theta, turning at omega */
    void reset(float theta_rad, float omega_rad_per_s, float phi_v_s_per_rad) {
        theta_ = turn_from_rad_(theta_rad);
        sin_cos_turn_(sin_, cos_, theta_);
        restart_(omega_rad_per_s, phi_v_s_per_rad);
    }

    /* At rest at angle zero */
    void reset_still(float phi_v_s_per_rad) {
        theta_ = 0u;
        sin_ = 0.0f;
        cos_ = 1.0f;
        restart_(0.0f, phi_v_s_per_rad);
    }

    /* At the present angle, turning at omega (a reversal: zero) */
    void restart(float omega_rad_per_s) {
        restart_(omega_rad_per_s, phi_);
    }

    /*
    One sample: i_ab at this sample, v_ab the mean applied since the last.
    direction: +1 or -1 while running (the speed may only grow that way, or
    shrink to zero, so the start-up does not lock on to a reverse rotation,
    and the angle error's sign follows it), 0 while tracking. forced, 1 or
    0: advance the angle at direction * max(force, direction * w) instead
    of correcting it (the start-up, before the observer has locked).
    adapt_phi, 1 or 0: update phi. The first update after a reset only takes
    the current.
    */
    inline void __attribute__((always_inline)) update(
            const float i_ab[2], const float v_ab[2], float direction,
            float forced, float adapt_phi) {
        const struct observer_config_t& c = *config_;
        const float omega = omega_, phi = phi_;
        float sm, cm, e_ab[2], dq[2];

        /* Voltage and back-EMF at the angle of the middle of the interval */
        rotate_(sm, cm, sin_, cos_, -0.5f * omega * c.t_s);
        park_transform(v_dq_, v_ab, sm, cm);
        v_q_f_ += (v_dq_[1] - v_q_f_) * c.lpf;

        /* Nothing to difference against at the first sample after a reset */
        e_ab[0] = v_ab[0] - c.r_2 * (i_ab[0] + i_prev_[0]) -
                  c.l_t * (i_ab[0] - i_prev_[0]);
        e_ab[1] = v_ab[1] - c.r_2 * (i_ab[1] + i_prev_[1]) -
                  c.l_t * (i_ab[1] - i_prev_[1]);
        park_transform(dq, e_ab, sm, cm);
        const float k_e = primed_ * c.lpf;
        e_dq_f_[0] += (dq[0] - e_dq_f_[0]) * k_e;
        e_dq_f_[1] += (dq[1] - e_dq_f_[1]) * k_e;
        primed_ = 1.0f;
        i_prev_[0] = i_ab[0];
        i_prev_[1] = i_ab[1];

        /*
        Normalise by w phi, signed by the direction of rotation (the earlier
        firmware used |w phi|, which has the wrong sign below zero speed:
        review issue 7), and at least emf_floor_v so that noise at low speed
        does not swing the angle. w is the speed in that direction.
        */
        const float sigma = direction != 0.0f ? direction :
                            (omega >= 0.0f ? 1.0f : -1.0f);
        const float w = sigma * omega;
        const float emf = std::abs(omega) * phi;
        const float inv = 1.0f / (sigma * max_(c.emf_floor_v, emf));
        /* It is the sine of the angle error */
        const float err = clamp_unit_(-e_dq_f_[0] * inv);

        /* Forced: at least the forced speed, in the direction of rotation */
        const float tracked = omega * c.t_ht + c.pll_kp_ht * err;
        const float pushed = sigma * max_(c.force_rad_per_s, w) * c.t_ht;
        theta_ += turn_(tracked + forced * (pushed - tracked));

        /*
        Running, the speed may only grow in the commanded direction, or
        shrink to zero
        */
        const float lo = direction != 0.0f ? 0.5f * (w - std::abs(w)) :
                         -c.omega_max_rad_per_s;
        const float w_next = std::min(c.omega_max_rad_per_s,
                                      std::max(lo, w + sigma * c.pll_ki * err));
        omega_ = sigma * w_next;

        /*
        phi = e_q / w (with sigma = sign(w), 1 / w = phi * inv), while the
        back-EMF in the direction of rotation is above the floor
        */
        const float gate = w * phi > c.emf_floor_v ? adapt_phi : 0.0f;
        const float d_phi = c.phi_k * (e_dq_f_[1] * phi * inv - phi);
        phi_ = std::min(c.phi_max, max_(c.phi_min, phi + gate * d_phi));
        emf_ = w_next * phi_;

        sin_cos_turn_(sin_, cos_, theta_);
    }

    /* Angle and speed at the next sample */
    float theta(void) const {
        return float(int32_t(theta_)) * float(M_PI / 2147483648.0);
    }
    float omega(void) const { return omega_; }
    float phi(void) const { return phi_; }
    float sin_next(void) const { return sin_; }
    float cos_next(void) const { return cos_; }
    /* w phi in the last update's direction of rotation: its sign says which way */
    float emf(void) const { return emf_; }

    /*
    The mean voltage before this sample, the filtered q voltage and the
    filtered back-EMF (the current loop has this sample's current)
    */
    const float* v_dq(void) const { return v_dq_; }
    float v_q_filtered(void) const { return v_q_f_; }
    const float* e_dq_filtered(void) const { return e_dq_f_; }

    /*
    (s, c) rotated by a small angle d: to d^5 in the sine and d^4 in the
    cosine, for |d| up to about 0.25 rad (the observer's half step)
    */
    static inline void __attribute__((always_inline)) rotate_(
            float& out_s, float& out_c, float s, float c, float d) {
        const float d2 = d * d;
        const float cd = 1.0f - d2 * (0.5f - d2 * (1.0f / 24.0f));
        const float sd = d * (1.0f - d2 * (1.0f / 6.0f));
        out_s = s * cd + c * sd;
        out_c = c * cd - s * sd;
    }

    /*
    And to d^7 and d^6, for |d| up to 0.75 rad (the output's lead at the
    highest speed): better than sin_cos itself
    */
    static inline void __attribute__((always_inline)) rotate_far_(
            float& out_s, float& out_c, float s, float c, float d) {
        const float d2 = d * d;
        const float cd = 1.0f - d2 * (0.5f - d2 * ((1.0f / 24.0f) -
                                                   d2 * (1.0f / 720.0f)));
        const float sd = d * (1.0f - d2 * ((1.0f / 6.0f) -
                                           d2 * ((1.0f / 120.0f) -
                                                 d2 * (1.0f / 5040.0f))));
        out_s = s * cd + c * sd;
        out_c = c * cd - s * sd;
    }

private:
    void restart_(float omega_rad_per_s, float phi_v_s_per_rad) {
        omega_ = omega_rad_per_s;
        phi_ = std::min(config_->phi_max,
                        std::max(config_->phi_min, phi_v_s_per_rad));
        emf_ = omega_ * phi_;
        v_dq_[0] = v_dq_[1] = 0.0f;
        v_q_f_ = omega_ * phi_;
        e_dq_f_[0] = 0.0f;
        e_dq_f_[1] = omega_ * phi_;
        primed_ = 0.0f;
    }

    /*
    The angle is a fraction of a turn, 2^32 to the turn (from -2^31, -pi),
    so it wraps by itself and the conversions to and from the sin_cos
    argument (half-turns, -1 to 1) are one instruction each (VCVT with 31
    fraction bits).
    */
    static inline uint32_t turn_(float half_turns) {
        /* |half_turns| < 1: a step is well under a turn */
        return uint32_t(int32_t(half_turns * 2147483648.0f));
    }

    static inline void __attribute__((always_inline)) sin_cos_turn_(
            float& out_s, float& out_c, uint32_t theta) {
        /* A quarter turn on: cos(x) = sin(x + pi / 2) */
        out_s = sin_half_turns(float(int32_t(theta)) *
                               (1.0f / 2147483648.0f));
        out_c = sin_half_turns(float(int32_t(theta + 0x40000000u)) *
                               (1.0f / 2147483648.0f));
    }

    static uint32_t turn_from_rad_(float theta_rad) {
        float x = theta_rad * float(1.0 / M_PI);
        x -= 2.0f * float(int32_t(0.5f * x));
        x = x >= 1.0f ? x - 2.0f : x;
        x = x < -1.0f ? x + 2.0f : x;
        return turn_(x);
    }

    /*
    max and a clamp to [-1, 1] as on the Cortex-M4, which has no VMAXNM:
    (a + b + |a - b|) / 2 and (|x + 1| - |x - 1|) / 2, no branch and no
    constant from flash
    */
    static inline float max_(float a, float b) {
        return 0.5f * (a + b + std::abs(a - b));
    }

    static inline float clamp_unit_(float x) {
        return 0.5f * (std::abs(x + 1.0f) - std::abs(x - 1.0f));
    }

    const struct observer_config_t* config_ = nullptr;
    uint32_t theta_ = 0u;
    float omega_ = 0.0f;
    float phi_ = 0.0f;
    float emf_ = 0.0f;
    float sin_ = 0.0f;
    float cos_ = 1.0f;
    float v_dq_[2] = {0.0f, 0.0f};
    float v_q_f_ = 0.0f;
    float e_dq_f_[2] = {0.0f, 0.0f};
    float i_prev_[2] = {0.0f, 0.0f};
    float primed_ = 0.0f;        /* 1 once there is a last sample */
};
