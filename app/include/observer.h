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
#include "fixed.h"
#include "park.h"


struct observer_config_t {
    float t_s;
    float rs_r;
    float ls_h;
    float lpf;            /* d-q current and voltage low-pass, per step */
    float pll_kp;         /* angle correction per unit angle error */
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
*/
class RotorObserver {
public:
    void configure(const struct observer_config_t& config) {
        config_ = config;
        l_t_ = config.ls_h / config.t_s;
        r_2_ = 0.5f * config.rs_r;
    }

    void reset(float theta_rad, float omega_rad_per_s, float phi_v_s_per_rad) {
        theta_ = wrap_(theta_rad);
        omega_ = omega_rad_per_s;
        phi_ = std::min(config_.phi_max,
                        std::max(config_.phi_min, phi_v_s_per_rad));
        sin_cos(sin_, cos_, theta_);
        i_dq_[0] = i_dq_[1] = 0.0f;
        v_dq_[0] = v_dq_[1] = 0.0f;
        i_dq_f_[0] = i_dq_f_[1] = 0.0f;
        v_dq_f_[0] = 0.0f;
        v_dq_f_[1] = omega_ * phi_;
        e_dq_f_[0] = 0.0f;
        e_dq_f_[1] = omega_ * phi_;
        primed_ = false;
    }

    /*
    One sample: i_ab at this sample, v_ab the mean applied since the last.
    direction: +1 or -1 while running (the speed may only grow that way, and
    the angle error's sign follows it), 0 while tracking. forced: advance the
    angle at direction * max(force, direction * w) instead of correcting it
    (the start-up, before the observer has locked). adapt_phi: update phi.
    The first update after a reset only takes the current.
    */
    inline void update(const float i_ab[2], const float v_ab[2],
                       int direction, bool forced, bool adapt_phi) {
        const struct observer_config_t& c = config_;
        float sm, cm, e_ab[2], dq[2], sigma, emf, inv, err, d_omega;

        /* Current at this sample's angle */
        park_transform(i_dq_, i_ab, sin_, cos_);
        i_dq_f_[0] += (i_dq_[0] - i_dq_f_[0]) * c.lpf;
        i_dq_f_[1] += (i_dq_[1] - i_dq_f_[1]) * c.lpf;

        /* Voltage and back-EMF at the angle of the middle of the interval */
        rotate_(sm, cm, sin_, cos_, -0.5f * omega_ * c.t_s);
        park_transform(v_dq_, v_ab, sm, cm);
        v_dq_f_[0] += (v_dq_[0] - v_dq_f_[0]) * c.lpf;
        v_dq_f_[1] += (v_dq_[1] - v_dq_f_[1]) * c.lpf;

        if (primed_) {
            e_ab[0] = v_ab[0] - r_2_ * (i_ab[0] + i_prev_[0]) -
                      l_t_ * (i_ab[0] - i_prev_[0]);
            e_ab[1] = v_ab[1] - r_2_ * (i_ab[1] + i_prev_[1]) -
                      l_t_ * (i_ab[1] - i_prev_[1]);
            park_transform(dq, e_ab, sm, cm);
            e_dq_f_[0] += (dq[0] - e_dq_f_[0]) * c.lpf;
            e_dq_f_[1] += (dq[1] - e_dq_f_[1]) * c.lpf;
        }
        primed_ = true;
        i_prev_[0] = i_ab[0];
        i_prev_[1] = i_ab[1];

        /*
        Normalise by w phi, signed by the direction of rotation (the earlier
        firmware used |w phi|, which has the wrong sign below zero speed:
        review issue 7), and at least emf_floor_v so that noise at low speed
        does not swing the angle.
        */
        sigma = direction != 0 ? float(direction) :
                (omega_ >= 0.0f ? 1.0f : -1.0f);
        emf = std::abs(omega_) * phi_;
        inv = 1.0f / (sigma * std::max(c.emf_floor_v, emf));
        /* It is the sine of the angle error */
        err = std::min(1.0f, std::max(-1.0f, -e_dq_f_[0] * inv));

        if (forced) {
            theta_ += sigma * std::max(c.force_rad_per_s, sigma * omega_) *
                      c.t_s;
        } else {
            theta_ += omega_ * c.t_s + c.pll_kp * err;
        }

        /*
        Running, the speed may only grow in the commanded direction (or
        shrink), so the start-up does not lock on to a reverse rotation.
        */
        d_omega = c.pll_ki * err;
        if (direction == 0 || d_omega * sigma >= 0.0f ||
                d_omega * omega_ < 0.0f) {
            omega_ += d_omega;
        }
        omega_ = std::min(c.omega_max_rad_per_s,
                          std::max(-c.omega_max_rad_per_s, omega_));

        /* phi = e_q / w; with sigma = sign(w), 1 / w = phi * inv */
        if (adapt_phi && emf > c.emf_floor_v && sigma * omega_ > 0.0f) {
            phi_ += c.phi_k * (e_dq_f_[1] * phi_ * inv - phi_);
            phi_ = std::min(c.phi_max, std::max(c.phi_min, phi_));
        }

        theta_ = wrap_(theta_);
        sin_cos(sin_, cos_, theta_);
    }

    /* Angle and speed at the next sample */
    float theta(void) const { return theta_; }
    float omega(void) const { return omega_; }
    float phi(void) const { return phi_; }
    float sin_next(void) const { return sin_; }
    float cos_next(void) const { return cos_; }

    /*
    This sample's current and the mean voltage before it, and the filtered
    current, voltage and back-EMF
    */
    const float* i_dq(void) const { return i_dq_; }
    const float* v_dq(void) const { return v_dq_; }
    const float* i_dq_filtered(void) const { return i_dq_f_; }
    const float* v_dq_filtered(void) const { return v_dq_f_; }
    const float* e_dq_filtered(void) const { return e_dq_f_; }

    /* (s, c) rotated by a small angle d (|d| < about 0.6 rad) */
    static inline void rotate_(float& out_s, float& out_c, float s, float c,
                               float d) {
        const float d2 = d * d;
        const float cd = 1.0f - d2 * (0.5f - d2 * (1.0f / 24.0f));
        const float sd = d * (1.0f - d2 * (1.0f / 6.0f));
        out_s = s * cd + c * sd;
        out_c = c * cd - s * sd;
    }

private:
    static inline float wrap_(float x) {
        if (x > float(M_PI)) {
            x -= float(2.0 * M_PI);
        }
        if (x < -float(M_PI)) {
            x += float(2.0 * M_PI);
        }
        return x;
    }

    struct observer_config_t config_{};
    float l_t_ = 0.0f;           /* L / T */
    float r_2_ = 0.0f;           /* R / 2 */
    float theta_ = 0.0f;
    float omega_ = 0.0f;
    float phi_ = 0.0f;
    float sin_ = 0.0f;
    float cos_ = 1.0f;
    float i_dq_[2] = {0.0f, 0.0f};
    float v_dq_[2] = {0.0f, 0.0f};
    float i_dq_f_[2] = {0.0f, 0.0f};
    float v_dq_f_[2] = {0.0f, 0.0f};
    float e_dq_f_[2] = {0.0f, 0.0f};
    float i_prev_[2] = {0.0f, 0.0f};
    bool primed_ = false;
};
