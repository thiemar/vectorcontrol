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

#include "fixed.h"

struct current_loop_config_t {
  float kp;            /* V/A */
  float ki;            /* per step, on the voltage the integrator lacked */
  float ls_h;          /* decoupling */
  float max_voltage_v; /* also limited to modulation x Vbus */
  float modulation;    /* the drive's limit (control_limits_t) */
  float error_limit_a; /* q error limit (the proportional kick) */
};

/*
d-q current controller, after:

Harnefors, L. and Nee, H-P. (1998)
"Model-Based Current Control of AC Machines Using the Internal Model Control
Method", http://ieeexplore.ieee.org/xpls/abs_all.jsp?arnumber=658735

Diagonal internal model control (equation 20): Kp = wc L and an integrator
of gain wc R, here as ki = T R / L applied to kp times the error, with the
decoupling terms -w L i_q and w L i_d and the back-EMF w phi fed forward
(review issue 13: these were commented out, so the integrator carried them
and d-axis tracking suffered during fast throttle changes at speed).
Anti-windup by back-calculation (equations 42-47): the integrator takes the
part of the voltage that was actually applied. Vd has priority when the
voltage limit is reached, so i_d stays near zero.

The audio tone (beeps) is added after the integrator update, so the loop
does not try to cancel it (it used to be integrated).

As with the observer, the constants stay in the core's parameter bank and are
read through a pointer.
*/
class CurrentController {
 public:
  void configure(const struct current_loop_config_t* config) {
    config_ = config;
  }

  void reset(void) { integral_[0] = integral_[1] = 0.0f; }

  inline void __attribute__((always_inline)) update(float out_v_dq[2],
                                                    const float i_dq[2],
                                                    float id_ref, float iq_ref,
                                                    float omega, float phi,
                                                    float vbus, float audio_v) {
    const struct current_loop_config_t& c = *config_;
    float ed, eq, ccd, ccq, vd, vq, v_max, vq_max;

    ed = id_ref - i_dq[0];
    eq = iq_ref - i_dq[1];
    eq = std::min(c.error_limit_a, std::max(-c.error_limit_a, eq));

    ccd = integral_[0] - omega * c.ls_h * i_dq[1];
    ccq = integral_[1] + omega * (c.ls_h * i_dq[0] + phi);

    vd = c.kp * ed + ccd;
    vq = c.kp * eq + ccq;

    v_max = std::min(c.max_voltage_v, c.modulation * vbus);
    vd = std::min(v_max, std::max(-v_max, vd));
    vq_max = fast_sqrtf(std::max(0.0f, v_max * v_max - vd * vd));
    vq = std::min(vq_max, std::max(-vq_max, vq));

    integral_[0] += c.ki * (vd - ccd);
    integral_[1] += c.ki * (vq - ccq);

    out_v_dq[0] = vd;
    out_v_dq[1] = std::min(vq_max, std::max(-vq_max, vq + audio_v));
  }

 private:
  const struct current_loop_config_t* config_ = nullptr;
  float integral_[2] = {0.0f, 0.0f};
};
