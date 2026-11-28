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
#include "branch.h"
#include "motor_control.h"
#include "power_stage.h"
#include "svm.h"


/*
What the chip drives (app/chip/<chip>/drive.cpp) share: the core's limits
and the modulator's corrections from the board's constants, and the bridge
state machine around the gate driver. Inline: it runs in the control
interrupt.
*/

#ifndef BOARD_GATE_START_US
#define BOARD_GATE_START_US BOARD_GATE_WAKE_US
#endif


static inline void drive_board_limits(struct control_limits_t& out,
                                      float t_s, float pwm_period_s,
                                      float max_modulation) {
    out.t_s = t_s;
    out.pwm_period_s = pwm_period_s;
    out.vbus_trip_v = BOARD_VBUS_TRIP_V;
    out.vbus_min_v = BOARD_VBUS_MIN_V;
    out.max_modulation = max_modulation;
    out.can_coast = BOARD_CAN_COAST != 0;
    out.probe_max_a = BOARD_PROBE_MAX_A;
    out.probe_still_a = BOARD_PROBE_STILL_A;
    out.identify.start_frequency_hz = BOARD_IDENTIFY_START_FREQUENCY_HZ;
    out.identify.min_voltage_v = BOARD_IDENTIFY_MIN_V;
    out.identify.start_voltage_v = BOARD_IDENTIFY_START_V;
    out.identify.max_voltage_v = BOARD_IDENTIFY_MAX_V;
    out.identify.min_current_a = BOARD_IDENTIFY_MIN_I;
    out.identify.max_current_a = BOARD_IDENTIFY_MAX_I;
}


static inline constexpr struct modulator_config_t drive_board_modulator(
        float full_ticks, float pwm_period_s) {
    return {full_ticks,
            float(BOARD_DEAD_TIME_COMP_NS) * 1e-9f / pwm_period_s,
            1.0f / BOARD_DEAD_TIME_BAND_A};
}


/*
The bridge, as the control interrupt drives it from the core's requests
(drive_bridge_t): the timer's outputs (MOE), and the gate driver's enable
with its wake-up time. A sample is "ready" (drive_sample_t.bridge_ready)
once the bridge has switched through the whole period before it.
*/
struct drive_bridge_state_t {
    bool outputs_on;
    bool gate_on;
    bool on_last;            /* switching from the step before the last */
    bool on_prev;            /* and from the one before that */
    uint32_t wake;           /* steps until the gate driver switches */
    uint32_t wakes;          /* gate enables since start */
};


static inline void drive_bridge_init(struct drive_bridge_state_t& s,
                                     bool gate_on) {
    s.outputs_on = false;
    s.gate_on = gate_on;
    s.on_last = s.on_prev = false;
    s.wake = 0u;
    s.wakes = 1u;
}


static inline bool drive_bridge_ready(const struct drive_bridge_state_t& s) {
    return s.on_last && s.on_prev && !s.wake;
}


/*
Apply a request; `outputs(bool)` switches the timer's outputs. Returns
whether the bridge switches over the next period.
*/
template <typename Outputs>
static inline bool drive_bridge_apply(struct drive_bridge_state_t& s,
                                      enum drive_bridge_t request,
                                      uint32_t wake_steps, Outputs outputs) {
    bool on = false;

    if (LIKELY(request == DRIVE_BRIDGE_ON)) {
        if (UNLIKELY(!s.gate_on)) {
            board_gate_enable(true);
            s.gate_on = true;
            s.wake = wake_steps;
            s.wakes++;
        } else if (UNLIKELY(s.wake != 0u)) {
            s.wake--;
        }
        if (UNLIKELY(!s.outputs_on)) {
            outputs(true);
            s.outputs_on = true;
        }
        on = true;
    } else {
        if (s.outputs_on) {
            outputs(false);
            s.outputs_on = false;
        }
        if ((request == DRIVE_BRIDGE_SHUTDOWN || BOARD_GATE_OFF_TO_COAST) &&
                s.gate_on) {
            board_gate_enable(false);
            s.gate_on = false;
        }
    }

    s.on_prev = s.on_last;
    s.on_last = on;
    return on;
}


/* Steps to wait after enabling the gate driver: its wake-up and one period */
static inline constexpr uint32_t drive_wake_steps(float t_s) {
    return uint32_t(float(BOARD_GATE_WAKE_US) * 1e-6f / t_s + 0.999f) +
           (BOARD_GATE_WAKE_US ? 1u : 0u);
}


/* drive_gate_awake() from the bridge state (main loop) */
static inline uint32_t drive_bridge_awake(
        const volatile struct drive_bridge_state_t& s) {
    return s.gate_on && !s.wake ? s.wakes : 0u;
}
