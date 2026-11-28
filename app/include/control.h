/*
Copyright (C) 2014-2015 Thiemar Pty Ltd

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
#include "fixed.h"
#include "command.h"
#include "estimator.h"
#include "controller.h"


struct controller_state_t {
    uint32_t time;

    float voltage_setpoint;
    float internal_speed_setpoint;
    float current_setpoint;

    enum controller_mode_t mode;
    bool fault;
    /* Why the control loop latched a fault (0 if the HAL reported it) */
    uint32_t fault_detail;
};


struct audio_state_t {
    uint32_t off_time;
    float phase_rad;
    float angular_velocity_rad_per_u;
    float volume_v;
};


struct controller_constants_t {
    float accel_current_a;
    float max_current_a;
    float max_voltage_v;
    float braking_current_a;
    float effective_inv_r;
    float control_lpf_coeff;
    /* Bus voltage above which the control loop latches a fault */
    float vbus_trip_v;
};


/*
Derating applied to the current limits, updated at a low rate from the bus
voltage and temperature (see protection.h).
*/
struct control_derate_t {
    float current_scale;  /* multiplies the motor and braking current limits */
    float braking_scale;  /* additionally multiplies the braking current limit */
};


struct outer_loop_result_t {
    float internal_speed_setpoint;
    float current_setpoint;
    enum controller_mode_t mode;  /* STOPPING becomes STOPPED at low back-EMF */
};


/*
Outer control loop: the internal speed setpoint and the Q current setpoint
for this step, from the mode, the voltage setpoint, the last current
setpoint and the state estimate. Braking current (in VOLTAGE mode and while
STOPPING) is limited to braking_current_a * current_scale * braking_scale;
motoring current to max_current_a * current_scale.
*/
struct outer_loop_result_t control_outer_loop(
    enum controller_mode_t mode,
    float voltage_setpoint,
    float current_setpoint,
    const struct motor_state_t& motor_state,
    float phi,
    const struct controller_constants_t& constants,
    const struct control_derate_t& derate
);


/*
One step of the high-frequency control task: state estimate, outer loop
(mode handling and current setpoint), inner current loop, and the output
voltage in the alpha-beta frame.

On a fault (from the HAL, or a bus overvoltage) the state latches
fault = true and mode = CONTROLLER_STOPPED, and the output is zero; the caller
must then switch the bridge off.

In CONTROLLER_STOPPED without a fault, the current loop keeps regulating the
stator current to zero instead of applying the zero vector. A turning rotor
then sees the back-EMF matched rather than a short circuit across its
windings.
*/
void control_step(
    StateEstimator& estimator,
    DQCurrentController& current_controller,
    const struct controller_constants_t& constants,
    const struct control_derate_t& derate,
    volatile struct controller_state_t& state,
    volatile struct audio_state_t& audio,
    float out_v_ab_v[2],
    const float last_v_ab_v[2],
    const float i_ab_a[2],
    float vbus_v,
    bool hal_fault,
    struct motor_state_t& out_motor_state
);
