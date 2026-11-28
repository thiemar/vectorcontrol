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

#include <cstdlib>
#include <cmath>
#include <algorithm>
#include "control.h"
#include "protection.h"


struct outer_loop_result_t control_outer_loop(
    enum controller_mode_t mode,
    float voltage_setpoint,
    float current_setpoint,
    const struct motor_state_t& motor_state,
    float phi,
    const struct controller_constants_t& constants,
    const struct control_derate_t& derate
) {
    struct outer_loop_result_t result;
    float internal_speed_setpoint, temp, current_limit, accel_limit,
          braking_limit;

    /*
    Braking current limit: the configured fraction of the motor current,
    derated for temperature and for bus voltage rise during regeneration.
    */
    braking_limit = constants.braking_current_a * derate.current_scale *
                    derate.braking_scale;

    /*
    Outer control loop -- speed or aerodynamic torque, plus spin-up and
    spin-down routines.
    */
    if (mode == CONTROLLER_STOPPING || mode == CONTROLLER_ABORTING) {
        /*
        When stopping, the speed controller setpoint tracks the current
        angular velocity.
        */
        internal_speed_setpoint = motor_state.angular_velocity_rad_per_s;
        current_setpoint = std::min(
            -(1.0f / 8.0f) * constants.accel_current_a, -0.5f);
        if (internal_speed_setpoint < 0.0f) {
            current_setpoint = -current_setpoint;
        }

        /*
        Stopping brakes the motor, so the regeneration and temperature
        limits apply here as well.
        */
        if (current_setpoint > braking_limit) {
            current_setpoint = braking_limit;
        }
        if (current_setpoint < -braking_limit) {
            current_setpoint = -braking_limit;
        }

        /* Stop when back EMF drops below 0.25 V */
        if (motor_state.v_dq_v[0] * motor_state.v_dq_v[0] +
                motor_state.v_dq_v[1] * motor_state.v_dq_v[1] < 0.25f * 0.25f) {
            mode = CONTROLLER_STOPPED;
        }
    } else if (mode == CONTROLLER_IDLING) {
        /* Rotate at the idle speed */
        internal_speed_setpoint = 2.0f * float(M_PI);
        current_setpoint = constants.accel_current_a;
        if (voltage_setpoint < 0.0f) {
            current_setpoint = -current_setpoint;
        }
    } else if (mode == CONTROLLER_VOLTAGE) {
        internal_speed_setpoint =
            std::max(float(2.0 * M_PI), motor_state.angular_velocity_rad_per_s);

        temp = constants.effective_inv_r *
               (voltage_setpoint - motor_state.v_dq_v[1]);

        /*
        If estimated back EMF is < 1.0 V (start-up or shutdown), limit
        total current to the acceleration limit. Above that, the demand may
        move up to the acceleration current away from the present setpoint
        in either direction; the magnitude is used so the band does not
        shrink while braking (a signed setpoint capped braking at half the
        acceleration current).
        */
        accel_limit = constants.accel_current_a;
        if (std::abs(internal_speed_setpoint * phi) > 1.0f) {
            accel_limit += std::abs(current_setpoint);
        }

        if (temp > accel_limit) {
            temp = accel_limit;
        }
        if (temp < -accel_limit) {
            temp = -accel_limit;
        }

        current_setpoint += (temp - current_setpoint) *
                            constants.control_lpf_coeff;

        current_limit = constants.max_current_a * derate.current_scale;
        if (current_setpoint * voltage_setpoint < 0.0f) {
            /*
            If current setpoint and voltage setpoint have opposite signs,
            the motor is braking. We have a separate torque limit for that,
            so users with screw-on props can avoid unscrewing them in flight.

            While braking, we don't want to exceed the bus voltage limit,
            which is possible with some sources as regenerative braking can
            cause significant current flow back to the source; braking_limit
            includes that derating.
            */
            current_limit = braking_limit;
        }

        if (current_setpoint > current_limit) {
            current_setpoint = current_limit;
        }
        if (current_setpoint < -current_limit) {
            current_setpoint = -current_limit;
        }
    } else /* Normally: if (mode == CONTROLLER_STOPPED), but catch-all */ {
        internal_speed_setpoint = 0.0f;
        current_setpoint = 0.0f;
    }

    result.internal_speed_setpoint = internal_speed_setpoint;
    result.current_setpoint = current_setpoint;
    result.mode = mode;
    return result;
}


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
    struct motor_state_t& motor_state
) {
    float v_dq_v[2], phase, audio_v, voltage_setpoint, current_setpoint,
          internal_speed_setpoint, phi;
    enum controller_mode_t mode;
    struct outer_loop_result_t outer;

    voltage_setpoint = state.voltage_setpoint;
    internal_speed_setpoint = state.internal_speed_setpoint;
    current_setpoint = state.current_setpoint;

    mode = state.mode;

    audio_v = 0.0f;

    /* Update the state estimate with the latest measurements */
    estimator.update_state_estimate(i_ab_a, last_v_ab_v,
                                    internal_speed_setpoint);
    estimator.get_state_estimate(motor_state);

    /* Get the latest phi estimate */
    phi = estimator.get_phi_estimate();

    /* Absolute bus overvoltage: latch a fault before anything else */
    if (!state.fault && vbus_v > constants.vbus_trip_v) {
        state.fault_detail = PROTECTION_FAULT_VBUS_OVERVOLTAGE;
        state.fault = true;
    }

    if (state.fault || hal_fault) {
        estimator.reset_state();
        state.fault = true;
        state.mode = mode = CONTROLLER_STOPPED;
    } else if (audio.off_time) {
        /* Calculate audio component */
        audio_v = audio.volume_v;
        phase = audio.phase_rad;
        phase += audio.angular_velocity_rad_per_u;

        if (phase > float(M_PI)) {
            phase -= float(2.0 * M_PI);
        }
        if (phase < 0.0f) {
            audio_v = -audio_v;
        }

        audio.phase_rad = phase;
        audio.off_time = audio.off_time - 1u;
    }

    outer = control_outer_loop(mode, voltage_setpoint, current_setpoint,
                               motor_state, phi, constants, derate);
    internal_speed_setpoint = outer.internal_speed_setpoint;
    current_setpoint = outer.current_setpoint;
    if (outer.mode != mode) {
        /* STOPPING has finished: the back-EMF is below 0.25 V */
        state.mode = mode = outer.mode;
    }

    /*
    Inner control loop -- adjust motor voltage to maintain the current
    setpoint
    */
    if (state.fault) {
        /* The bridge is being switched off; output nothing */
        current_controller.reset_state();
        v_dq_v[0] = v_dq_v[1] = 0.0f;
    } else {
        /* Update the stator current controller setpoint. */
        current_controller.set_setpoint(current_setpoint);

        /*
        Run the current controller and obtain new Vd and Vq outputs. In
        STOPPED this regulates the current to zero (plus any beep).
        */
        current_controller.update(v_dq_v,
                                  motor_state.i_dq_a,
                                  motor_state.angular_velocity_rad_per_s,
                                  vbus_v,
                                  audio_v);
    }

    /*
    Transform Vd and Vq into the alpha-beta frame, and set the PWM output
    accordingly.
    */
    estimator.get_est_v_alpha_beta_from_v_dq(out_v_ab_v, v_dq_v);

    state.internal_speed_setpoint = internal_speed_setpoint;
    state.current_setpoint = current_setpoint;
}
