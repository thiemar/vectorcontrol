// Surface permanent-magnet motor model and a harness that runs the firmware's control step
// against it, with the HAL's one-period output delay.
#pragma once

#include <cmath>
#include <cstdint>

#include "control.h"
#include "controller.h"
#include "estimator.h"

namespace vectorcontrol::test {

// Motor in the stationary alpha-beta frame, in the firmware's units (see svm.h: voltages are
// line-to-line amplitude, and R, L and phi are what the firmware identifies):
//   L di/dt = v - R i - e,   e = w phi [-sin(theta), cos(theta)]
// theta is the electrical angle of the rotor flux (the d axis).
struct MotorSim {
    double r_ohm = 0.12;
    double l_h = 25e-6;
    double phi_v_s_per_rad = 0.0015;
    double theta_rad = 0.0;
    double omega_rad_per_s = 0.0;
    double i_ab_a[2] = {0.0, 0.0};
    int substeps = 32;
    double measurement_noise_a = 0.0;  // rms, added to each current sample
    uint32_t noise_state = 12345u;

    // Deterministic, roughly Gaussian noise (sum of four uniforms, unit variance)
    double noise()
    {
        double sum = 0.0;
        for (int k = 0; k < 4; k++) {
            noise_state = noise_state * 1664525u + 1013904223u;
            sum += double(noise_state) / 4294967296.0 - 0.5;
        }
        return sum * std::sqrt(3.0);
    }

    void sample(float out_i_ab_a[2])
    {
        out_i_ab_a[0] = float(i_ab_a[0] + measurement_noise_a * noise());
        out_i_ab_a[1] = float(i_ab_a[1] + measurement_noise_a * noise());
    }

    // Apply v_ab for one control period of t_s seconds. The rotor speed is held (an
    // externally driven or windmilling propeller).
    void advance(const float v_ab_v[2], double t_s)
    {
        const double h = t_s / substeps;
        for (int k = 0; k < substeps; k++) {
            const double e_a = -omega_rad_per_s * phi_v_s_per_rad * std::sin(theta_rad);
            const double e_b = omega_rad_per_s * phi_v_s_per_rad * std::cos(theta_rad);
            i_ab_a[0] += h * (double(v_ab_v[0]) - r_ohm * i_ab_a[0] - e_a) / l_h;
            i_ab_a[1] += h * (double(v_ab_v[1]) - r_ohm * i_ab_a[1] - e_b) / l_h;
            theta_rad += omega_rad_per_s * h;
        }
        theta_rad = std::remainder(theta_rad, 2.0 * M_PI);
    }

    // Phase current amplitude (amplitude-invariant Clarke transform)
    double current_amplitude_a() const { return std::hypot(i_ab_a[0], i_ab_a[1]); }

    // Steady-state current amplitude with the windings shorted (the zero vector)
    double short_circuit_amplitude_a() const
    {
        const double e = std::fabs(omega_rad_per_s) * phi_v_s_per_rad;
        return e / std::hypot(r_ohm, omega_rad_per_s * l_h);
    }
};

// The control task as main.cpp sets it up after identification, with the identified R and L
// equal to the model's and the firmware's fixed initial phi (mot_kv is not used yet).
struct ControlHarness {
    StateEstimator estimator;
    DQCurrentController current_controller;
    controller_constants_t constants{};
    control_derate_t derate{1.0f, 1.0f};
    volatile controller_state_t state{};
    volatile audio_state_t audio{};
    float t_s;
    float vbus_v = 16.0f;
    float last_out[2] = {0.0f, 0.0f};  // computed last step, applied this period
    float prev_out[2] = {0.0f, 0.0f};  // applied last period, what the estimator is given
    motor_state_t motor_state{};

    explicit ControlHarness(const MotorSim& motor, float t_s_in = 32e-6f) : t_s(t_s_in)
    {
        motor_params_t mp{};
        mp.rs_r = float(motor.r_ohm);
        mp.ls_h = float(motor.l_h);
        mp.phi_v_s_per_rad = 1e-3f;
        mp.max_current_a = 40.0f;
        mp.max_voltage_v = 14.8f;
        mp.accel_voltage_v = 1.0f;
        mp.num_poles = 14;

        control_params_t cp{};
        cp.bandwidth_hz = 100.0f;
        cp.gain = 1.0f;
        cp.braking_frac = 1.0f;

        estimator.set_control_params(cp.bandwidth_hz, t_s);
        estimator.set_motor_params(mp.rs_r, mp.ls_h, mp.phi_v_s_per_rad, t_s);
        estimator.reset_state();
        current_controller.set_params(mp, cp, t_s);

        constants.accel_current_a = mp.accel_voltage_v / mp.rs_r;
        constants.max_current_a = mp.max_current_a;
        constants.max_voltage_v = mp.max_voltage_v;
        constants.braking_current_a = mp.max_current_a * cp.braking_frac;
        constants.effective_inv_r = cp.gain / mp.rs_r;
        constants.vbus_trip_v = 32.0f;
        const float rc = 1.0f / (float(2.0 * M_PI) * cp.bandwidth_hz);
        constants.control_lpf_coeff = t_s / (t_s + rc);

        state.mode = CONTROLLER_STOPPED;
    }

    // One control period: sample the motor current, run the control step, and apply the
    // output computed one step earlier (the HAL's PWM preload delay).
    void step(MotorSim& motor, bool hal_fault = false)
    {
        float out[2], i_ab[2];
        motor.sample(i_ab);
        control_step(estimator, current_controller, constants, derate, state, audio, out,
                     prev_out, i_ab, vbus_v, hal_fault, motor_state);
        motor.advance(last_out, t_s);
        prev_out[0] = last_out[0];
        prev_out[1] = last_out[1];
        last_out[0] = out[0];
        last_out[1] = out[1];
    }
};

}  // namespace vectorcontrol::test
