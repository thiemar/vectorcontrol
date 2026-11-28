// A surface permanent-magnet motor with a propeller, and a drive model with the firmware's
// sampling and PWM update timing, for running the control core (motor_control.h) on the host.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "motor_control_step.h"
#include "protection.h"

namespace vectorcontrol::test {

// Motor in the stationary alpha-beta frame, in the firmware's units (motor_control.h: voltages
// line-to-line amplitude, currents phase amplitude):
//   L di/dt = v - R i - e,   e = w phi [-sin(theta), cos(theta)]
// theta is the electrical angle of the rotor flux (the d axis). Torque is
// (sqrt(3)/2) pole_pairs phi i_q; the propeller's torque is k w_m |w_m|.
struct MotorSim {
    double r_ohm = 0.12;
    double l_h = 25e-6;
    double phi_v_s_per_rad = 0.0015;
    int pole_pairs = 7;
    double inertia_kg_m2 = 2e-5;
    double prop_k = 2e-7;           // N m / (rad/s)^2, mechanical
    bool hold_speed = true;         // externally driven at omega (windmilling, a test rig)
    double theta_rad = 0.0;
    double omega_rad_per_s = 0.0;   // electrical
    double i_ab_a[2] = {0.0, 0.0};
    int substeps = 16;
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

    double i_q() const
    {
        return -i_ab_a[0] * std::sin(theta_rad) + i_ab_a[1] * std::cos(theta_rad);
    }
    double i_d() const
    {
        return i_ab_a[0] * std::cos(theta_rad) + i_ab_a[1] * std::sin(theta_rad);
    }

    // Dead time: each phase loses dead_time_v against the sign of its current (linear within
    // dead_time_band_a of zero, where the switch-node capacitance carries it), evaluated at
    // every substep from the instantaneous current
    double dead_time_v = 0.0;
    double dead_time_band_a = 0.05;

    void dead_time_error(double out_v_ab[2]) const
    {
        const double ia[3] = {i_ab_a[0], -0.5 * i_ab_a[0] + 0.8660254037844386 * i_ab_a[1],
                              -0.5 * i_ab_a[0] - 0.8660254037844386 * i_ab_a[1]};
        double dv[3];
        for (int p = 0; p < 3; p++) {
            dv[p] = -dead_time_v * std::max(-1.0, std::min(1.0, ia[p] / dead_time_band_a));
        }
        out_v_ab[0] = phase_to_ab_0(dv);
        out_v_ab[1] = phase_to_ab_1(dv);
    }

    // Leg voltages to alpha-beta in line-to-line amplitude units: the phase-voltage Clarke
    // transform, times sqrt(3)
    static double phase_to_ab_0(const double dv[3])
    {
        return 1.7320508075688772 * (2.0 / 3.0) * (dv[0] - 0.5 * dv[1] - 0.5 * dv[2]);
    }
    static double phase_to_ab_1(const double dv[3])
    {
        return 1.7320508075688772 * (2.0 / 3.0) * (0.8660254037844386 * (dv[1] - dv[2]));
    }

    // Apply v_ab (connected) or leave the windings open (bridge off: the current decays
    // through the body diodes within the step, assuming the back-EMF is below the bus).
    void advance(const double v_ab_v[2], bool connected, double t_s)
    {
        if (t_s <= 0.0) {
            return;
        }
        int n = substeps;
        if (connected && dead_time_v > 0.0) {
            // Within the band the dead time acts as a resistance; keep the explicit steps
            // well inside its time constant
            const double r_dt = 1.7320508075688772 * dead_time_v / dead_time_band_a;
            const double tau = l_h / (r_ohm + r_dt);
            n = std::max(n, int(std::ceil(t_s / (0.25 * tau))));
        }
        const double h = t_s / n;
        for (int k = 0; k < n; k++) {
            const double s = std::sin(theta_rad), c = std::cos(theta_rad);
            const double e_a = -omega_rad_per_s * phi_v_s_per_rad * s;
            const double e_b = omega_rad_per_s * phi_v_s_per_rad * c;
            if (connected) {
                double dt_v[2] = {0.0, 0.0};
                if (dead_time_v > 0.0) {
                    dead_time_error(dt_v);
                }
                i_ab_a[0] += h * (v_ab_v[0] + dt_v[0] - r_ohm * i_ab_a[0] - e_a) / l_h;
                i_ab_a[1] += h * (v_ab_v[1] + dt_v[1] - r_ohm * i_ab_a[1] - e_b) / l_h;
            } else {
                i_ab_a[0] = i_ab_a[1] = 0.0;
            }
            if (!hold_speed) {
                const double w_m = omega_rad_per_s / pole_pairs;
                const double torque = 0.8660254037844386 * pole_pairs * phi_v_s_per_rad * i_q() -
                                      prop_k * w_m * std::fabs(w_m);
                omega_rad_per_s += h * pole_pairs * torque / inertia_kg_m2;
            }
            theta_rad += omega_rad_per_s * h;
        }
        theta_rad = std::remainder(theta_rad, 2.0 * M_PI);
    }

    double current_amplitude_a() const { return std::hypot(i_ab_a[0], i_ab_a[1]); }

    double short_circuit_amplitude_a() const
    {
        const double e = std::fabs(omega_rad_per_s) * phi_v_s_per_rad;
        return e / std::hypot(r_ohm, omega_rad_per_s * l_h);
    }
};

// The board limits the tests use: S2740VC timing (62.5 kHz PWM, a control step every two
// PWM periods) unless a test sets others.
inline control_limits_t test_limits(float t_s = 32e-6f, float pwm_period_s = 16e-6f,
                                    bool can_coast = true)
{
    control_limits_t l{};
    l.t_s = t_s;
    l.pwm_period_s = pwm_period_s;
    l.vbus_trip_v = 32.0f;
    l.vbus_min_v = 6.0f;
    l.max_modulation = 0.95f;
    l.can_coast = can_coast;
    l.probe_max_a = 20.0f;
    l.probe_still_a = 0.3f;
    l.identify.start_frequency_hz = 2812.5f;
    l.identify.min_voltage_v = 1.0f / 8.0f;
    l.identify.start_voltage_v = 0.25f;
    l.identify.max_voltage_v = 4.0f;
    l.identify.min_current_a = 0.5f;
    l.identify.max_current_a = 6.0f;
    return l;
}

// Parameters matching a MotorSim, R and L known (no identification)
inline control_params_t test_params(const MotorSim& m, bool identify = false)
{
    control_params_t p{};
    p.rs_r = float(m.r_ohm);
    p.ls_h = float(m.l_h);
    // phi = 60 / (2 pi Kv pole_pairs)
    p.kv_rpm_per_v = float(60.0 / (2.0 * M_PI * m.phi_v_s_per_rad * m.pole_pairs));
    p.num_poles = uint32_t(2 * m.pole_pairs);
    p.max_current_a = 40.0f;
    p.max_voltage_v = 14.8f;
    p.accel_voltage_v = 1.0f;
    p.bandwidth_hz = 100.0f;
    p.gain = 1.0f;
    p.braking_frac = 1.0f;
    p.reverse = false;
    p.identify = identify;
    return p;
}

inline const double v_zero[2] = {0.0, 0.0};

inline control_command_t idle_command()
{
    control_command_t c{};
    c.current_scale = 1.0f;
    c.regen_start_v = 1e3f;      // braking not derated
    c.regen_slope_per_v = 0.0f;
    return c;
}

// The drive: one current sample per control period at the PWM peak (P/2 after the timer
// update), and a new output from the next update event. Between samples the bridge applies the
// previous output for T - P/2 and the new one for P/2. Switching the bridge off (TIM1 MOE)
// takes effect at once; switching it on takes the ISR's run time (turn_on_delay_s) after the
// sample, with the duties already loaded. bridge_ready: on for the whole last period.
struct DriveSim {
    MotorControl core;
    control_limits_t limits;
    float vbus_v = 16.0f;
    uint32_t fault = 0;           // drive fault reported at the next sample
    double dead_time_s = 0.0;     // modelled per phase from the current's sign
    bool compensate_dead_time = true;
    double compensation_band_a = 0.5;  // ten times the model's: the drive's is cruder
    drive_output_t out{};         // last output (applies from the next update event)
    drive_output_t prev{};        // the one before
    double turn_on_delay_s = 8e-6;
    bool ready_next = false;      // the bridge was on for the whole of this period
    double t = 0.0;

    explicit DriveSim(const control_limits_t& l = test_limits()) : limits(l)
    {
        core.init(limits);
    }

    // The output with the drive's dead-time compensation, per phase from the expected current
    // (the motor model applies the dead-time error itself, from the actual current)
    void applied(const drive_output_t& o, double v[2]) const
    {
        v[0] = o.v_ab_v[0];
        v[1] = o.v_ab_v[1];
        if (dead_time_s <= 0.0 || !compensate_dead_time) {
            return;
        }
        const double k = dead_time_s / double(limits.pwm_period_s) * double(vbus_v);
        const double ia = double(o.i_ab_a[0]), ib = double(o.i_ab_a[1]);
        const double ie[3] = {ia, -0.5 * ia + 0.8660254037844386 * ib,
                              -0.5 * ia - 0.8660254037844386 * ib};
        double dv[3];
        for (int p = 0; p < 3; p++) {
            dv[p] = k * std::max(-1.0, std::min(1.0, ie[p] / compensation_band_a));
        }
        v[0] += MotorSim::phase_to_ab_0(dv);
        v[1] += MotorSim::phase_to_ab_1(dv);
    }

    // One control period: sample, run the core, then the bridge until the next sample
    void step(MotorSim& m)
    {
        drive_sample_t in{};
        m.sample(in.i_ab_a);
        in.vbus_v = vbus_v;
        in.fault = fault;
        in.bridge_ready = ready_next;
        fault = 0;

        prev = out;
        core.step(in, out);
        core.finish();
        if (in.fault) {
            // The drive switches the bridge off itself before calling the core
            prev.bridge = DRIVE_BRIDGE_OFF;
        }

        const double tt = double(limits.t_s), half_p = 0.5 * double(limits.pwm_period_s);
        const bool on = out.bridge == DRIVE_BRIDGE_ON;
        const bool was_on = prev.bridge == DRIVE_BRIDGE_ON;
        if (!was_on) {
            // The duties loaded while off are the zero vector
            prev.v_ab_v[0] = prev.v_ab_v[1] = 0.0f;
            prev.i_ab_a[0] = prev.i_ab_a[1] = 0.0f;
        }
        m.dead_time_v = dead_time_s > 0.0 ?
                        dead_time_s / double(limits.pwm_period_s) * double(vbus_v) : 0.0;
        double v[2];
        double first = tt - half_p;
        if (on && !was_on) {
            const double delay = std::min(turn_on_delay_s, first);
            m.advance(v_zero, false, delay);
            first -= delay;
        }
        applied(prev, v);
        m.advance(v, on, first);
        applied(out, v);
        m.advance(v, on, half_p);
        ready_next = on && was_on;
        t += tt;
    }

    void run(MotorSim& m, double seconds)
    {
        const int n = int(seconds / double(limits.t_s) + 0.5);
        for (int k = 0; k < n; k++) {
            step(m);
        }
    }

    control_telemetry_t tel() const { return core.snapshot(); }
};

// Electrical angle difference, wrapped to +/- pi
inline double angle_diff(double a, double b)
{
    return std::remainder(a - b, 2.0 * M_PI);
}

}  // namespace vectorcontrol::test
