// Existing estimator code under the new test framework: boot-time resistance and inductance
// identification on a stationary motor, and the position observer on a turning one.
#include <cmath>
#include <cstdio>

#include "check.hpp"
#include "motor_sim.hpp"

using vectorcontrol::test::ControlHarness;
using vectorcontrol::test::MotorSim;

namespace {

void identification_recovers_r_and_l(double r_ohm, double l_h)
{
    // identification_cb in main.cpp, with the HAL's one-period output delay
    MotorSim motor;
    motor.r_ohm = r_ohm;
    motor.l_h = l_h;
    const float t_s = 32e-6f;
    ParameterEstimator pe;
    pe.start_estimation(t_s);
    float out[2] = {0.0f, 0.0f}, last[2] = {0.0f, 0.0f}, prev[2] = {0.0f, 0.0f};
    int steps = 0;
    while (!pe.is_estimation_complete() && steps < 2000000) {
        float i_ab[2];
        motor.sample(i_ab);
        pe.update_parameter_estimate(i_ab, prev);
        pe.get_v_alpha_beta_v(out);
        motor.advance(last, double(t_s));
        prev[0] = last[0];
        prev[1] = last[1];
        last[0] = out[0];
        last[1] = out[1];
        steps++;
    }
    CHECK(pe.is_estimation_complete());
    float r, l;
    pe.calculate_r_l(r, l);
    std::printf("R %.4f ohm (true %.4f), L %.2f uH (true %.2f), %.2f s\n", double(r), r_ohm,
                double(l) * 1e6, l_h * 1e6, steps * double(t_s));
    CHECK_NEAR(r, r_ohm, 0.05 * r_ohm);
    CHECK_NEAR(l, l_h, 0.10 * l_h);
}

void observer_tracks_a_turning_rotor()
{
    MotorSim motor;
    ControlHarness ctl(motor);
    const double w = 4000.0;
    for (int k = 0; k < int(0.6 / double(ctl.t_s)); k++) {
        motor.omega_rad_per_s = w * std::min(1.0, k * double(ctl.t_s) / 0.3);
        ctl.step(motor);
    }
    CHECK_NEAR(ctl.motor_state.angular_velocity_rad_per_s, w, 0.01 * w);
    // The estimate is of the angle at the current sample; the model has moved on by one period
    const double err = std::remainder(double(ctl.motor_state.angle_rad) -
                                      (motor.theta_rad - w * double(ctl.t_s)), 2.0 * M_PI);
    std::printf("observer at %.0f rad/s: speed %.1f, angle error %.3f rad\n", w,
                double(ctl.motor_state.angular_velocity_rad_per_s), err);
    CHECK(std::fabs(err) < 0.2);
}

}  // namespace

TEST_MAIN({
    identification_recovers_r_and_l(0.12, 25e-6);
    identification_recovers_r_and_l(0.05, 12e-6);
    identification_recovers_r_and_l(0.4, 80e-6);
    observer_tracks_a_turning_rotor();
})
