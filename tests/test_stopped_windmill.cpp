// Review issue 5: CONTROLLER_STOPPED used to apply the zero vector with the bridge enabled,
// shorting a turning motor's windings through the FETs with nothing limiting the current. It
// now keeps the current loop regulating to zero. These runs turn the rotor externally (a
// windmilling propeller, or a hand-spun one during esc_index enumeration) with the controller
// in STOPPED, and compare the current with the zero-vector short circuit.
//
// Two starts: spun up from rest while the controller watches (the normal case: STOPPED follows
// STOPPING, or the rotor is at rest at boot), and a cold start with the rotor already at speed
// and its angle unknown (an in-air reset). The cold start settles to near zero too, but for the
// first few milliseconds, until the observer locks, the current can exceed the short circuit:
// see the printed peaks. That case also breaks motor identification (review issue 9) and is not
// fixed here.
#include <algorithm>
#include <cstdio>

#include <initializer_list>

#include "check.hpp"
#include "motor_sim.hpp"

using vectorcontrol::test::ControlHarness;
using vectorcontrol::test::MotorSim;

namespace {

struct Result {
    double peak_a;            // largest current amplitude over the whole run
    double settled_peak_a;    // largest current amplitude over the last 100 ms
    double short_circuit_a;   // what the zero vector would give
};

// ramp_s == 0: cold start at full speed. Otherwise the rotor accelerates from rest to full
// speed over ramp_s seconds.
Result run_windmill(double omega_e_rad_per_s, double seconds, double ramp_s,
                    double noise_a = 0.0)
{
    MotorSim motor;
    motor.theta_rad = 0.7;  // rotor angle unknown to the estimator at start
    motor.measurement_noise_a = noise_a;
    ControlHarness ctl(motor);

    const int steps = int(seconds / double(ctl.t_s));
    const int settle_from = steps - int(0.1 / double(ctl.t_s));
    double peak = 0.0, settled_peak = 0.0;
    for (int k = 0; k < steps; k++) {
        const double t = k * double(ctl.t_s);
        motor.omega_rad_per_s =
            ramp_s > 0.0 ? omega_e_rad_per_s * std::min(1.0, t / ramp_s) : omega_e_rad_per_s;
        ctl.step(motor);
        peak = std::max(peak, motor.current_amplitude_a());
        if (k >= settle_from) {
            settled_peak = std::max(settled_peak, motor.current_amplitude_a());
        }
    }
    CHECK(ctl.state.mode == CONTROLLER_STOPPED);
    CHECK(!ctl.state.fault);
    motor.omega_rad_per_s = omega_e_rad_per_s;
    return {peak, settled_peak, motor.short_circuit_amplitude_a()};
}

void zero_vector_reference_is_a_short_circuit()
{
    // The model itself: zero volts at the terminals gives the short-circuit current.
    MotorSim motor;
    motor.omega_rad_per_s = 3000.0;
    const float zero[2] = {0.0f, 0.0f};
    for (int k = 0; k < 20000; k++) {
        motor.advance(zero, 32e-6);
    }
    CHECK_NEAR(motor.current_amplitude_a(), motor.short_circuit_amplitude_a(),
               0.02 * motor.short_circuit_amplitude_a());
    CHECK(motor.short_circuit_amplitude_a() > 25.0);
}

// Electrical speeds from a slow hand spin to a fast windmill (about 1,000 to 10,000 rpm
// mechanical on a 14-pole motor), both directions.
const double kSpeeds[] = {700.0, 1500.0, 3000.0, 5000.0, 7300.0};

void stopped_does_not_short_a_motor_spun_up()
{
    for (double w : kSpeeds) {
        for (double sign : {1.0, -1.0}) {
            Result r = run_windmill(sign * w, 0.8, 0.3);
            std::printf("spun up to w_e=%+7.0f rad/s: peak %5.2f A, settled %5.2f A, "
                        "zero vector %6.2f A\n",
                        sign * w, r.peak_a, r.settled_peak_a, r.short_circuit_a);
            // Regulated to near zero throughout: under 5 % of the short-circuit current and
            // under 1 A.
            CHECK(r.peak_a < 0.05 * r.short_circuit_a);
            CHECK(r.peak_a < 1.0);
        }
    }
}

void stopped_cold_start_on_a_turning_motor_settles()
{
    for (double w : kSpeeds) {
        for (double sign : {1.0, -1.0}) {
            Result r = run_windmill(sign * w, 0.5, 0.0);
            std::printf("cold start at w_e=%+7.0f rad/s: peak %6.2f A (first ms), settled %5.2f A, "
                        "zero vector %6.2f A\n",
                        sign * w, r.peak_a, r.settled_peak_a, r.short_circuit_a);
            CHECK(r.settled_peak_a < 0.05 * r.short_circuit_a);
            CHECK(r.settled_peak_a < 1.0);
        }
    }
}

void stopped_with_measurement_noise()
{
    // 0.2 A rms of current-sense noise: still regulated, nothing runs away.
    for (double w : {1500.0, 5000.0}) {
        Result r = run_windmill(w, 0.8, 0.3, 0.2);
        std::printf("spun up to w_e=%+7.0f rad/s, 0.2 A noise: peak %5.2f A, settled %5.2f A\n", w,
                    r.peak_a, r.settled_peak_a);
        CHECK(r.peak_a < 2.0);
    }
}

void stopped_motor_at_rest_stays_quiet()
{
    MotorSim motor;
    ControlHarness ctl(motor);
    double peak = 0.0, peak_v = 0.0;
    for (int k = 0; k < int(0.5 / double(ctl.t_s)); k++) {
        ctl.step(motor);
        peak = std::max(peak, motor.current_amplitude_a());
        peak_v = std::max(peak_v, std::hypot(double(ctl.last_out[0]), double(ctl.last_out[1])));
    }
    CHECK(peak < 0.01);
    CHECK(peak_v < 0.01);
}

void fault_outputs_nothing()
{
    MotorSim motor;
    motor.omega_rad_per_s = 3000.0;
    ControlHarness ctl(motor);
    for (int k = 0; k < 1000; k++) {
        ctl.step(motor, k >= 500);
    }
    CHECK(ctl.state.fault);
    CHECK(ctl.state.mode == CONTROLLER_STOPPED);
    CHECK(ctl.last_out[0] == 0.0f && ctl.last_out[1] == 0.0f);
}

}  // namespace

TEST_MAIN({
    zero_vector_reference_is_a_short_circuit();
    stopped_does_not_short_a_motor_spun_up();
    stopped_cold_start_on_a_turning_motor_settles();
    stopped_with_measurement_noise();
    stopped_motor_at_rest_stays_quiet();
    fault_outputs_nothing();
})
