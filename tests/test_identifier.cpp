// Motor identification (identifier.h) through the control core on the simulated drive: R from
// two DC tests, L from the quadrature part of four AC tests, across drone-sized motors, with
// and without dead time, at both PWM-to-control ratios. Review issue 9.
#include <algorithm>
#include <cmath>
#include <initializer_list>

#include "check.hpp"
#include "motor_sim.hpp"

using namespace vectorcontrol::test;

namespace {

struct Result {
    control_telemetry_t tel;
    double peak_a;
    double seconds;
};

Result identify(double r_ohm, double l_h, double dead_time_s, int n, double noise_a = 0.05)
{
    MotorSim m;
    m.r_ohm = r_ohm;
    m.l_h = l_h;
    m.hold_speed = true;
    m.measurement_noise_a = noise_a;
    DriveSim d(n == 2 ? test_limits(32e-6f, 16e-6f) : test_limits(32e-6f, 32e-6f));
    d.dead_time_s = dead_time_s;
    control_params_t p = test_params(m, true);
    p.rs_r = 1e-3f;   // the parameter defaults
    p.ls_h = 1e-3f;
    d.core.set_params(p, 1u);
    control_command_t c = idle_command();
    c.throttle = 0.3f;
    c.run = true;
    d.core.set_command(c);
    Result res{};
    int k = 0;
    for (; k < int(2.0 / 32e-6); k++) {
        d.step(m);
        res.peak_a = std::max(res.peak_a, m.current_amplitude_a());
        const control_state_t s = d.tel().state;
        if (k > 4 && s != CONTROL_PROBE && s != CONTROL_IDENTIFY) {
            break;
        }
    }
    res.tel = d.tel();
    res.seconds = k * 32e-6;
    return res;
}

struct Motor {
    double r_ohm, l_h;
};

// From a large low-resistance motor to a small high-impedance one
const Motor kMotors[] = {{0.03, 8e-6}, {0.12, 25e-6}, {0.5, 200e-6}, {2.0, 1e-3}};

void measures_r_and_l()
{
    for (const Motor& mo : kMotors) {
        for (int n : {1, 2}) {
            const Result res = identify(mo.r_ohm, mo.l_h, 0.0, n);
            CHECK(res.tel.state == CONTROL_RUN);
            CHECK(res.tel.identify_count == 1u);
            CHECK_NEAR(res.tel.identified_rs_r, mo.r_ohm, 0.02 * mo.r_ohm);
            CHECK_NEAR(res.tel.identified_ls_h, mo.l_h, 0.02 * mo.l_h);
            // The overcurrent guard: no sample over twice max_current_a (6 A)
            CHECK(res.peak_a < 2.0 * 6.0);
            CHECK(res.seconds < 0.5);
        }
    }
}

void dead_time_does_not_bias_r()
{
    // 200 ns per phase at 62.5 kHz, 400 ns at 31.25 kHz: 0.2 V per phase at 16 V, which is
    // more than the lowest test voltage. The drive compensates it from the expected current,
    // imperfectly (its band is ten times the model's).
    for (const Motor& mo : kMotors) {
        for (int n : {1, 2}) {
            const Result res = identify(mo.r_ohm, mo.l_h, n == 2 ? 200e-9 : 400e-9, n);
            CHECK(res.tel.state == CONTROL_RUN);
            CHECK_NEAR(res.tel.identified_rs_r, mo.r_ohm, 0.03 * mo.r_ohm);
            // L moves with what the compensation leaves, most on the smallest inductance
            CHECK_NEAR(res.tel.identified_ls_h, mo.l_h, 0.3 * mo.l_h);
        }
    }
}

void out_of_range_windings_fail()
{
    // An open phase (almost no current at the highest voltage)
    Result res = identify(50.0, 0.05, 0.0, 2);
    CHECK(res.tel.state == CONTROL_FAULT);
    CHECK(res.tel.fault == CONTROL_FAULT_IDENTIFY);
    // Lower resistance than the lowest test voltage can measure (0.125 V / 6 A)
    res = identify(0.012, 3e-6, 0.0, 2);
    CHECK(res.tel.state == CONTROL_FAULT);
    CHECK(res.tel.fault == CONTROL_FAULT_IDENTIFY);
    CHECK(res.peak_a < 2.0 * 6.0 + 1.0);
}

void plausibility_matches_the_parameter_ranges()
{
    const float t = 32e-6f;
    CHECK(MotorIdentifier::plausible(0.12f, 25e-6f, t));
    CHECK(!MotorIdentifier::plausible(0.0005f, 25e-6f, t));   // below mot_rs's range
    CHECK(!MotorIdentifier::plausible(25.0f, 1e-3f, t));      // above it
    CHECK(!MotorIdentifier::plausible(0.12f, 5e-7f, t));      // below mot_ls's range
    // R T / L >= 0.5: the current loop's integrator would be unstable
    CHECK(!MotorIdentifier::plausible(1.0f, 60e-6f, t));
    CHECK(MotorIdentifier::plausible(1.0f, 70e-6f, t));
}

}  // namespace

TEST_MAIN({
    measures_r_and_l();
    dead_time_does_not_bias_r();
    out_of_range_windings_fail();
    plausibility_matches_the_parameter_ranges();
})
