// Outer control loop and fault handling.
//
// Review issue 6: the VOLTAGE-mode current band was accel + current_setpoint with the signed
// setpoint, so while braking the band shrank and braking settled at half the acceleration
// current. Review issue 4: regeneration and temperature derating, applied while STOPPING too,
// and the absolute bus overvoltage trip.
#include "check.hpp"
#include "motor_sim.hpp"
#include "protection.h"

using vectorcontrol::test::ControlHarness;
using vectorcontrol::test::MotorSim;

namespace {

// Defaults as main.cpp computes them, for R = 0.12 ohm: accel 8.33 A, max 40 A, braking 40 A
controller_constants_t constants()
{
    MotorSim motor;
    ControlHarness h(motor);
    return h.constants;
}

// Motor turning at 6,667 rad/s electrical with phi = 1.5 mV s/rad: 10 V of back-EMF
motor_state_t spinning()
{
    motor_state_t ms{};
    ms.angular_velocity_rad_per_s = 6667.0f;
    ms.v_dq_v[1] = 10.0f;
    return ms;
}

const float kPhi = 1.5e-3f;

float settle(controller_mode_t mode, float voltage_setpoint, const control_derate_t& derate,
             const motor_state_t& ms, int steps = 20000)
{
    const controller_constants_t c = constants();
    float cs = 0.0f;
    for (int k = 0; k < steps; k++) {
        outer_loop_result_t r = control_outer_loop(mode, voltage_setpoint, cs, ms, kPhi, c, derate);
        cs = r.current_setpoint;
    }
    return cs;
}

void braking_reaches_the_braking_limit()
{
    const control_derate_t none = {1.0f, 1.0f};
    // Command 5 V against 10 V of back-EMF: the demand is -42 A, limited to the 40 A braking
    // limit (ctl_braking = 1). The signed band used to stop it at -accel/2 = -4.2 A.
    CHECK_NEAR(settle(CONTROLLER_VOLTAGE, 5.0f, none, spinning()), -40.0f, 0.05);
    // Accelerating is symmetric
    CHECK_NEAR(settle(CONTROLLER_VOLTAGE, 15.0f, none, spinning()), 40.0f, 0.05);
}

void braking_follows_ctl_braking()
{
    controller_constants_t c = constants();
    c.braking_current_a = 40.0f * 0.25f;
    const control_derate_t none = {1.0f, 1.0f};
    float cs = 0.0f;
    for (int k = 0; k < 20000; k++) {
        cs = control_outer_loop(CONTROLLER_VOLTAGE, 5.0f, cs, spinning(), kPhi, c, none)
                 .current_setpoint;
    }
    CHECK_NEAR(cs, -10.0f, 0.05);
}

void low_back_emf_keeps_the_acceleration_limit()
{
    // Below 1 V of estimated back-EMF the band is the acceleration current only
    motor_state_t ms{};
    ms.angular_velocity_rad_per_s = 100.0f;
    ms.v_dq_v[1] = 0.15f;
    const control_derate_t none = {1.0f, 1.0f};
    const float accel = constants().accel_current_a;
    CHECK_NEAR(settle(CONTROLLER_VOLTAGE, 14.0f, none, ms), accel, 0.01);
}

void regeneration_derates_braking_only()
{
    const control_derate_t half_regen = {1.0f, 0.5f};
    CHECK_NEAR(settle(CONTROLLER_VOLTAGE, 5.0f, half_regen, spinning()), -20.0f, 0.05);
    CHECK_NEAR(settle(CONTROLLER_VOLTAGE, 15.0f, half_regen, spinning()), 40.0f, 0.05);
    const control_derate_t no_regen = {1.0f, 0.0f};
    CHECK_NEAR(settle(CONTROLLER_VOLTAGE, 5.0f, no_regen, spinning()), 0.0f, 1e-6);
}

void temperature_derates_both_directions()
{
    const control_derate_t hot = {0.5f, 1.0f};
    CHECK_NEAR(settle(CONTROLLER_VOLTAGE, 5.0f, hot, spinning()), -20.0f, 0.05);
    CHECK_NEAR(settle(CONTROLLER_VOLTAGE, 15.0f, hot, spinning()), 20.0f, 0.05);
}

void stopping_brakes_within_the_regeneration_limit()
{
    const controller_constants_t c = constants();
    const motor_state_t ms = spinning();
    const float expected = -std::max(c.accel_current_a / 8.0f, 0.5f);

    outer_loop_result_t r =
        control_outer_loop(CONTROLLER_STOPPING, 0.0f, 0.0f, ms, kPhi, c, {1.0f, 1.0f});
    CHECK_NEAR(r.current_setpoint, expected, 1e-5);
    CHECK(r.mode == CONTROLLER_STOPPING);

    // At the regeneration limit, STOPPING no longer pushes current back into the supply (it
    // used to ignore the limit)
    r = control_outer_loop(CONTROLLER_STOPPING, 0.0f, 0.0f, ms, kPhi, c, {1.0f, 0.0f});
    CHECK_NEAR(r.current_setpoint, 0.0f, 1e-6);

    // Reverse rotation brakes the other way
    motor_state_t rev = ms;
    rev.angular_velocity_rad_per_s = -6667.0f;
    rev.v_dq_v[1] = -10.0f;
    r = control_outer_loop(CONTROLLER_STOPPING, 0.0f, 0.0f, rev, kPhi, c, {1.0f, 1.0f});
    CHECK_NEAR(r.current_setpoint, -expected, 1e-5);

    // Below 0.25 V of back-EMF, STOPPING ends
    motor_state_t slow{};
    slow.v_dq_v[1] = 0.2f;
    r = control_outer_loop(CONTROLLER_STOPPING, 0.0f, 0.0f, slow, kPhi, c, {1.0f, 1.0f});
    CHECK(r.mode == CONTROLLER_STOPPED);
}

void bus_overvoltage_latches_a_fault()
{
    MotorSim motor;
    motor.omega_rad_per_s = 2000.0;
    ControlHarness ctl(motor);
    for (int k = 0; k < 2000; k++) {
        ctl.vbus_v = (k >= 1000 && k < 1100) ? 33.0f : 16.0f;
        ctl.step(motor);
        if (k == 999) {
            CHECK(!ctl.state.fault);
        }
    }
    // Latched: the bus came back down, but the controller stays stopped with no output
    CHECK(ctl.state.fault);
    CHECK(ctl.state.fault_detail == PROTECTION_FAULT_VBUS_OVERVOLTAGE);
    CHECK(ctl.state.mode == CONTROLLER_STOPPED);
    CHECK(ctl.last_out[0] == 0.0f && ctl.last_out[1] == 0.0f);
}

void hal_fault_stops_a_running_motor()
{
    MotorSim motor;
    motor.omega_rad_per_s = 2000.0;
    ControlHarness ctl(motor);
    ctl.state.mode = CONTROLLER_VOLTAGE;
    ctl.state.voltage_setpoint = 5.0f;
    for (int k = 0; k < 200; k++) {
        ctl.step(motor, k >= 100);
    }
    CHECK(ctl.state.fault);
    CHECK(ctl.state.fault_detail == 0u);
    CHECK(ctl.state.mode == CONTROLLER_STOPPED);
    CHECK(ctl.last_out[0] == 0.0f && ctl.last_out[1] == 0.0f);
}

}  // namespace

TEST_MAIN({
    braking_reaches_the_braking_limit();
    braking_follows_ctl_braking();
    low_back_emf_keeps_the_acceleration_limit();
    regeneration_derates_braking_only();
    temperature_derates_both_directions();
    stopping_brakes_within_the_regeneration_limit();
    bus_overvoltage_latches_a_fault();
    hal_fault_stops_a_running_motor();
})
