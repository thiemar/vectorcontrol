// Review issue 3: a zero RawCommand used to be treated as "no command", so the last nonzero
// voltage stayed applied until the 500 ms throttle timeout. Zero now stops the motor at once.
#include <initializer_list>

#include "check.hpp"
#include "command.h"

namespace {

motor_params_t params()
{
    motor_params_t mp{};
    mp.max_voltage_v = 14.8f;
    mp.accel_voltage_v = 1.0f;
    mp.max_current_a = 40.0f;
    return mp;
}

throttle_command_t cmd(int16_t raw) { return {true, raw}; }
const throttle_command_t kNone = {false, 0};

void zero_command_stops_a_running_motor_immediately()
{
    const motor_params_t mp = params();
    for (controller_mode_t mode : {CONTROLLER_VOLTAGE, CONTROLLER_IDLING}) {
        command_decision_t d = command_decide(mode, false, false, cmd(0), 16.0f, mp, 1000u, 990u);
        CHECK(d.action == COMMAND_STOP);
        CHECK(d.refresh);
        CHECK(d.voltage_setpoint_v == 0.0f);
    }
}

void zero_command_while_stopped_does_nothing()
{
    const motor_params_t mp = params();
    for (controller_mode_t mode : {CONTROLLER_STOPPED, CONTROLLER_STOPPING}) {
        command_decision_t d = command_decide(mode, false, false, cmd(0), 16.0f, mp, 1000u, 0u);
        CHECK(d.action == COMMAND_NONE);
        CHECK(d.refresh);
    }
}

void nonzero_command_runs_with_the_scaled_voltage()
{
    const motor_params_t mp = params();
    command_decision_t d =
        command_decide(CONTROLLER_STOPPED, false, false, cmd(4096), 12.0f, mp, 0u, 0u);
    CHECK(d.action == COMMAND_RUN);
    CHECK(d.refresh);
    // Half of the lower of Vbus (12 V) and mot_v_max (14.8 V)
    CHECK_NEAR(d.voltage_setpoint_v, 6.0f, 1e-5);

    // Small commands are raised to the acceleration voltage so the motor starts
    CHECK_NEAR(command_voltage_from_raw(1, 12.0f, mp), 1.0f, 1e-6);
    CHECK_NEAR(command_voltage_from_raw(-1, 12.0f, mp), -1.0f, 1e-6);
    // Full scale is limited by mot_v_max
    CHECK_NEAR(command_voltage_from_raw(8191, 24.0f, mp), 14.8f * 8191.0f / 8192.0f, 1e-4);
}

void missing_commands_time_out_after_500_ms()
{
    const motor_params_t mp = params();
    command_decision_t d =
        command_decide(CONTROLLER_VOLTAGE, false, false, kNone, 16.0f, mp, 1500u, 1000u);
    CHECK(d.action == COMMAND_NONE);
    CHECK(!d.refresh);
    d = command_decide(CONTROLLER_VOLTAGE, false, false, kNone, 16.0f, mp, 1501u, 1000u);
    CHECK(d.action == COMMAND_STOP);
    CHECK(!d.refresh);
    // Already stopping or stopped: nothing to do
    d = command_decide(CONTROLLER_STOPPING, false, false, kNone, 16.0f, mp, 5000u, 1000u);
    CHECK(d.action == COMMAND_NONE);
    d = command_decide(CONTROLLER_STOPPED, false, false, kNone, 16.0f, mp, 5000u, 1000u);
    CHECK(d.action == COMMAND_NONE);
}

void commands_ignored_on_fault_abort_and_enumeration()
{
    const motor_params_t mp = params();
    command_decision_t d =
        command_decide(CONTROLLER_STOPPED, true, false, cmd(4096), 16.0f, mp, 0u, 0u);
    CHECK(d.action == COMMAND_NONE);
    CHECK(!d.refresh);
    d = command_decide(CONTROLLER_ABORTING, false, false, cmd(4096), 16.0f, mp, 0u, 0u);
    CHECK(d.action == COMMAND_NONE);
    d = command_decide(CONTROLLER_STOPPED, false, true, cmd(4096), 16.0f, mp, 0u, 0u);
    CHECK(d.action == COMMAND_NONE);
    CHECK(!d.refresh);
}

// The main loop's use of command_decide, over time: run at half throttle, then the flight
// controller sends zero (disarm). The motor must start stopping on the first zero, not 500 ms
// later.
void disarm_sequence_stops_on_the_first_zero()
{
    const motor_params_t mp = params();
    controller_mode_t mode = CONTROLLER_STOPPED;
    uint32_t last_update = 0u;
    uint32_t stop_time = 0u;
    for (uint32_t t = 0u; t < 2000u; t++) {
        // RawCommand at 400 Hz-ish: every 2 ms
        throttle_command_t c = kNone;
        if (t % 2u == 0u) {
            c = cmd(t < 1000u ? 4096 : 0);
        }
        command_decision_t d = command_decide(mode, false, false, c, 16.0f, mp, t, last_update);
        if (d.refresh) {
            last_update = t;
        }
        if (d.action == COMMAND_RUN) {
            mode = CONTROLLER_VOLTAGE;
        } else if (d.action == COMMAND_STOP) {
            mode = CONTROLLER_STOPPING;
            if (!stop_time) {
                stop_time = t;
            }
        }
    }
    CHECK(mode == CONTROLLER_STOPPING);
    CHECK(stop_time == 1000u);
}

}  // namespace

TEST_MAIN({
    zero_command_stops_a_running_motor_immediately();
    zero_command_while_stopped_does_nothing();
    nonzero_command_runs_with_the_scaled_voltage();
    missing_commands_time_out_after_500_ms();
    commands_ignored_on_fault_abort_and_enumeration();
    disarm_sequence_stops_on_the_first_zero();
})
