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

#include <algorithm>
#include "command.h"


float command_voltage_from_raw(
    int16_t raw,
    float vbus_v,
    const struct motor_params_t& motor_params
) {
    float setpoint;

    /* Scale 0-8191 to represent 0 to maximum voltage. */
    setpoint = std::min(motor_params.max_voltage_v, vbus_v) *
               float(raw) * float(1.0 / 8192.0);
    if (raw > 0 && setpoint < motor_params.accel_voltage_v) {
        setpoint = motor_params.accel_voltage_v;
    }
    if (raw < 0 && setpoint > -motor_params.accel_voltage_v) {
        setpoint = -motor_params.accel_voltage_v;
    }

    return setpoint;
}


struct command_decision_t command_decide(
    enum controller_mode_t mode,
    bool fault,
    bool enumeration_active,
    const struct throttle_command_t& command,
    float vbus_v,
    const struct motor_params_t& motor_params,
    uint32_t now_ms,
    uint32_t last_update_ms
) {
    struct command_decision_t decision;

    decision.action = COMMAND_NONE;
    decision.voltage_setpoint_v = 0.0f;
    decision.refresh = false;

    /*
    Commands are ignored after a fault, while the motor is aborting, and while
    enumeration is active.
    */
    if (command.received && !fault && mode != CONTROLLER_ABORTING &&
            !enumeration_active) {
        decision.refresh = true;
        if (command.raw != 0) {
            decision.action = COMMAND_RUN;
            decision.voltage_setpoint_v =
                command_voltage_from_raw(command.raw, vbus_v, motor_params);
        } else if (mode == CONTROLLER_VOLTAGE || mode == CONTROLLER_IDLING) {
            /*
            Zero is an explicit stop (flight controllers send it to disarm or
            cut throttle), so spin down now rather than at the timeout.
            */
            decision.action = COMMAND_STOP;
        }
    } else if (mode != CONTROLLER_STOPPED && mode != CONTROLLER_STOPPING &&
               mode != CONTROLLER_ABORTING &&
               mode != CONTROLLER_IDENTIFYING &&
               now_ms - last_update_ms > THROTTLE_TIMEOUT_MS) {
        /*
        Stop gracefully if the present command mode doesn't provide an
        updated setpoint in the required period.
        */
        decision.action = COMMAND_STOP;
    }

    return decision;
}
