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


enum controller_mode_t {
    CONTROLLER_STOPPED,
    CONTROLLER_IDENTIFYING,
    CONTROLLER_VOLTAGE,
    CONTROLLER_STOPPING,
    CONTROLLER_IDLING,
    CONTROLLER_ABORTING
};


/*
Throttle timeout -- if we don't receive a setpoint update in this long,
we spin the motor down
*/
#define THROTTLE_TIMEOUT_MS 500u


/* One throttle value addressed to this ESC, from a RawCommand message */
struct throttle_command_t {
    bool received;   /* a RawCommand carried a value for this ESC */
    int16_t raw;     /* -8192 .. 8191; zero means stop */
};


/* What the main loop should do with the controller mode and setpoint */
enum command_action_t {
    COMMAND_NONE,     /* leave mode and setpoint alone */
    COMMAND_RUN,      /* enter or stay in VOLTAGE mode at voltage_setpoint_v */
    COMMAND_STOP      /* spin down (STOPPING) with a zero setpoint */
};


struct command_decision_t {
    enum command_action_t action;
    float voltage_setpoint_v;
    /* True if the command counts as a setpoint update for the timeout */
    bool refresh;
};


/*
Scale a RawCommand value to a voltage setpoint: 0-8191 maps to 0 to the lower
of the motor voltage limit and Vbus, with a minimum magnitude of the
acceleration voltage so the motor starts.
*/
float command_voltage_from_raw(
    int16_t raw,
    float vbus_v,
    const struct motor_params_t& motor_params
);


/*
Decide how a throttle command (or its absence) changes the controller mode.
A zero command stops the motor straight away, the same as a timeout but
without the 500 ms wait.
*/
struct command_decision_t command_decide(
    enum controller_mode_t mode,
    bool fault,
    bool enumeration_active,
    const struct throttle_command_t& command,
    float vbus_v,
    const struct motor_params_t& motor_params,
    uint32_t now_ms,
    uint32_t last_update_ms
);
