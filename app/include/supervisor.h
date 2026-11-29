/*
Copyright (C) 2014-2026 Thiemar Pty Ltd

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
#include "motor_control.h"
#include "configuration.h"
#include "command.h"
#include "protection.h"


/*
The supervisor: everything between the DroneCAN node and the control core
that runs in the main loop. Portable (no hardware access), so the host tests
run it as the board does; main.cpp feeds it what the node received and what
the board measured, and carries out what it asks for.

- Throttle: esc.RawCommand to the core's run and throttle (command.h), with
  the zero stop and the 500 ms timeout.
- Derating: the motor current limit for temperature (protection.h), and
  the bus voltage braking derates from (the resting bus voltage, taken while
  disarmed); the core derates braking from it every step.
- Telemetry: the core publishes it every 10 ms (motor_control.h); the
  supervisor copies it when it changes, never waits for it, and keeps the
  last good copy. No new telemetry for SUPERVISOR_TELEMETRY_TIMEOUT_MS means
  the control interrupt has stopped: main.cpp stops the bridge and lets the
  watchdog reset the MCU.
- Parameters: when the configuration changes, the core gets the new motor
  and control parameters with their revision; it takes them at the next arm
  (motor_control.h), so a running motor keeps the ones it started with.
- Identification: a measurement the core made writes mot_rs and mot_ls,
  clears mot_ident, and saves the parameters once it is safe to.
- Kv: the flux linkage the observer settled on, after a second or more of
  running locked, becomes mot_kv at disarm (applied at the next arm, saved
  with the next save).
- Flash: a save or erase (from param.ExecuteOpcode or the identification)
  waits until the motor is disarmed and the bridge is off, parking a board
  that cannot coast (review issue 19): erasing a page stalls the
  flash-resident control interrupt for tens of milliseconds.
- Gate driver: faults go to the core as an external fault and latch it;
  warnings only set the node's health to WARNING (review issue 18). Once the
  core has been in FAULT for its hold time and is disarmed, the supervisor
  asks the gate driver to clear its latched faults, at most every 100 ms.
- In flight (ctl_flight_override, the core's in_flight): no temperature
  derating, and a gate driver fault is cleared as soon as the core has shut
  the bridge down, armed or not, so the core starts the motor again. Each
  limit the override ignores (the core's flight_fault, a gate driver fault,
  the bus over its trip, or a temperature that would derate) is kept in
  esc_state_t.overridden until the next arm: health ERROR on the node.
*/


/* Gate driver status, polled by main.cpp each millisecond (board hooks) */
struct gate_status_t {
    uint32_t fault;          /* latched fault code, 0 if none */
    uint32_t warning;        /* warning code, 0 if none */
};


enum supervisor_flash_t : uint8_t {
    SUPERVISOR_FLASH_NONE = 0,
    SUPERVISOR_FLASH_SAVE,
    SUPERVISOR_FLASH_ERASE   /* every parameter to its default, then save */
};


enum supervisor_reply_t : uint8_t {
    SUPERVISOR_REPLY_NONE = 0,   /* the node's request is still pending */
    SUPERVISOR_REPLY_OK,
    SUPERVISOR_REPLY_REFUSED     /* the motor is running */
};


struct supervisor_input_t {
    uint32_t now_ms;
    bool throttle_received;      /* a RawCommand value for this ESC */
    int16_t throttle_raw;
    bool beep_received;
    float beep_frequency_hz;
    float beep_duration_s;
    bool enumeration_active;     /* track the rotor while disarmed */
    enum supervisor_flash_t flash_request;  /* the node's pending opcode */
    float temperature_degc;
    struct gate_status_t gate;
};


struct supervisor_output_t {
    bool erase_params;           /* reset the parameters to their defaults */
    bool write_params;           /* then write them: the bridge is off now */
    enum supervisor_reply_t flash_reply;  /* answer for the node's request */
    bool clear_gate_faults;      /* ask the gate driver to clear its latch */
    bool control_stalled;        /* no telemetry from the control interrupt */
};


/* Warning codes of the supervisor's own (gate driver warnings are the board's) */
#define SUPERVISOR_WARNING_DERATED 0x7001u   /* temperature derating in force */
/* In flight: hot enough to derate, not derated (esc_state_t.overridden) */
#define SUPERVISOR_OVERRIDE_TEMPERATURE 0x7002u


/* The ESC's state, for the node's status messages */
struct esc_state_t {
    enum control_state_t state;
    bool armed;                  /* running, or about to */
    uint32_t fault;              /* 0 if none */
    uint32_t overridden;         /* the last limit ignored in flight since the
                                    arm, 0 if none */
    uint32_t warning;            /* 0 if none */
    float i_dq_a[2];
    float v_dq_v[2];
    float current_setpoint_a;
    float angle_rad;
    float angular_velocity_rad_per_s;     /* electrical, + the way a + throttle turns */
    float enumeration_velocity_rad_per_s; /* low-passed, against ctl_dir as it is now */
    float power_w;               /* real power into the motor: negative regenerates */
    float vbus_v;
    float temperature_degc;
};


/* Running locked for at least this long gives a flux linkage worth keeping */
#define SUPERVISOR_KV_LEARN_S 1.0f
/* Longest wait for the bridge to park for a flash write */
#define SUPERVISOR_PARK_TIMEOUT_MS 200u
/* Gate driver fault clear attempts, at most this often */
#define SUPERVISOR_GATE_CLEAR_MS 100u
/* Telemetry older than this: the control interrupt has stopped */
#define SUPERVISOR_TELEMETRY_TIMEOUT_MS 50u


class Supervisor {
public:
    void init(Configuration& configuration, MotorControl& core,
              const struct control_limits_t& limits,
              const struct protection_limits_t& protection, uint32_t now_ms);

    /* Every main loop iteration */
    struct supervisor_output_t update(const struct supervisor_input_t& in);

    const struct esc_state_t& esc_state(void) const { return esc_; }
    const struct control_telemetry_t& telemetry(void) const { return tel_; }
    /* The command last given to the core */
    const struct control_command_t& command(void) const { return cmd_; }

private:
    bool read_telemetry_(void);
    void update_params_(void);
    void take_measurements_(void);
    void update_esc_state_(const struct supervisor_input_t& in);

    Configuration* configuration_;
    MotorControl* core_;
    struct control_limits_t limits_;
    struct protection_limits_t protection_;

    ThrottleCommand throttle_;
    struct control_command_t cmd_;
    struct control_telemetry_t tel_; /* the last good copy */
    struct esc_state_t esc_;
    uint32_t tel_sequence_;          /* of the core's telemetry, when copied */
    uint32_t tel_fresh_ms_;          /* when it last changed */
    bool tel_timer_restart_;         /* start the telemetry timeout again at the
                                        next update: start-up, a flash write */

    uint32_t params_revision_;       /* last given to the core */
    uint32_t identify_count_;        /* measurements taken from the core */
    bool was_armed_;
    bool phi_valid_;
    float phi_v_s_per_rad_;          /* while running locked */
    uint32_t phi_locked_steps_;

    float regen_start_v_;
    uint32_t last_tick_ms_;

    bool auto_save_;                 /* identification results to save */
    bool flash_waiting_;
    uint32_t flash_wait_start_ms_;
    uint32_t park_serial_;           /* the first command that asked to park */

    uint32_t gate_fault_;            /* latched */
    uint32_t gate_fault_ms_;
    uint32_t last_clear_ms_;

    uint32_t overridden_;            /* esc_state_t.overridden */
    uint32_t flight_faults_seen_;    /* the count in the core's flight_fault */
    bool run_last_;
};
