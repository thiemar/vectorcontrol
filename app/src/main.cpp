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

#include <cstdlib>
#include <cstdint>
#include <cassert>
#include <cmath>
#include <algorithm>
#include "hal.h"
#include "can.h"
#include "park.h"
#include "perf.h"
#include "estimator.h"
#include "controller.h"
#include "command.h"
#include "control.h"
#include "protection.h"
#include "configuration.h"
#include "boot.h"
#include "node.h"


/*
"Owned" by identification_cb / control_cb (only one will be running at a given
stage in execution).
*/
static StateEstimator g_estimator;
static ParameterEstimator g_parameter_estimator;
static DQCurrentController g_current_controller;
static struct controller_constants_t g_controller_constants;


/*
Globally-visible board state updated by high-frequency callbacks and read by
the low-frequency callback (doesn't matter if it's slightly out of sync as
it's only used for reporting).
*/
volatile static struct controller_state_t g_controller_state;
volatile static struct motor_state_t g_motor_state;
volatile static struct audio_state_t g_audio_state;


/*
Current limit derating from temperature and bus voltage: written by the
low-frequency callback, read by control_cb.
*/
static const struct protection_limits_t g_protection_limits =
    PROTECTION_LIMITS_FROM_BOARD;
volatile static struct control_derate_t g_derate = {1.0f, 1.0f};
/* Bus voltage at which regenerative braking starts to derate */
volatile static float g_regen_start_v;


/* Bus and output voltage for reporting purposes */
volatile static float g_vbus_v;
volatile static float g_phi_v_s_per_rad;


/* Motor parameter estimation state -- only used on startup */
volatile static float g_measured_rs_r;
volatile static float g_measured_ls_h;


/* Enumeration state */
volatile static float g_enumeration_velocity_rad_per_s;
volatile static bool g_enumeration_active;


/* What the bootloader handed over, and the DroneCAN node */
static struct boot_info_t g_boot;
static EscNode g_node;


extern "C" int main(void);
extern "C" void identification_cb(
    float out_v_ab_v[2],
    const float last_v_ab_v[2],
    const float i_ab_a[2],
    float vbus_v
);
extern "C" void control_cb(
    float out_v_ab_v[2],
    const float last_v_ab_v[2],
    const float i_ab_a[2],
    float vbus_v
);


static void node_run(
    Configuration& configuration,
    const struct motor_params_t& motor_params
);


void identification_cb(
    float out_v_ab_v[2],
    const float last_v_ab_v[2],
    const float i_ab_a[2],
    float vbus_v
) {
    float r, l;

    /*
    Absolute bus overvoltage, as in control_step: identification drives the
    bridge, so it must not start or carry on above the trip voltage.
    */
    if (!g_controller_state.fault &&
            vbus_v > g_protection_limits.vbus_trip_v) {
        g_controller_state.fault_detail = PROTECTION_FAULT_VBUS_OVERVOLTAGE;
        g_controller_state.fault = true;
    }

    /* Handle stop condition -- set Vd, Vq to zero. */
    if (g_controller_state.fault || hal_get_fault()) {
        g_controller_state.fault = true;
        g_controller_state.mode = CONTROLLER_STOPPED;
    }

    if (g_controller_state.mode == CONTROLLER_STOPPED) {
        out_v_ab_v[0] = out_v_ab_v[1] = 0.0f;
    } else {
        /* Update the parameter estimate with those values */
        g_parameter_estimator.update_parameter_estimate(i_ab_a, last_v_ab_v);
        g_parameter_estimator.get_v_alpha_beta_v(out_v_ab_v);

        if (g_parameter_estimator.is_estimation_complete()) {
            g_parameter_estimator.calculate_r_l(r, l);
            g_measured_rs_r = r;
            g_measured_ls_h = l;
            g_controller_state.mode = CONTROLLER_STOPPED;
        }
    }

    g_vbus_v = vbus_v;
}


void control_cb(
    float out_v_ab_v[2],
    const float last_v_ab_v[2],
    const float i_ab_a[2],
    float vbus_v
) {
    struct motor_state_t motor_state;
    struct control_derate_t derate;

    derate.current_scale = g_derate.current_scale;
    derate.braking_scale = g_derate.braking_scale;

    control_step(g_estimator, g_current_controller, g_controller_constants,
                 derate, g_controller_state, g_audio_state, out_v_ab_v,
                 last_v_ab_v, i_ab_a, vbus_v, hal_get_fault(), motor_state);

    /* A latched fault switches the bridge off (the HAL keeps it off) */
    if (g_controller_state.fault) {
        hal_set_pwm_state(HAL_PWM_STATE_OFF);
    }

    /*
    Could look at low-passing these, based on the FOC status output rate
    */
    g_motor_state.angular_velocity_rad_per_s =
        motor_state.angular_velocity_rad_per_s;
    g_motor_state.angle_rad = motor_state.angle_rad;
    g_motor_state.i_dq_a[0] = motor_state.i_dq_a[0];
    g_motor_state.i_dq_a[1] = motor_state.i_dq_a[1];
    g_motor_state.v_dq_v[0] = motor_state.v_dq_v[0];
    g_motor_state.v_dq_v[1] = motor_state.v_dq_v[1];
    g_vbus_v = vbus_v;
    g_phi_v_s_per_rad = g_estimator.get_phi_estimate();
}


void systick_cb(void) {
    g_controller_state.time++;

    /* Update the enumeration velocity */
    if (g_enumeration_active) {
        g_enumeration_velocity_rad_per_s +=
            (g_motor_state.angular_velocity_rad_per_s -
                g_enumeration_velocity_rad_per_s) * 0.0004f;
    } else {
        g_enumeration_velocity_rad_per_s = 0.0f;
    }

    /* Derate the current limits for temperature and regeneration */
    g_derate.current_scale = protection_temperature_scale(
        hal_get_temperature_degc(), g_protection_limits);
    g_derate.braking_scale = protection_braking_scale(g_vbus_v,
                                                      g_regen_start_v);
}


/*
bxCAN filter banks: the messages the node subscribes to go to FIFO 0, and
service requests addressed to the node to FIFO 1 (none while it has no node
ID). The node checks everything again; the filters only keep other traffic
off the CPU.
*/
#define NODE_MESSAGE_MASK 0x00FFFF80u   /* data type ID, service flag */
#define NODE_SERVICE_MASK 0x0000FF80u   /* request flag, destination, service flag */

static void node_set_filters_(uint8_t node_id) {
    can_set_filter(0u, 0u, uint32_t(UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_ID) << 8u,
                   NODE_MESSAGE_MASK);
    can_set_filter(0u, 1u,
                   uint32_t(UAVCAN_EQUIPMENT_INDICATION_BEEPCOMMAND_ID) << 8u,
                   NODE_MESSAGE_MASK);
    can_set_filter(0u, 2u,
                   uint32_t(UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID) << 8u,
                   NODE_MESSAGE_MASK);
    if (node_id != 0u) {
        can_set_filter(1u, 3u, 0x8000u | (uint32_t(node_id) << 8u) | 0x80u,
                       NODE_SERVICE_MASK);
    } else {
        can_clear_filter(3u);
    }
}


/* Microseconds since start, from the millisecond SysTick count */
static uint64_t node_time_us_(void) {
    static uint32_t last_ms;
    static uint64_t time_us;
    const uint32_t now_ms = g_controller_state.time;

    time_us += uint64_t(uint32_t(now_ms - last_ms)) * 1000u;
    last_ms = now_ms;
    return time_us;
}


/* Longest wait for the last response to go out before a restart */
#define NODE_RESTART_TIMEOUT_MS 1000u
/* The bootloader counts a boot as good once the node has run this long */
#define NODE_CONFIRM_BOOT_MS 1000u


static void __attribute__((noreturn)) node_run(
    Configuration& configuration,
    const struct motor_params_t& motor_params
) {
    uint32_t current_time, last_setpoint_update, start_time, restart_time;
    bool restart_pending;
    uint8_t filter_id, message[8], filter_node_id;
    size_t length;
    uint32_t message_id;
    uint64_t now_us;
    float value, to_rpm, beep_frequency_hz, beep_duration_s;
    bool boot_confirmed;
    struct throttle_command_t throttle;
    struct command_decision_t decision;
    struct node_esc_state_t esc;
    struct node_identity_t identity;

    identity.name = boot_board_name;
    identity.hw_version_major = boot_hw_version_major;
    identity.hw_version_minor = boot_hw_version_minor;
    identity.sw_version_major = boot_version_major();
    identity.sw_version_minor = boot_version_minor();
    identity.vcs_commit = boot_git_hash();
    identity.image_crc = boot_image_crc();
    hal_get_unique_id(identity.unique_id);

    now_us = node_time_us_();
    if (!g_node.init(configuration, motor_params, identity, g_boot.can_node_id,
                     g_controller_state.time, now_us)) {
        /* The arena is sized for the subscriptions: this is a build error */
        hal_fault_stop();
    }
    filter_node_id = g_node.node_id();
    node_set_filters_(filter_node_id);

    to_rpm = float(60.0 / M_PI) / float(motor_params.num_poles);
    last_setpoint_update = restart_time = 0u;
    restart_pending = false;
    start_time = g_controller_state.time;
    boot_confirmed = false;

    while (true) {
        /* The main loop runs continuously; a stall resets the chip */
        hal_watchdog_kick();

        current_time = g_controller_state.time;
        now_us = node_time_us_();

        /* Sample the ESC state for the node's status messages */
        const struct motor_state_t motor_state =
            const_cast<struct motor_state_t&>(g_motor_state);
        uint32_t fault_detail = hal_get_fault_detail();
        if (!fault_detail) {
            fault_detail = g_controller_state.fault_detail;
        }
        esc.mode = g_controller_state.mode;
        esc.fault = g_controller_state.fault;
        esc.fault_detail = (uint16_t)fault_detail;
        esc.i_dq_a[0] = motor_state.i_dq_a[0];
        esc.i_dq_a[1] = motor_state.i_dq_a[1];
        esc.v_dq_v[0] = motor_state.v_dq_v[0];
        esc.v_dq_v[1] = motor_state.v_dq_v[1];
        esc.current_setpoint_a = g_controller_state.current_setpoint;
        esc.angle_rad = motor_state.angle_rad;
        esc.angular_velocity_rad_per_s = motor_state.angular_velocity_rad_per_s;
        esc.enumeration_velocity_rad_per_s = g_enumeration_velocity_rad_per_s;
        esc.vbus_v = g_vbus_v;
        esc.temperature_degc = hal_get_temperature_degc();
        g_node.update(esc, now_us);

        /* The service filter follows the node ID once allocation gives one */
        if (g_node.node_id() != filter_node_id) {
            filter_node_id = g_node.node_id();
            node_set_filters_(filter_node_id);
        }

        /* Received frames: messages (FIFO 0), then requests (FIFO 1) */
        for (uint8_t fifo = 0u; fifo < 2u; fifo++) {
            while (can_rx(fifo, &filter_id, &message_id, &length, message)) {
                g_node.receive(message_id, message, length, now_us);
            }
        }

        /*
        Frames to send, in queue order: the mailboxes are sent in the order
        they were filled (TXFP), so a multi-frame transfer stays in order.
        */
        int mailbox;
        const dc_frame_t* frame;
        while ((mailbox = can_free_mailbox()) >= 0 &&
               (frame = g_node.peek(now_us)) != NULL) {
            can_tx((uint8_t)mailbox, frame->id, frame->len, frame->data);
            g_node.pop();
        }

        /* Throttle and beep commands */
        throttle.received = g_node.take_throttle(throttle.raw);
        if (!throttle.received) {
            throttle.raw = 0;
        }
        if (g_node.take_beep(beep_frequency_hz, beep_duration_s)) {
            g_audio_state.off_time =
                uint32_t(beep_duration_s * (1.0f / hal_control_t_s));
            g_audio_state.angular_velocity_rad_per_u =
                float(2.0 * M_PI) * hal_control_t_s *
                std::max(100.0f, beep_frequency_hz);
            g_audio_state.volume_v = motor_params.accel_voltage_v;
        }
        g_enumeration_active = g_node.enumeration_active();

        /*
        Update the controller mode and setpoint, unless the motor is currently
        stopping or enumeration is active. A zero command or a timeout spins
        the motor down.
        */
        decision = command_decide(
            g_controller_state.mode, g_controller_state.fault,
            g_enumeration_active, throttle, g_vbus_v, motor_params,
            current_time, last_setpoint_update);
        if (decision.refresh) {
            last_setpoint_update = current_time;
        }
        if (decision.action == COMMAND_RUN) {
            g_controller_state.voltage_setpoint = decision.voltage_setpoint_v;
            g_controller_state.mode = CONTROLLER_VOLTAGE;
        } else if (decision.action == COMMAND_STOP) {
            g_controller_state.mode = CONTROLLER_STOPPING;
            g_controller_state.voltage_setpoint = 0.0f;
        }

        /*
        Update the Kv parameter with the latest estimate of phi -- we don't
        really need to do this in the main loop, but it can't hurt.
        */
        if (g_phi_v_s_per_rad > 0.0f &&
                g_controller_state.mode == CONTROLLER_VOLTAGE) {
            value = to_rpm / g_phi_v_s_per_rad;
            configuration.set_param_value_by_index(PARAM_MOTOR_KV, value);
        }

        /* The application runs: the bootloader stops counting failed boots */
        if (!boot_confirmed &&
                current_time - start_time >= NODE_CONFIRM_BOOT_MS) {
            boot_confirm();
            boot_confirmed = true;
        }

        /*
        RestartNode and BeginFirmwareUpdate: once stopped and the response is
        out (or it could not be sent in time), stop the bridge and reset; for
        an update, the bootloader fetches the image from the server at once.
        */
        const enum node_restart_t restart = g_node.restart_request();
        if (restart != NODE_RESTART_NONE &&
                g_controller_state.mode == CONTROLLER_STOPPED) {
            if (!restart_pending) {
                restart_pending = true;
                restart_time = current_time;
            }
            if ((g_node.tx_empty() && can_tx_idle()) ||
                    current_time - restart_time >= NODE_RESTART_TIMEOUT_MS) {
                g_controller_state.fault = true;
                if (restart == NODE_RESTART_FIRMWARE_UPDATE) {
                    boot_request_update(g_node.node_id(), g_boot.can_bitrate,
                                        g_node.update_server(),
                                        g_node.update_path());
                }
                hal_restart();
            }
        }
    }
}


int main(void) {
    struct control_params_t control_params;
    struct motor_params_t motor_params;
    float temp;

    /* First, before anything can overwrite it: what the bootloader found */
    boot_read_handoff(g_boot);

    hal_reset(g_boot.can_bitrate);
    hal_set_low_frequency_callback(systick_cb);

    /* From here on a stalled main loop or a fault resets the chip */
    hal_watchdog_start();

    /* Read parameters from flash */
    Configuration configuration;
    configuration.read_motor_params(motor_params);
    configuration.read_control_params(control_params);

    /* Set phase reverse if required */
    if (configuration.get_param_value_by_index(PARAM_CONTROL_DIRECTION) == 1.0f) {
        hal_set_pwm_reverse(true);
    }

    /* Estimate motor parameters */
    hal_set_pwm_state(HAL_PWM_STATE_RUNNING);

    g_controller_state.mode = CONTROLLER_IDENTIFYING;
    g_parameter_estimator.start_estimation(hal_control_t_s);

    hal_set_high_frequency_callback(identification_cb);
    while (g_controller_state.mode == CONTROLLER_IDENTIFYING) {
        hal_watchdog_kick();
    }
    hal_set_high_frequency_callback(NULL);

    /* Copy measured Rs and Ls */
    if (!g_controller_state.fault) {
        motor_params.rs_r = g_measured_rs_r;
        motor_params.ls_h = g_measured_ls_h;

        /*
        This is not strictly necessary as the values are never written to
        flash, but it does enable the measurements to be read via the
        parameter interfaces.
        */
        configuration.set_param_value_by_index(PARAM_MOTOR_RS,
                                               motor_params.rs_r);
        configuration.set_param_value_by_index(PARAM_MOTOR_LS,
                                               motor_params.ls_h);

        /* R/L * t must be < 5.0; R must be < 10.0 */
        if (motor_params.rs_r / motor_params.ls_h * hal_control_t_s >= 5.0f ||
                motor_params.rs_r > 20.0f) {
            g_controller_state.fault = true;
        }
    }

    /* Initialize the system with the motor parameters */
    ((volatile StateEstimator*)&g_estimator)->set_control_params(
        control_params.bandwidth_hz, hal_control_t_s);
    ((volatile StateEstimator*)&g_estimator)->set_motor_params(
        motor_params.rs_r, motor_params.ls_h, motor_params.phi_v_s_per_rad,
        hal_control_t_s);
    ((volatile StateEstimator*)&g_estimator)->reset_state();

    ((volatile DQCurrentController*)&g_current_controller)->set_params(
        motor_params, control_params, hal_control_t_s);

    /* Set up the control parameters */
    *((volatile float*)&g_controller_constants.accel_current_a) =
        motor_params.accel_voltage_v / motor_params.rs_r;
    *((volatile float*)&g_controller_constants.max_current_a) =
        motor_params.max_current_a;
    *((volatile float*)&g_controller_constants.max_voltage_v) =
        motor_params.max_voltage_v;
    *((volatile float*)&g_controller_constants.braking_current_a) =
        motor_params.max_current_a * control_params.braking_frac;
    *((volatile float*)&g_controller_constants.effective_inv_r) =
        control_params.gain / motor_params.rs_r;
    *((volatile float*)&g_controller_constants.vbus_trip_v) =
        g_protection_limits.vbus_trip_v;
    g_regen_start_v = protection_regen_start_v(g_vbus_v, g_protection_limits);

    temp = 1.0f / (float(2.0 * M_PI) * control_params.bandwidth_hz);
    *((volatile float*)&g_controller_constants.control_lpf_coeff) =
        hal_control_t_s / (hal_control_t_s + temp);

    /* Clear audio state */
    g_audio_state.off_time = 0;
    g_audio_state.phase_rad = 0.0f;
    g_audio_state.angular_velocity_rad_per_u = 0.0f;
    g_audio_state.volume_v = 0.0f;

    /*
    After starting the ISR tasks we are no longer able to access g_estimator,
    g_current_controller and g_speed_controller, since they're updated from
    the ISRs and not declared volatile.
    */
    hal_set_high_frequency_callback(control_cb);

    node_run(configuration, motor_params);
}
