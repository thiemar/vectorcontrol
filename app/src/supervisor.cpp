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

#include <algorithm>
#include <cmath>
#include <cstring>
#include "supervisor.h"


/* Enumeration: the rotor's speed low-passed with a 2.5 s time constant */
#define SUPERVISOR_ENUMERATION_LPF_PER_MS 0.0004f


void Supervisor::init(Configuration& configuration, MotorControl& core,
                      const struct control_limits_t& limits,
                      const struct protection_limits_t& protection,
                      uint32_t now_ms) {
    configuration_ = &configuration;
    core_ = &core;
    limits_ = limits;
    protection_ = protection;

    throttle_.reset();
    std::memset(&cmd_, 0, sizeof(cmd_));
    cmd_.current_scale = 1.0f;
    std::memset(&tel_, 0, sizeof(tel_));
    std::memset(&esc_, 0, sizeof(esc_));
    tel_sequence_ = 0u;          /* none published yet */
    tel_fresh_ms_ = now_ms;
    tel_timer_restart_ = true;   /* the core starts after init */

    params_revision_ = 0u;
    identify_count_ = 0u;
    was_armed_ = phi_valid_ = false;
    phi_v_s_per_rad_ = 0.0f;
    phi_locked_steps_ = 0u;
    /* Until the first resting bus voltage is seen */
    regen_start_v_ = protection.vbus_regen_max_v;
    cmd_.regen_start_v = regen_start_v_;
    cmd_.regen_slope_per_v = protection_regen_slope_per_v(regen_start_v_);
    last_tick_ms_ = now_ms;
    auto_save_ = flash_waiting_ = false;
    flash_wait_start_ms_ = park_serial_ = 0u;
    gate_fault_ = 0u;
    gate_fault_ms_ = last_clear_ms_ = now_ms;
    overridden_ = flight_faults_seen_ = 0u;
    run_last_ = false;

    update_params_();
    cmd_.serial = 1u;
    core.set_command(cmd_);
}


/*
A new telemetry, if the core has published one: copied, or tried again on
the rare copy a publish lands in. True if tel_ changed.
*/
bool Supervisor::read_telemetry_(void) {
    const uint32_t seq = core_->telemetry_sequence();
    if (seq == tel_sequence_) {
        return false;
    }
    struct control_telemetry_t t;
    for (uint32_t k = 0u; k < 3u; k++) {
        if (core_->read_telemetry(t)) {
            tel_ = t;
            tel_sequence_ = seq;
            return true;
        }
    }
    return false;
}


/* New motor and control parameters for the core, taken at its next arm */
void Supervisor::update_params_(void) {
    const uint32_t revision = configuration_->revision();
    if (revision != params_revision_) {
        struct control_params_t params;
        configuration_->read_control_params(params);
        core_->set_params(params, revision);
        params_revision_ = revision;
    }
}


/* What the core measured: R and L from an identification, phi from running */
void Supervisor::take_measurements_(void) {
    if (tel_.identify_count != identify_count_) {
        identify_count_ = tel_.identify_count;
        /*
        The identifier checks its results against the parameter ranges, so
        these are accepted; mot_ident is cleared only if both were.
        */
        if (configuration_->set_param_value_by_index(
                    PARAM_MOTOR_RS, tel_.identified_rs_r) &&
                configuration_->set_param_value_by_index(
                    PARAM_MOTOR_LS, tel_.identified_ls_h)) {
            configuration_->set_param_value_by_index(PARAM_MOTOR_IDENTIFY,
                                                     0.0f);
            auto_save_ = true;
        }
    }

    if (tel_.state == CONTROL_RUN && tel_.locked) {
        /* The observer resets its phi once the motor is disarmed: keep it now */
        phi_v_s_per_rad_ = tel_.phi_v_s_per_rad;
        phi_locked_steps_ = tel_.phi_locked_steps;
        phi_valid_ = true;
    }
    if (was_armed_ && !tel_.armed) {
        if (phi_valid_ && float(phi_locked_steps_) * limits_.t_s >=
                SUPERVISOR_KV_LEARN_S && phi_v_s_per_rad_ > 0.0f) {
            /* Kv in mechanical RPM per volt: 60 / (pi num_poles phi) */
            const float poles = configuration_->get_param_value_by_index(
                PARAM_MOTOR_NUM_POLES);
            const float kv = float(60.0 / M_PI) / (poles * phi_v_s_per_rad_);
            /* Out of range: the parameter keeps its value */
            (void)configuration_->set_param_value_by_index(PARAM_MOTOR_KV, kv);
        }
        phi_valid_ = false;
    }
    was_armed_ = tel_.armed;
}


struct supervisor_output_t Supervisor::update(
        const struct supervisor_input_t& in) {
    struct supervisor_output_t out;
    std::memset(&out, 0, sizeof(out));

    /*
    The core's telemetry; none for too long, outside a flash write (which
    stalls the core and the main loop alike), and the interrupt has stopped
    */
    if (tel_timer_restart_) {
        tel_timer_restart_ = false;
        tel_fresh_ms_ = in.now_ms;
    }
    if (read_telemetry_()) {
        tel_fresh_ms_ = in.now_ms;
        take_measurements_();
    } else if (in.now_ms - tel_fresh_ms_ > SUPERVISOR_TELEMETRY_TIMEOUT_MS) {
        out.control_stalled = true;
    }
    update_params_();

    /* Throttle; enumeration ignores it (the rotor is turned by hand) */
    if (in.throttle_received) {
        throttle_.receive(in.throttle_raw, in.now_ms);
    }
    throttle_.update(in.now_ms);
    cmd_.run = throttle_.run() && !in.enumeration_active;
    cmd_.throttle = cmd_.run ? throttle_.throttle() : 0.0f;
    cmd_.track = in.enumeration_active;

    if (in.beep_received) {
        cmd_.beep_count++;
        cmd_.beep_frequency_hz = in.beep_frequency_hz;
        cmd_.beep_duration_s = in.beep_duration_s;
    }

    /*
    Derating, but not in flight with the override. A new arm starts the
    record of the limits the override ignored.
    */
    const bool flying = tel_.in_flight;
    if (cmd_.run && !run_last_) {
        overridden_ = 0u;
    }
    run_last_ = cmd_.run;
    const float derate = protection_temperature_scale(in.temperature_degc,
                                                      protection_);
    cmd_.current_scale = flying ? 1.0f : derate;
    if (flying) {
        const uint32_t faults = tel_.flight_fault >> 16u;
        if (faults != flight_faults_seen_ && faults != 0u) {
            overridden_ = tel_.flight_fault & 0xFFFFu;
        }
        if (in.gate.fault) {
            overridden_ = in.gate.fault;
        } else if (tel_.vbus_v > limits_.vbus_trip_v) {
            overridden_ = CONTROL_FAULT_VBUS_OVERVOLTAGE;
        } else if (derate < 1.0f) {
            overridden_ = SUPERVISOR_OVERRIDE_TEMPERATURE;
        }
    }
    flight_faults_seen_ = tel_.flight_fault >> 16u;
    if (!tel_.armed && !cmd_.run && tel_.vbus_v > limits_.vbus_min_v) {
        const float start = protection_regen_start_v(tel_.vbus_v, protection_);
        if (start != regen_start_v_) {
            regen_start_v_ = start;
            cmd_.regen_start_v = start;
            cmd_.regen_slope_per_v = protection_regen_slope_per_v(start);
        }
    }

    /*
    Gate driver faults latch; warnings are only reported. In flight the core
    shuts the bridge down only until the fault is cleared, which is asked
    for once it has (then at most every SUPERVISOR_GATE_CLEAR_MS).
    */
    if (in.gate.fault) {
        if (!gate_fault_) {
            gate_fault_ = in.gate.fault;
            gate_fault_ms_ = in.now_ms;
        }
    } else if (gate_fault_ && (!cmd_.run || flying)) {
        gate_fault_ = 0u;
    }
    const bool may_clear = flying ? tel_.state == CONTROL_FAULT :
        !cmd_.run && in.now_ms - gate_fault_ms_ >= SUPERVISOR_GATE_CLEAR_MS;
    if (gate_fault_ && may_clear &&
            in.now_ms - last_clear_ms_ >= SUPERVISOR_GATE_CLEAR_MS) {
        out.clear_gate_faults = true;
        last_clear_ms_ = in.now_ms;
    }
    cmd_.external_fault = gate_fault_;

    /*
    Flash writes: disarmed, with the bridge off (a board that cannot coast
    is parked once its rotor is at rest), in a telemetry from after the core
    took the command that asked it to park. The park holds through the
    update that orders the write, so the core cannot switch the bridge on
    again before the main loop has written.
    */
    const bool want_flash = in.flash_request != SUPERVISOR_FLASH_NONE ||
                            auto_save_;
    if (!want_flash) {
        flash_waiting_ = false;
        cmd_.park = false;
    } else if (tel_.armed || cmd_.run) {
        /* Running: refuse the node's request; a save of measurements waits */
        if (in.flash_request != SUPERVISOR_FLASH_NONE) {
            out.flash_reply = SUPERVISOR_REPLY_REFUSED;
        }
        flash_waiting_ = false;
        cmd_.park = false;
    } else {
        if (!flash_waiting_) {
            flash_waiting_ = true;
            flash_wait_start_ms_ = in.now_ms;
            park_serial_ = cmd_.serial + 1u;     /* the command below */
        }
        cmd_.park = true;
        const bool safe = int32_t(tel_.command_serial - park_serial_) >= 0 &&
                          !tel_.bridge_on &&
                          (tel_.state == CONTROL_OFF ||
                           tel_.state == CONTROL_FAULT);
        if (safe) {
            out.erase_params = in.flash_request == SUPERVISOR_FLASH_ERASE;
            out.write_params = true;
            if (in.flash_request != SUPERVISOR_FLASH_NONE) {
                out.flash_reply = SUPERVISOR_REPLY_OK;
            }
            auto_save_ = false;
            flash_waiting_ = false;
            tel_timer_restart_ = true;
        } else if (in.flash_request != SUPERVISOR_FLASH_NONE &&
                   in.now_ms - flash_wait_start_ms_ >
                       SUPERVISOR_PARK_TIMEOUT_MS) {
            /* A turning rotor on a board that cannot coast: not now */
            out.flash_reply = SUPERVISOR_REPLY_REFUSED;
            flash_waiting_ = false;
            cmd_.park = auto_save_;
        }
    }

    cmd_.serial++;
    core_->set_command(cmd_);
    update_esc_state_(in);
    return out;
}


void Supervisor::update_esc_state_(const struct supervisor_input_t& in) {
    esc_.state = tel_.state;
    esc_.armed = tel_.armed || cmd_.run;
    esc_.fault = tel_.fault;
    esc_.overridden = overridden_;
    esc_.warning = in.gate.warning ? in.gate.warning :
                   cmd_.current_scale < 1.0f ? SUPERVISOR_WARNING_DERATED : 0u;
    esc_.i_dq_a[0] = tel_.i_dq_a[0];
    esc_.i_dq_a[1] = tel_.i_dq_a[1];
    esc_.v_dq_v[0] = tel_.v_dq_v[0];
    esc_.v_dq_v[1] = tel_.v_dq_v[1];
    esc_.current_setpoint_a = tel_.i_ref_a;
    /*
    The status messages give the speed in the throttle's frame, positive the
    way a positive throttle turns the motor (with the direction in use)
    */
    esc_.angle_rad = tel_.angle_rad;
    esc_.angular_velocity_rad_per_s = tel_.reverse ? -tel_.omega_rad_per_s :
                                                     tel_.omega_rad_per_s;
    esc_.power_w = tel_.power_w;
    esc_.vbus_v = tel_.vbus_v;
    esc_.temperature_degc = in.temperature_degc;

    /* Millisecond work: the enumeration speed */
    uint32_t ticks = in.now_ms - last_tick_ms_;
    last_tick_ms_ = in.now_ms;
    if (!in.enumeration_active) {
        esc_.enumeration_velocity_rad_per_s = 0.0f;
        return;
    }
    /*
    Against the direction parameter as it is now (the node flips it when the
    rotor is turned backwards), not the one the core last took
    */
    const float omega = configuration_->get_param_value_by_index(
        PARAM_CONTROL_DIRECTION) != 0.0f ? -tel_.omega_rad_per_s :
                                           tel_.omega_rad_per_s;
    ticks = std::min<uint32_t>(ticks, 100u);
    while (ticks--) {
        esc_.enumeration_velocity_rad_per_s +=
            (omega - esc_.enumeration_velocity_rad_per_s) *
            SUPERVISOR_ENUMERATION_LPF_PER_MS;
    }
}
