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
#include <cstddef>
#include <cstring>
#include "motor_control.h"
#include "protection.h"


/* Observer and current loop bandwidths relative to ctl_bw */
#define CONTROL_CURRENT_BW_RATIO 10.0f
#define CONTROL_OBSERVER_BW_RATIO 3.0f
#define CONTROL_OBSERVER_DAMPING 0.8f
#define CONTROL_PHI_TIME_S 0.02f
/* The angle error's normaliser: at least this fraction of mot_v_max */
#define CONTROL_EMF_FLOOR_FRAC 0.05f
#define CONTROL_EMF_FLOOR_MIN_V 0.25f


static inline float clampf_(float x, float lo, float hi) {
    return std::min(hi, std::max(lo, x));
}


static inline float signf_(float x) {
    return x >= 0.0f ? 1.0f : -1.0f;
}


void MotorControl::derive(const struct control_params_t& p, float rs_r,
                          float ls_h, const struct control_limits_t& limits,
                          struct control_config_t& out) {
    const float t = limits.t_s;
    const float rc = 1.0f / (float(2.0 * M_PI) * p.bandwidth_hz);
    const float w_c = float(2.0 * M_PI) * CONTROL_CURRENT_BW_RATIO *
                      p.bandwidth_hz;
    const float w_o = float(2.0 * M_PI) * CONTROL_OBSERVER_BW_RATIO *
                      p.bandwidth_hz;

    out.rs_r = rs_r;
    out.ls_h = ls_h;
    /*
    Kv is mechanical RPM per volt; phi is volt-seconds per electrical radian:
    phi = 60 / (2 pi Kv pole_pairs).
    */
    out.phi0_v_s_per_rad = float(60.0 / M_PI) /
                           (float(p.num_poles) * p.kv_rpm_per_v);
    out.accel_current_a = p.accel_voltage_v / rs_r;
    out.max_current_a = p.max_current_a;
    out.braking_current_a = p.max_current_a * p.braking_frac;
    out.max_voltage_v = p.max_voltage_v;
    out.accel_voltage_v = p.accel_voltage_v;
    out.inv_r_gain = p.gain / rs_r;
    out.outer_lpf = t / (t + rc);

    out.current.kp = ls_h * w_c;
    out.current.ki = t * rs_r / ls_h;
    out.current.ls_h = ls_h;
    out.current.max_voltage_v = p.max_voltage_v;
    out.current.modulation = limits.max_modulation;
    out.current.error_limit_a = out.accel_current_a;

    out.observer.t_s = t;
    out.observer.rs_r = rs_r;
    out.observer.ls_h = ls_h;
    out.observer.lpf = t / (t + 0.1f * rc);
    out.observer.pll_kp = 2.0f * CONTROL_OBSERVER_DAMPING * w_o * t;
    out.observer.pll_ki = w_o * w_o * t;
    out.observer.phi_k = t / CONTROL_PHI_TIME_S;
    out.observer.phi_min = 0.25f * out.phi0_v_s_per_rad;
    out.observer.phi_max = 4.0f * out.phi0_v_s_per_rad;
    out.observer.emf_floor_v = std::max(CONTROL_EMF_FLOOR_MIN_V,
                                        CONTROL_EMF_FLOOR_FRAC *
                                        p.max_voltage_v);
    out.observer.force_rad_per_s = CONTROL_FORCE_RAD_PER_S;
    out.observer.omega_max_rad_per_s = 0.5f / t;
}


void MotorControl::init(const struct control_limits_t& limits) {
    limits_ = limits;
    identifier_.configure(limits.t_s, limits.pwm_period_s, limits.identify);

    std::memset(&cmd_, 0, sizeof(cmd_));
    cmd_.current_scale = 1.0f;
    braking_scale_ = 1.0f;
    std::memset(&params_, 0, sizeof(params_));
    std::memset(&config_, 0, sizeof(config_));
    params_revision_ = 0u;
    params_sequence_ = 0u;       /* nothing written yet */
    have_params_ = false;

    fault_ = 0u;
    steps_ = 0u;
    probe_holdoff_ = 0u;
    direction_ = 0;
    locked_ = false;
    stationary_ = false;
    identified_ = false;
    i_ref_a_ = 0.0f;
    vbus_v_ = 0.0f;
    lead_s_ = 1.5f * limits.t_s - 0.5f * limits.pwm_period_s;
    v_weight_ = 0.5f * limits.pwm_period_s / limits.t_s;
    observe_pending_ = false;
    v_last_[0] = v_last_[1] = v_prev_[0] = v_prev_[1] = 0.0f;
    i_out_[0] = i_out_[1] = 0.0f;
    probe_count_ = probe_tries_ = 0u;
    probe_length_ = CONTROL_PROBE_STEPS;
    beep_count_seen_ = 0u;
    audio_steps_ = 0u;
    audio_phase_ = audio_step_rad_ = audio_v_ = 0.0f;
    unlocked_steps_ = phi_locked_steps_ = 0u;
    identify_count_ = 0u;
    identified_rs_r_ = identified_ls_h_ = 0.0f;
    purpose_ = PURPOSE_RUN;
    enter_(CONTROL_OFF);

    std::memset(sums_, 0, sizeof(sums_));
    sums_bank_ = 0u;
    tel_step_ = 0u;
    tel_period_ = std::max<uint32_t>(uint32_t(CONTROL_TELEMETRY_S / limits.t_s + 0.5f),
                           CONTROL_TELEMETRY_WORDS);
    tel_inv_count_ = 0.0f;
    tel_state_ = state_;
    tel_fault_ = fault_;
}


void MotorControl::set_params(const struct control_params_t& params,
                              uint32_t revision) {
    struct params_message_t message;
    message.params = params;
    message.revision = revision;
    params_in_.write(message);
}


/*
The latest parameters. False if there are none yet, or the main loop was part
way through a write.
*/
bool MotorControl::take_params_(void) {
    struct params_message_t message;
    if (params_in_.sequence() == 0u || !params_in_.try_read(message)) {
        return false;
    }
    /*
    R and L come from the parameters: the supervisor writes a measurement
    into them (and clears mot_ident). Until it has, an arm measures again.
    */
    params_ = message.params;
    params_revision_ = message.revision;
    params_sequence_ = params_in_.sequence();
    have_params_ = true;
    identified_ = false;
    derive(params_, params_.rs_r, params_.ls_h, limits_, config_);
    observer_.configure(config_.observer);
    current_.configure(config_.current);
    return true;
}


void MotorControl::enter_(enum control_state_t state) {
    state_ = state;
    state_steps_ = 0u;
    if (state == CONTROL_RUN || state == CONTROL_STOP) {
        unlocked_steps_ = 0u;
    }
}


void MotorControl::enter_fault_(uint32_t code) {
    fault_ = code;
    i_ref_a_ = 0.0f;
    locked_ = false;
    direction_ = 0;
    audio_steps_ = 0u;
    observer_.reset(0.0f, 0.0f, config_.phi0_v_s_per_rad);
    current_.reset();
    enter_(CONTROL_FAULT);
}


void MotorControl::begin_probe_(enum purpose_t purpose) {
    purpose_ = purpose;
    probe_count_ = 0u;
    probe_length_ = CONTROL_PROBE_STEPS;
    probe_holdoff_ = uint32_t(0.05f / limits_.t_s);
    enter_(CONTROL_PROBE);
}


void MotorControl::begin_run_(void) {
    const float throttle = cmd_.throttle;
    const float omega = observer_.omega();

    locked_ = std::abs(omega * observer_.phi()) > CONTROL_LOCK_EMF_V;
    if (locked_) {
        /* Turning: carry on that way (braking first if the throttle is the other way) */
        direction_ = int8_t(signf_(omega));
    } else {
        /* A forced start, from rest if the rotor drifts the other way */
        direction_ = int8_t(throttle < 0.0f ? -1 : 1);
        if (float(direction_) * omega < 0.0f) {
            observer_.reset(observer_.theta(), 0.0f, observer_.phi());
        }
    }
    i_ref_a_ = 0.0f;
    phi_locked_steps_ = 0u;
    enter_(CONTROL_RUN);
}


void MotorControl::audio_update_(void) {
    if (cmd_.beep_count != beep_count_seen_) {
        beep_count_seen_ = cmd_.beep_count;
        audio_steps_ = uint32_t(clampf_(cmd_.beep_duration_s, 0.0f, 10.0f) /
                                limits_.t_s);
        audio_step_rad_ = float(2.0 * M_PI) * limits_.t_s *
                          clampf_(cmd_.beep_frequency_hz, 100.0f,
                                  0.25f / limits_.t_s);
        audio_phase_ = 0.0f;
        audio_v_ = config_.accel_voltage_v;
    }
}


float MotorControl::audio_step_(void) {
    if (!audio_steps_) {
        return 0.0f;
    }
    audio_steps_--;
    audio_phase_ += audio_step_rad_;
    if (audio_phase_ > float(M_PI)) {
        audio_phase_ -= float(2.0 * M_PI);
    }
    return audio_phase_ < 0.0f ? -audio_v_ : audio_v_;
}


void MotorControl::step(const struct drive_sample_t& in,
                        struct drive_output_t& out) {
    const float mirror = params_.reverse ? -1.0f : 1.0f;
    const float i_ab[2] = {in.i_ab_a[0], mirror * in.i_ab_a[1]};
    const float vbus = in.vbus_v;
    const float w = v_weight_;
    float v_mean[2], v_out[2] = {0.0f, 0.0f}, i_out[2] = {0.0f, 0.0f};
    enum drive_bridge_t bridge = DRIVE_BRIDGE_ON;

    steps_++;
    state_steps_++;
    if (probe_holdoff_) {
        probe_holdoff_--;
    }

    /* What the bridge applied since the last sample (core frame) */
    v_mean[0] = v_prev_[0] + (v_last_[0] - v_prev_[0]) * w;
    v_mean[1] = v_prev_[1] + (v_last_[1] - v_prev_[1]) * w;

    if (state_ != CONTROL_FAULT) {
        uint32_t code = in.fault;
        if (!code && vbus > limits_.vbus_trip_v) {
            code = CONTROL_FAULT_VBUS_OVERVOLTAGE;
        }
        if (!code) {
            code = cmd_.external_fault;
        }
        if (code) {
            enter_fault_(code);
        }
    }

    if (state_ == CONTROL_OFF ||
            (state_ == CONTROL_TRACK && purpose_ != PURPOSE_RUN)) {
        disarmed_step_(vbus);
    }

    switch (state_) {
        case CONTROL_OFF:
            bridge = DRIVE_BRIDGE_OFF;
            stationary_ = false;
            break;

        case CONTROL_TRACK: {
            const float audio_v = audio_step_();
            foc_output_(i_ab, vbus, 0.0f, audio_v, v_out, i_out);
            /* phi too: at zero current it is the cleanest measurement */
            observe_(i_ab, v_mean, 0, false, locked_);
            break;
        }

        case CONTROL_PROBE:
            /* The zero vector: every phase at the same duty */
            i_out[0] = i_ab[0];
            i_out[1] = i_ab[1];
            probe_step_(i_ab, in.bridge_ready);
            if (state_ == CONTROL_FAULT) {
                bridge = DRIVE_BRIDGE_SHUTDOWN;
            } else if (state_ == CONTROL_OFF) {
                bridge = DRIVE_BRIDGE_OFF;
            }
            break;

        case CONTROL_IDENTIFY:
            stationary_ = true;
            identifier_.update(i_ab, v_out, i_out);
            if (identifier_.failed()) {
                enter_fault_(CONTROL_FAULT_IDENTIFY);
                bridge = DRIVE_BRIDGE_SHUTDOWN;
                v_out[0] = v_out[1] = 0.0f;
            } else if (identifier_.done()) {
                identified_ = true;
                identified_rs_r_ = identifier_.rs_r();
                identified_ls_h_ = identifier_.ls_h();
                identify_count_++;
                derive(params_, identified_rs_r_, identified_ls_h_, limits_,
                       config_);
                observer_.configure(config_.observer);
                current_.configure(config_.current);
                observer_.reset(0.0f, 0.0f, config_.phi0_v_s_per_rad);
                current_.reset();
                if (purpose_ == PURPOSE_RUN) {
                    begin_run_();
                } else {
                    enter_(CONTROL_TRACK);
                }
            }
            break;

        case CONTROL_RUN: {
            /* The current finish chose at the last step (outer loop) */
            stationary_ = false;
            const float audio_v = audio_step_();
            foc_output_(i_ab, vbus, i_ref_a_, audio_v, v_out, i_out);
            observe_(i_ab, v_mean, direction_, !locked_, locked_);
            break;
        }

        case CONTROL_STOP: {
            if (cmd_.run) {
                /* Throttle back before the motor stopped: carry on */
                begin_run_();
                foc_output_(i_ab, vbus, 0.0f, 0.0f, v_out, i_out);
                observe_(i_ab, v_mean, direction_, !locked_, locked_);
                break;
            }
            /*
            Brake gently, within the braking limit and its derating, until
            the back-EMF is low or the observer loses the rotor.
            */
            const float omega = observer_.omega();
            const float limit = config_.braking_current_a *
                                cmd_.current_scale * braking_scale_;
            const float i_ref = -signf_(omega) *
                std::min(limit, std::max(0.125f * config_.accel_current_a,
                                         0.5f));
            i_ref_a_ = i_ref;
            foc_output_(i_ab, vbus, i_ref, 0.0f, v_out, i_out);
            observe_(i_ab, v_mean, direction_, false, false);
            break;
        }

        case CONTROL_BEEP: {
            /* Open loop on the d axis at angle zero, rotor at rest */
            v_out[0] = audio_step_();
            v_out[1] = 0.0f;
            if (!audio_steps_ || cmd_.run) {
                v_out[0] = 0.0f;
                enter_(CONTROL_OFF);
                bridge = DRIVE_BRIDGE_OFF;
            }
            break;
        }

        case CONTROL_FAULT:
        default:
            bridge = DRIVE_BRIDGE_SHUTDOWN;
            if (float(state_steps_) * limits_.t_s >= CONTROL_FAULT_HOLD_S &&
                    !cmd_.run && !cmd_.external_fault && !in.fault &&
                    vbus < 0.95f * limits_.vbus_trip_v) {
                fault_ = 0u;
                probe_holdoff_ = 0u;
                enter_(CONTROL_OFF);
                bridge = DRIVE_BRIDGE_OFF;
            }
            break;
    }

    v_prev_[0] = v_last_[0];
    v_prev_[1] = v_last_[1];
    if (bridge == DRIVE_BRIDGE_ON) {
        v_last_[0] = v_out[0];
        v_last_[1] = v_out[1];
    } else {
        v_last_[0] = v_last_[1] = 0.0f;
        v_out[0] = v_out[1] = 0.0f;
        i_out[0] = i_out[1] = 0.0f;
    }

    out.v_ab_v[0] = v_out[0];
    out.v_ab_v[1] = mirror * v_out[1];
    out.i_ab_a[0] = i_out[0];
    out.i_ab_a[1] = mirror * i_out[1];
    out.bridge = bridge;
    vbus_v_ = vbus;
}


/*
The rest of a step, once the drive has written its output: none of this
changes it. RUN: the lock from this step's observer update, the stall check
(a stall switches the bridge off from the next step), and the outer loop's
current for the next step, from the same observer state the next step
would have read it from.
*/
void MotorControl::finish(void) {
    /*
    The supervisor's command for the next step; keep the last one if it is
    part way through
    */
    (void)command_.try_read(cmd_);
    braking_scale_ = protection_braking_scale_at(
        vbus_v_, cmd_.regen_start_v, cmd_.regen_slope_per_v);
    audio_update_();

    const bool observed = observe_pending_;
    if (observe_pending_) {
        observe_pending_ = false;
        observer_.update(observe_i_ab_, observe_v_ab_, observe_direction_,
                         observe_forced_, observe_phi_);
    }

    switch (state_) {
        case CONTROL_TRACK:
            update_lock_();
            stationary_ = !locked_;
            if (purpose_ == PURPOSE_RUN &&
                    float(state_steps_) * limits_.t_s >= CONTROL_SETTLE_S) {
                /* Settled after a probe of a turning rotor */
                begin_run_();
            }
            break;

        case CONTROL_RUN:
            update_lock_();
            if (locked_) {
                phi_locked_steps_++;
                unlocked_steps_ = 0u;
            } else if (++unlocked_steps_ >
                       uint32_t(CONTROL_STALL_S / limits_.t_s)) {
                enter_fault_(CONTROL_FAULT_STALL);
                break;
            }
            if (!cmd_.run) {
                /* STOP sets its own braking current */
                enter_(CONTROL_STOP);
            } else {
                (void)run_reference_(vbus_v_);
            }
            break;

        case CONTROL_STOP:
            update_lock_();
            if (!locked_ || slow_() ||
                    float(state_steps_) * limits_.t_s >=
                        CONTROL_STOP_TIMEOUT_S) {
                /* The bridge goes off (or tracks) from the next step */
                i_ref_a_ = 0.0f;
                direction_ = 0;
                if (limits_.can_coast) {
                    enter_(CONTROL_OFF);
                } else {
                    purpose_ = PURPOSE_TRACK;
                    enter_(CONTROL_TRACK);
                }
            }
            break;

        default:
            break;
    }

    telemetry_step_(observed);
}


/*
OFF and TRACK: arm, or start tracking or a beep. On a board that cannot
coast, the disarmed state is TRACK (zero current), once R and L are known.
*/
void MotorControl::disarmed_step_(float vbus) {
    if (state_ == CONTROL_OFF) {
        /*
        With the bridge off nothing depends on the parameters: take a change
        now, so the disarmed behaviour (tracking where the board cannot
        coast, beeps) follows it too. An arm takes them again regardless.
        */
        if (params_in_.sequence() != params_sequence_) {
            (void)take_params_();
        }
        observer_.reset(0.0f, 0.0f, config_.phi0_v_s_per_rad);
        current_.reset();
        locked_ = false;
        direction_ = 0;
    }

    if (cmd_.run) {
        if (vbus < limits_.vbus_min_v || !take_params_()) {
            return;
        }
        if (state_ == CONTROL_OFF) {
            if (!probe_holdoff_) {
                begin_probe_(PURPOSE_RUN);
            }
        } else if (!trusted_()) {
            /* Identification asked for at this arm: the rotor must be at rest */
            if (locked_) {
                enter_fault_(CONTROL_FAULT_TURNING);
            } else {
                purpose_ = PURPOSE_RUN;
                identifier_.start();
                enter_(CONTROL_IDENTIFY);
            }
        } else {
            /* Tracking already: run from the observer's estimate */
            begin_run_();
        }
        return;
    }

    if (state_ == CONTROL_OFF) {
        if (!have_params_) {
            return;
        }
        const bool want_track = cmd_.track || !limits_.can_coast;
        if (vbus < limits_.vbus_min_v || probe_holdoff_ || cmd_.park) {
            return;
        }
        if (want_track && (trusted_() || cmd_.track)) {
            begin_probe_(PURPOSE_TRACK);
        } else if (audio_steps_) {
            begin_probe_(PURPOSE_BEEP);
        }
    } else if (state_ == CONTROL_TRACK) {
        purpose_ = PURPOSE_TRACK;
        if ((!cmd_.track && limits_.can_coast) ||
                (cmd_.park && !locked_)) {
            /* Parked once at rest: a turning rotor is tracked meanwhile */
            enter_(CONTROL_OFF);
        }
    }
}


/*
The zero vector for up to CONTROL_PROBE_STEPS periods. With the rotor
turning, the current grows as L di/dt = -e - R i, so each change in current
over a whole period with the bridge on gives the mean back-EMF vector over
it (the sample before the first whole period is a start point too). The
probe ends early once the current reaches probe_max_a.

The back-EMF over the first and second halves of the probe gives the
rotation, so the speed and direction; the speed and the vector give the
angle and phi. A slow rotor turns too little over CONTROL_PROBE_STEPS for
the direction to stand out of the noise (a wrong one puts the angle half a
turn out), so below CONTROL_PROBE_TURN_RAD between the halves the probe
carries on, to CONTROL_PROBE_MAX_STEPS: four times the rotation, and a
quarter of the noise in each half. With one change only (a fast rotor), the direction comes
from the current at the start point, which built up from zero after the
bridge was switched on, and the speed from the magnitude and phi0. Results
that do not hang together (noise, or phi far from what mot_kv says) are
tried again after the hold-off, and after CONTROL_PROBE_TRIES the rotor is
taken to be at rest.
*/
void MotorControl::probe_step_(const float i_ab[2], bool ready) {
    const float i_sq = i_ab[0] * i_ab[0] + i_ab[1] * i_ab[1];
    const float i_max_sq = limits_.probe_max_a * limits_.probe_max_a;

    if (!ready) {
        if (probe_count_ && i_sq > i_max_sq) {
            /*
            The start point is over the limit after part of a period: a
            whole one would be far too much.
            */
            enter_fault_(CONTROL_FAULT_PROBE);
            return;
        }
        probe_i_[0][0] = i_ab[0];
        probe_i_[0][1] = i_ab[1];
        probe_count_ = 1u;
        return;
    }

    const uint32_t n = probe_count_++;
    const bool limited = i_sq >= i_max_sq;
    probe_i_[n][0] = i_ab[0];
    probe_i_[n][1] = i_ab[1];
    if (n < probe_length_ && !limited) {
        return;
    }

    /* Done: n changes */
    const float t = limits_.t_s;
    const float still = limits_.probe_still_a;
    const float d_total[2] = {probe_i_[n][0] - probe_i_[0][0],
                              probe_i_[n][1] - probe_i_[0][1]};
    const float d_sq = d_total[0] * d_total[0] + d_total[1] * d_total[1];
    float e_a[2], e_b[2], omega, theta, phi, e_mag, centre;

    if (d_sq < still * still) {
        probe_done_(PROBE_STILL, 0.0f, 0.0f, 0.0f);
        return;
    }

    if (n >= 2u) {
        /* Halves of h changes each, ending at the last sample */
        const uint32_t h = n / 2u, k0 = n - 2u * h;
        probe_emf_(e_a, k0, k0 + h);
        probe_emf_(e_b, k0 + h, n);
        const float a_sq = e_a[0] * e_a[0] + e_a[1] * e_a[1];
        const float b_sq = e_b[0] * e_b[0] + e_b[1] * e_b[1];
        e_mag = __VSQRTF(b_sq);
        const float turn = fast_atan2(e_a[0] * e_b[1] - e_a[1] * e_b[0],
                                      e_a[0] * e_b[0] + e_a[1] * e_b[1]);
        if (!limited && n < CONTROL_PROBE_MAX_STEPS &&
                std::abs(turn) < CONTROL_PROBE_TURN_RAD) {
            probe_length_ = CONTROL_PROBE_MAX_STEPS;
            return;
        }
        omega = turn / (float(h) * t);
        phi = std::abs(omega) > 0.0f ? e_mag / std::abs(omega) : 0.0f;
        /* The two halves should agree in magnitude, and phi with mot_kv */
        if (!(a_sq < 2.25f * b_sq && b_sq < 2.25f * a_sq &&
              phi > config_.observer.phi_min &&
              phi < config_.observer.phi_max)) {
            /* Within a few times the noise threshold, that is at rest */
            probe_done_(d_sq < 16.0f * still * still ? PROBE_STILL :
                        PROBE_UNKNOWN, 0.0f, 0.0f, 0.0f);
            return;
        }
        centre = 0.5f * float(h) * t;
    } else if (!limits_.can_coast) {
        /*
        One change, on a board that cannot switch the bridge off: the start
        point's current did not build up from zero.
        */
        probe_done_(PROBE_UNKNOWN, 0.0f, 0.0f, 0.0f);
        return;
    } else {
        /*
        One change: the start point's current built up from zero over part
        of a period before it, so it is an earlier back-EMF direction.
        */
        probe_emf_(e_b, 0u, 1u);
        e_mag = __VSQRTF(e_b[0] * e_b[0] + e_b[1] * e_b[1]);
        const float cross = probe_i_[0][0] * d_total[1] -
                            probe_i_[0][1] * d_total[0];
        omega = (cross >= 0.0f ? 1.0f : -1.0f) * e_mag /
                config_.phi0_v_s_per_rad;
        phi = config_.phi0_v_s_per_rad;
        centre = 0.5f * t;
    }

    if (e_mag < CONTROL_STOP_EMF_V) {
        /* Slow enough for a forced start to take it */
        probe_done_(PROBE_STILL, 0.0f, 0.0f, 0.0f);
        return;
    }

    /*
    e = w phi (-sin theta, cos theta): the vector leads the rotor by 90
    degrees turning forwards, lags it turning backwards. e_b is the mean over
    the last half, centred `centre` before the last sample; the observer's
    next sample is T after it.
    */
    theta = fast_atan2(e_b[1], e_b[0]) - signf_(omega) * float(M_PI / 2.0) +
            omega * (centre + t);
    /* To (-pi, pi]: omega (centre + t) can be several turns */
    const float turns = theta * float(0.5 / M_PI);
    theta -= float(2.0 * M_PI) *
             float(int32_t(turns + (turns >= 0.0f ? 0.5f : -0.5f)));
    probe_done_(PROBE_TURNING, theta, omega, phi);
}


/* Mean back-EMF from probe sample j to sample k (j < k) */
void MotorControl::probe_emf_(float out_e[2], uint32_t j, uint32_t k) const {
    const float l_t = config_.ls_h / (float(k - j) * limits_.t_s);
    float r_mean[2] = {0.0f, 0.0f};
    for (uint32_t m = j; m <= k; m++) {
        const float w = (m == j || m == k) ? 0.5f : 1.0f;
        r_mean[0] += w * probe_i_[m][0];
        r_mean[1] += w * probe_i_[m][1];
    }
    const float r = config_.rs_r / float(k - j);
    out_e[0] = -l_t * (probe_i_[k][0] - probe_i_[j][0]) - r * r_mean[0];
    out_e[1] = -l_t * (probe_i_[k][1] - probe_i_[j][1]) - r * r_mean[1];
}


void MotorControl::probe_done_(enum probe_result_t result, float theta,
                               float omega, float phi) {
    if (result == PROBE_UNKNOWN && ++probe_tries_ >= CONTROL_PROBE_TRIES) {
        result = PROBE_STILL;
    }
    if (result == PROBE_UNKNOWN) {
        /* Again after the hold-off */
        enter_(CONTROL_OFF);
        return;
    }
    probe_tries_ = 0u;

    const bool moving = result == PROBE_TURNING;
    stationary_ = !moving;
    current_.reset();
    observer_.reset(theta, omega, moving ? phi : config_.phi0_v_s_per_rad);

    if (purpose_ == PURPOSE_BEEP) {
        if (!moving && audio_steps_) {
            enter_(CONTROL_BEEP);
        } else {
            enter_(CONTROL_OFF);
        }
        return;
    }

    if (!trusted_()) {
        if (moving) {
            if (purpose_ == PURPOSE_RUN) {
                enter_fault_(CONTROL_FAULT_TURNING);
            } else {
                enter_(CONTROL_OFF);
            }
            return;
        }
        identifier_.start();
        enter_(CONTROL_IDENTIFY);
        return;
    }

    if (moving) {
        /* Track it for CONTROL_SETTLE_S, then run if armed */
        enter_(CONTROL_TRACK);
    } else if (purpose_ == PURPOSE_RUN) {
        begin_run_();
    } else {
        enter_(CONTROL_TRACK);
    }
}


/*
Voltage-mode throttle: the current that would bring the applied q voltage to
the setpoint through gain / R, limited to the acceleration current around
the present setpoint, low-passed at ctl_bw, then limited to the motor
current or, when the current opposes the rotation, the braking current.
A throttle of the other sign brakes until the observer loses the rotor
near zero speed, then starts the other way (review issue 7).
*/
float MotorControl::run_reference_(float vbus) {
    const float throttle = cmd_.throttle;
    const float omega = observer_.omega();
    const float* v_dq = observer_.v_dq_filtered();
    float v_sp, target, band, limit, i_ref;

    if (throttle != 0.0f) {
        const int8_t want = int8_t(throttle < 0.0f ? -1 : 1);
        if (want != direction_ && (!locked_ || slow_())) {
            /*
            Braked to where the observer cannot see the rotor much longer:
            start the other way from the present angle.
            */
            direction_ = want;
            locked_ = false;
            observer_.reset(observer_.theta(), 0.0f, observer_.phi());
        }
    }

    v_sp = clampf_(throttle, -1.0f, 1.0f) *
           std::min(config_.max_voltage_v, vbus);
    if (throttle != 0.0f && std::abs(v_sp) < config_.accel_voltage_v) {
        v_sp = signf_(throttle) * config_.accel_voltage_v;
    }

    target = config_.inv_r_gain * (v_sp - v_dq[1]);
    band = config_.accel_current_a;
    if (std::abs(omega * observer_.phi()) > 1.0f) {
        /* Review issue 6: the magnitude, so braking is not capped */
        band += std::abs(i_ref_a_);
    }
    target = clampf_(target, -band, band);

    i_ref = i_ref_a_ + (target - i_ref_a_) * config_.outer_lpf;

    if (i_ref * omega < 0.0f) {
        limit = config_.braking_current_a * cmd_.current_scale *
                braking_scale_;
    } else {
        limit = config_.max_current_a * cmd_.current_scale;
    }
    i_ref = clampf_(i_ref, -limit, limit);
    i_ref_a_ = i_ref;
    return i_ref;
}


/* Back-EMF below CONTROL_STOP_EMF_V: too slow to brake or reverse on the observer */
bool MotorControl::slow_(void) const {
    return std::abs(observer_.omega() * observer_.phi()) < CONTROL_STOP_EMF_V;
}


/*
Locked: the back-EMF, in the direction of rotation (either while tracking),
is large enough for the observer to follow. The speed alone is no test: a
held rotor's estimate wanders at a few tens of rad/s.
*/
void MotorControl::update_lock_(void) {
    const float emf = observer_.omega() * observer_.phi();
    const float e = direction_ ? float(direction_) * emf : std::abs(emf);
    if (!locked_ && e > CONTROL_LOCK_EMF_V) {
        locked_ = true;
    } else if (locked_ && e < CONTROL_STOP_EMF_V) {
        locked_ = false;
    }
}


/*
The current loop and the output voltage, from the observer's angle and
speed at this sample (its prediction from the last update: the observer
itself updates after the output, in finish). The controller works in the
frame of this sample's angle; the output takes effect T - P/2 after the
sample, for T, so it is placed at the angle of the middle of that period.
The only difference from updating the observer first is that the output
leaves out this sample's angle correction, a small fraction of the angle
error.
*/
void MotorControl::foc_output_(const float i_ab[2], float vbus, float i_ref,
                               float audio_v, float out_v_ab[2],
                               float out_i_ab[2]) {
    float i_dq[2], v_dq[2], s, c;
    const float omega = observer_.omega();

    park_transform(i_dq, i_ab, observer_.sin_next(), observer_.cos_next());
    current_.update(v_dq, i_dq, 0.0f, i_ref, omega, observer_.phi(), vbus,
                    audio_v);

    /* |omega lead| is at most 0.75 rad (observer_config_t.omega_max) */
    float theta = observer_.theta() + omega * lead_s_;
    if (theta > float(M_PI)) {
        theta -= float(2.0 * M_PI);
    } else if (theta < -float(M_PI)) {
        theta += float(2.0 * M_PI);
    }
    sin_cos(s, c, theta);
    inverse_park_transform(out_v_ab, v_dq, s, c);
    out_i_ab[0] = -i_ref * s;
    out_i_ab[1] = i_ref * c;
}


/* The observer update for finish: this sample and the mean voltage before it */
void MotorControl::observe_(const float i_ab[2], const float v_mean[2],
                            int direction, bool forced, bool adapt_phi) {
    observe_pending_ = true;
    observe_i_ab_[0] = i_ab[0];
    observe_i_ab_[1] = i_ab[1];
    observe_v_ab_[0] = v_mean[0];
    observe_v_ab_[1] = v_mean[1];
    observe_direction_ = int8_t(direction);
    observe_forced_ = forced;
    observe_phi_ = adapt_phi;
}


static inline uint32_t bits_(float x) {
    uint32_t w;
    std::memcpy(&w, &x, sizeof(w));
    return w;
}


bool MotorControl::armed_(void) const {
    return state_ == CONTROL_RUN || state_ == CONTROL_STOP ||
           state_ == CONTROL_IDENTIFY ||
           ((state_ == CONTROL_PROBE || state_ == CONTROL_TRACK) &&
            purpose_ == PURPOSE_RUN);
}


bool MotorControl::bridge_on_(void) const {
    return state_ != CONTROL_OFF && state_ != CONTROL_FAULT;
}


/* The words of control_telemetry_t that hold the byte-sized fields */
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "words as stored");
static_assert(sizeof(struct control_telemetry_t) ==
              4u * CONTROL_TELEMETRY_WORDS, "whole words");
static_assert(offsetof(struct control_telemetry_t, state) == 32u &&
              offsetof(struct control_telemetry_t, armed) == 33u &&
              offsetof(struct control_telemetry_t, bridge_on) == 34u &&
              offsetof(struct control_telemetry_t, locked) == 35u &&
              offsetof(struct control_telemetry_t, stationary) == 36u &&
              offsetof(struct control_telemetry_t, direction) == 37u &&
              offsetof(struct control_telemetry_t, reverse) == 38u &&
              offsetof(struct control_telemetry_t, angle_rad) == 40u &&
              offsetof(struct control_telemetry_t, omega_rad_per_s) == 48u &&
              offsetof(struct control_telemetry_t, i_dq_a) == 60u &&
              offsetof(struct control_telemetry_t, power_w) == 76u,
              "telemetry_word_ follows the layout");


uint32_t MotorControl::state_word_(void) const {
    return uint32_t(state_) | uint32_t(armed_()) << 8u |
           uint32_t(bridge_on_()) << 16u | uint32_t(locked_) << 24u;
}


uint32_t MotorControl::flags_word_(void) const {
    const int8_t direction = params_.reverse ? int8_t(-direction_) : direction_;
    return uint32_t(stationary_) | uint32_t(uint8_t(direction)) << 8u |
           uint32_t(params_.reverse) << 16u;
}


/* Word k of the telemetry: now, or the last period's average */
uint32_t MotorControl::telemetry_word_(uint32_t k) {
    const struct telemetry_sums_t& s = sums_[sums_bank_ ^ 1u];
    const float n = tel_inv_count_;
    const float mirror = params_.reverse ? -1.0f : 1.0f;

    switch (k) {
        case 0u: return cmd_.serial;
        case 1u: return identify_count_;
        case 2u: return bits_(identified_rs_r_);
        case 3u: return bits_(identified_ls_h_);
        case 4u: return params_revision_;
        case 5u: return phi_locked_steps_;
        case 6u: return steps_;
        case 7u: return fault_;
        case 8u: return state_word_();
        case 9u: return flags_word_();
        case 10u: return bits_(mirror * observer_.theta());
        case 11u: return bits_(observer_.phi());
        case 12u: return bits_(mirror * observer_.omega());
        case 13u: return bits_(i_ref_a_);
        case 14u: return bits_(vbus_v_);
        case 15u: return bits_(s.i_d * n);
        case 16u: return bits_(s.i_q * n);
        case 17u: return bits_(s.v_d * n);
        case 18u: return bits_(s.v_q * n);
        default: return bits_(float(0.86602540378) * s.power * n);
    }
}


/*
Every step: this step into the period's sums, and while the words of the
last period are not all out, one more of them. The same work every step, but
for the step that starts a period (it clears the new sums) and the one after
(one division).
*/
void MotorControl::telemetry_step_(bool observed) {
    struct telemetry_sums_t& s = sums_[sums_bank_];
    const float on = observed ? 1.0f : 0.0f;
    const float* i = observer_.i_dq();
    const float* v = observer_.v_dq();
    const float i_d = on * i[0], i_q = on * i[1];
    const float v_d = on * v[0], v_q = on * v[1];
    s.i_d += i_d;
    s.i_q += i_q;
    s.v_d += v_d;
    s.v_q += v_q;
    s.power += v_d * i_d + v_q * i_q;
    s.count++;

    const uint32_t k = tel_step_;
    if (k < CONTROL_TELEMETRY_WORDS) {
        if (k == 0u) {
            const uint32_t count = sums_[sums_bank_ ^ 1u].count;
            tel_inv_count_ = count ? 1.0f / float(count) : 0.0f;
        }
        telemetry_.put(k, telemetry_word_(k));
        if (k == CONTROL_TELEMETRY_WORDS - 1u) {
            telemetry_.publish();
        }
    }

    if (++tel_step_ >= tel_period_ || state_ != tel_state_ ||
            fault_ != tel_fault_) {
        tel_step_ = 0u;
        tel_state_ = state_;
        tel_fault_ = fault_;
        sums_bank_ ^= 1u;
        std::memset(&sums_[sums_bank_], 0, sizeof(sums_[0]));
    }
}


struct control_telemetry_t MotorControl::snapshot(void) const {
    struct control_telemetry_t t;
    const float mirror = params_.reverse ? -1.0f : 1.0f;
    const float* i = observer_.i_dq_filtered();
    const float* v = observer_.v_dq_filtered();

    std::memset(&t, 0, sizeof(t));
    t.command_serial = cmd_.serial;
    t.identify_count = identify_count_;
    t.identified_rs_r = identified_rs_r_;
    t.identified_ls_h = identified_ls_h_;
    t.params_revision = params_revision_;
    t.phi_locked_steps = phi_locked_steps_;
    t.steps = steps_;
    t.fault = fault_;
    t.state = state_;
    t.armed = armed_();
    t.bridge_on = bridge_on_();
    t.locked = locked_;
    t.stationary = stationary_;
    t.direction = params_.reverse ? int8_t(-direction_) : direction_;
    t.reverse = params_.reverse;
    t.angle_rad = mirror * observer_.theta();
    t.phi_v_s_per_rad = observer_.phi();
    t.omega_rad_per_s = mirror * observer_.omega();
    t.i_dq_a[0] = i[0];
    t.i_dq_a[1] = i[1];
    t.v_dq_v[0] = v[0];
    t.v_dq_v[1] = v[1];
    t.i_ref_a = i_ref_a_;
    t.vbus_v = vbus_v_;
    t.power_w = float(0.86602540378) * (v[0] * i[0] + v[1] * i[1]);
    return t;
}
