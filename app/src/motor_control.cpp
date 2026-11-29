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
#include "motor_control_step.h"


/* Observer and current loop bandwidths relative to ctl_bw */
#define CONTROL_CURRENT_BW_RATIO 10.0f
#define CONTROL_OBSERVER_BW_RATIO 3.0f
#define CONTROL_OBSERVER_DAMPING 0.8f
#define CONTROL_PHI_TIME_S 0.02f
/* The angle error's normaliser: at least this fraction of mot_v_max */
#define CONTROL_EMF_FLOOR_FRAC 0.05f
#define CONTROL_EMF_FLOOR_MIN_V 0.25f
/* Between probes of a disarmed rotor */
#define CONTROL_PROBE_HOLDOFF_S 0.05f

/* The fewest steps of t_s that make up at least `seconds` */
static uint32_t steps_for_(float seconds, float t_s) {
    uint32_t n = uint32_t(seconds / t_s);
    while (float(n) * t_s < seconds) {
        n++;
    }
    return n;
}


/*
Until the supervisor's first parameters: finite stand-ins, so that the
constant-time pipeline runs on numbers. Nothing arms or tracks without
parameters (have_params_).
*/
static const struct control_params_t kStandIn = {
    0.1f, 20e-6f, 1000.0f, 14u, 1.0f, 1.0f, 0.5f, 50.0f, 1.0f, 1.0f,
    false, false, false, 1.0f
};


/* 1 / h for the probe's halves (h up to CONTROL_PROBE_MAX_STEPS / 2) */
static const float kProbeRecip[CONTROL_PROBE_MAX_STEPS / 2u + 1u] = {
    0.0f, 1.0f, 1.0f / 2.0f, 1.0f / 3.0f, 1.0f / 4.0f, 1.0f / 5.0f,
    1.0f / 6.0f, 1.0f / 7.0f, 1.0f / 8.0f, 1.0f / 9.0f, 1.0f / 10.0f,
    1.0f / 11.0f, 1.0f / 12.0f, 1.0f / 13.0f, 1.0f / 14.0f, 1.0f / 15.0f,
    1.0f / 16.0f
};
static_assert(CONTROL_PROBE_MAX_STEPS == 32u, "kProbeRecip covers the halves");


/*
What each state does at every step: the bridge it asks for, whether its
samples feed the observer, whether the observer forces the angle until it
locks and adapts phi once it has, and whether the current loop makes the
output (with the beeps on it)
*/
const struct MotorControl::mode_t MotorControl::kModes[8] = {
    /* observed forced adapt bridge                on    foc    audio */
    {0.0f, 0.0f, 1.0f, DRIVE_BRIDGE_OFF,      0.0f, true,  false},   /* OFF */
    {1.0f, 0.0f, 1.0f, DRIVE_BRIDGE_ON,       1.0f, true,  true},    /* TRACK */
    {0.0f, 0.0f, 0.0f, DRIVE_BRIDGE_ON,       1.0f, false, false},   /* PROBE */
    {0.0f, 0.0f, 0.0f, DRIVE_BRIDGE_ON,       1.0f, false, false},   /* IDENTIFY */
    {1.0f, 1.0f, 1.0f, DRIVE_BRIDGE_ON,       1.0f, true,  true},    /* RUN */
    {1.0f, 0.0f, 0.0f, DRIVE_BRIDGE_ON,       1.0f, true,  false},   /* STOP */
    {0.0f, 0.0f, 0.0f, DRIVE_BRIDGE_ON,       1.0f, false, false},   /* BEEP */
    {0.0f, 0.0f, 1.0f, DRIVE_BRIDGE_SHUTDOWN, 0.0f, true,  false}    /* FAULT */
};


void MotorControl::derive_rl(struct control_config_t& c, float rs_r,
                             float ls_h) {
    const float inv_r = 1.0f / rs_r;
    const float inv_l = 1.0f / ls_h;

    c.rs_r = rs_r;
    c.ls_h = ls_h;
    c.accel_current_a = c.accel_voltage_v * inv_r;
    c.stop_current_a = std::max(0.125f * c.accel_current_a, 0.5f);
    c.inv_r_gain = c.gain * inv_r;

    c.current.kp = ls_h * c.w_c;
    c.current.ki = c.observer.t_s * rs_r * inv_l;
    c.current.ls_h = ls_h;
    c.current.error_limit_a = c.accel_current_a;

    c.observer.l_t = ls_h * c.inv_t;
    c.observer.r_2 = 0.5f * rs_r;
}


void MotorControl::derive(const struct control_params_t& p, float rs_r,
                          float ls_h, const struct control_limits_t& limits,
                          struct control_config_t& out) {
    const float t = limits.t_s;
    const float rc = 1.0f / (float(2.0 * M_PI) * p.bandwidth_hz);
    const float w_o = float(2.0 * M_PI) * CONTROL_OBSERVER_BW_RATIO *
                      p.bandwidth_hz;

    /*
    Kv is mechanical RPM per volt; phi is volt-seconds per electrical radian:
    phi = 60 / (2 pi Kv pole_pairs).
    */
    out.phi0_v_s_per_rad = float(60.0 / M_PI) /
                           (float(p.num_poles) * p.kv_rpm_per_v);
    out.max_current_a = p.max_current_a;
    out.braking_current_a = p.max_current_a * p.braking_frac;
    out.max_voltage_v = p.max_voltage_v;
    out.accel_voltage_v = p.accel_voltage_v;
    out.gain = p.gain;
    out.w_c = float(2.0 * M_PI) * CONTROL_CURRENT_BW_RATIO * p.bandwidth_hz;
    out.inv_t = 1.0f / t;
    out.outer_lpf = t / (t + rc);
    out.takeoff_steps = p.flight_override ?
                        std::max<uint32_t>(steps_for_(p.takeoff_s, t), 1u) : UINT32_MAX;

    out.current.max_voltage_v = p.max_voltage_v;
    out.current.modulation = limits.max_modulation;

    out.observer.t_s = t;
    out.observer.t_ht = t * float(1.0 / M_PI);
    out.observer.lpf = t / (t + 0.1f * rc);
    out.observer.pll_kp_ht = 2.0f * CONTROL_OBSERVER_DAMPING * w_o * t *
                             float(1.0 / M_PI);
    out.observer.pll_ki = w_o * w_o * t;
    out.observer.phi_k = t / CONTROL_PHI_TIME_S;
    out.observer.phi_min = 0.25f * out.phi0_v_s_per_rad;
    out.observer.phi_max = 4.0f * out.phi0_v_s_per_rad;
    out.observer.emf_floor_v = std::max(CONTROL_EMF_FLOOR_MIN_V,
                                        CONTROL_EMF_FLOOR_FRAC *
                                        p.max_voltage_v);
    out.observer.force_rad_per_s = CONTROL_FORCE_RAD_PER_S;
    out.observer.omega_max_rad_per_s = 0.5f / t;

    derive_rl(out, rs_r, ls_h);
}


void MotorControl::init(const struct control_limits_t& limits) {
    const float t = limits.t_s;

    limits_ = limits;
    identifier_.configure(t, limits.pwm_period_s, limits.identify);

    /* Until the supervisor's first: disarmed, no derating */
    struct control_command_t command;
    std::memset(&command, 0, sizeof(command));
    command.current_scale = 1.0f;
    command_.write(command);
    cmd_ = &command_.front();

    /* Both banks the stand-in, bank 0 in use; no parameters yet */
    std::memset(setup_, 0, sizeof(setup_));
    setup_[0].params = kStandIn;
    derive(kStandIn, kStandIn.rs_r, kStandIn.ls_h, limits, setup_[0].config);
    setup_[1] = setup_[0];
    setup_active_ = 0u;
    setup_pending_ = 0u;
    use_setup_(0u);
    params_revision_ = 0u;
    have_params_ = false;

    settle_steps_ = steps_for_(CONTROL_SETTLE_S, t);
    stall_steps_ = uint32_t(CONTROL_STALL_S / t);
    stop_steps_ = steps_for_(CONTROL_STOP_TIMEOUT_S, t);
    fault_hold_steps_ = steps_for_(CONTROL_FAULT_HOLD_S, t);
    probe_holdoff_steps_ = uint32_t(CONTROL_PROBE_HOLDOFF_S / t);

    fault_ = 0u;
    drive_fault_ = 0u;
    in_flight_ = false;
    vbus_trip_v_ = limits.vbus_trip_v;
    flight_steps_ = flight_fault_ = 0u;
    steps_ = 0u;
    probe_holdoff_ = 0u;
    identified_ = false;
    vbus_v_ = 0.0f;
    lead_s_ = 1.5f * t - 0.5f * limits.pwm_period_s;
    v_weight_ = 0.5f * limits.pwm_period_s / t;
    observe_ = false;
    observe_mode_ = &kModes[CONTROL_OFF];
    observe_i_ab_[0] = observe_i_ab_[1] = 0.0f;
    i_dq_a_[0] = i_dq_a_[1] = 0.0f;
    observe_v_ab_[0] = observe_v_ab_[1] = 0.0f;
    v_last_[0] = v_last_[1] = v_prev_[0] = v_prev_[1] = 0.0f;
    std::memset(probe_i_, 0, sizeof(probe_i_));
    std::memset(probe_sum_, 0, sizeof(probe_sum_));
    probe_count_ = probe_tries_ = 0u;
    probe_length_ = CONTROL_PROBE_STEPS;
    beep_count_seen_ = 0u;
    audio_steps_ = 0u;
    audio_phase_ = audio_turn_step_ = 0u;
    audio_v_ = 0.0f;
    unlocked_steps_ = phi_locked_steps_ = 0u;
    identify_count_ = 0u;
    identified_rs_r_ = identified_ls_h_ = 0.0f;
    purpose_ = PURPOSE_RUN;
    enter_off_();

    std::memset(sums_, 0, sizeof(sums_));
    sums_bank_ = 0u;
    tel_step_ = 0u;
    tel_period_ = std::max<uint32_t>(uint32_t(CONTROL_TELEMETRY_S / t + 0.5f),
                                     CONTROL_TELEMETRY_WORDS);
    tel_end_ = tel_period_;
}


/*
Main loop: withdraw an offer the core has not taken (so it takes nothing
while the bank is written), derive into the bank it is not using, and offer
that. The core changes setup_active_ only when it takes an offer, so with
none it stays put.
*/
void MotorControl::set_params(const struct control_params_t& params,
                              uint32_t revision) {
    setup_pending_ = 0u;
    seqlock_detail::barrier();
    const uint32_t bank = setup_active_ ^ 1u;
    struct control_setup_t& s = setup_[bank];
    s.params = params;
    s.revision = revision;
    derive(params, params.rs_r, params.ls_h, limits_, s.config);
    seqlock_detail::barrier();
    setup_pending_ = bank + 1u;
}


void MotorControl::use_setup_(uint32_t bank) {
    struct control_setup_t& s = setup_[bank];
    params_ = &s.params;
    config_ = &s.config;
    params_revision_ = s.revision;
    mirror_ = s.params.reverse ? -1.0f : 1.0f;
    observer_.configure(&s.config.observer);
    current_.configure(&s.config.current);
    have_params_ = true;
    /*
    R and L come from the parameters: the supervisor writes a measurement
    into them (and clears mot_ident). Until it has, an arm measures again.
    */
    identified_ = false;
}


/* The bank the main loop offered, if any: a few assignments */
CONTROL_RARE bool MotorControl::take_setup_(void) {
    const uint32_t pending = setup_pending_;
    if (!pending) {
        return false;
    }
    setup_pending_ = 0u;
    setup_active_ = pending - 1u;
    use_setup_(pending - 1u);
    return true;
}


/* Every change of state (and of fault) goes through here */
void MotorControl::enter_(enum control_state_t state) {
    state_ = state;
    state_since_ = steps_;
    /* The supervisor sees the change within CONTROL_TELEMETRY_WORDS steps */
    tel_end_ = 0u;
    if (state == CONTROL_RUN || state == CONTROL_STOP) {
        unlocked_steps_ = 0u;
    } else {
        /* Only RUN and STOP regulate to a current other than zero */
        i_ref_a_ = 0.0f;
    }
}


/*
The bridge off: the observer at rest and the current loop cleared, and both
held there by zero inputs until something starts
*/
CONTROL_RARE void MotorControl::enter_off_(void) {
    observer_.reset_still(config_->phi0_v_s_per_rad);
    current_.reset();
    observe_ = false;
    locked_ = false;
    stationary_ = false;
    direction_ = 0.0f;
    enter_(CONTROL_OFF);
}


CONTROL_RARE void MotorControl::enter_fault_(uint32_t code) {
    if (in_flight_) {
        /* Reported, not latched: the low half the code, the high half a count */
        const uint32_t count = std::min<uint32_t>((flight_fault_ >> 16u) + 1u,
                                                  0xFFFFu);
        flight_fault_ = (code & 0xFFFFu) | count << 16u;
        if (code == CONTROL_FAULT_PHASE_OVERCURRENT) {
            /* The drive switched the outputs off: this step's output turns them on */
            return;
        }
        if (code != cmd_->external_fault) {
            /* A stall, or a probe over its current: start again from a probe */
            enter_off_();
            return;
        }
        /*
        The gate driver's: shut down (which also clears a latch that EN_GATE
        clears) until the supervisor has cleared it, then start again
        */
    }
    fault_ = in_flight_ ? 0u : code;
    locked_ = false;
    direction_ = 0.0f;
    audio_steps_ = 0u;
    observer_.reset_still(config_->phi0_v_s_per_rad);
    current_.reset();
    observe_ = false;
    enter_(CONTROL_FAULT);
}


/* RUN locked for takeoff_s with the flight override */
CONTROL_RARE void MotorControl::take_off_(void) {
    in_flight_ = true;
    vbus_trip_v_ = 3.0e38f;
    tel_end_ = 0u;
}


/* run went false: limits apply again */
CONTROL_RARE void MotorControl::land_(void) {
    in_flight_ = false;
    vbus_trip_v_ = limits_.vbus_trip_v;
    tel_end_ = 0u;
}


CONTROL_RARE void MotorControl::begin_probe_(enum purpose_t purpose) {
    purpose_ = purpose;
    probe_count_ = 0u;
    probe_length_ = CONTROL_PROBE_STEPS;
    probe_holdoff_ = probe_holdoff_steps_;
    enter_(CONTROL_PROBE);
}


CONTROL_RARE void MotorControl::begin_run_(void) {
    const float throttle = cmd_->throttle;
    const float omega = observer_.omega();

    locked_ = std::abs(omega * observer_.phi()) > CONTROL_LOCK_EMF_V;
    if (locked_) {
        /* Turning: carry on that way (braking first if the throttle is the other way) */
        direction_ = signf_(omega);
    } else {
        /* A forced start, from rest if the rotor drifts the other way */
        direction_ = throttle < 0.0f ? -1.0f : 1.0f;
        if (direction_ * omega < 0.0f) {
            observer_.restart(0.0f);
        }
    }
    stationary_ = false;
    phi_locked_steps_ = 0u;
    flight_steps_ = 0u;
    enter_(CONTROL_RUN);
    i_ref_a_ = 0.0f;
}


/* A new beep: its length and tone */
CONTROL_RARE void MotorControl::audio_update_(void) {
    const float inv_t = config_->inv_t;
    beep_count_seen_ = cmd_->beep_count;
    audio_steps_ = uint32_t(clampf_(cmd_->beep_duration_s, 0.0f, 10.0f) *
                            inv_t);
    /* 2 f T half-turns a step, at most half of one */
    audio_turn_step_ = uint32_t(int32_t(2.0f * limits_.t_s *
        clampf_(cmd_->beep_frequency_hz, 100.0f, 0.25f * inv_t) *
        2147483648.0f));
    audio_phase_ = 0u;
    audio_v_ = config_->accel_voltage_v;
}


/*
PROBE, IDENTIFY and BEEP: their own output in place of the current loop's,
at no more cost, and their ends, which decide this step's bridge
*/
CONTROL_RARE enum drive_bridge_t MotorControl::special_step_(
        const float i_ab[2], bool ready, float out_v_ab[2],
        float out_i_ab[2]) {
    enum drive_bridge_t bridge = DRIVE_BRIDGE_ON;

    switch (state_) {
        case CONTROL_PROBE:
            /* The zero vector: every phase at the same duty */
            out_v_ab[0] = out_v_ab[1] = 0.0f;
            out_i_ab[0] = i_ab[0];
            out_i_ab[1] = i_ab[1];
            probe_step_(i_ab, ready);
            if (state_ == CONTROL_OFF || state_ == CONTROL_FAULT) {
                bridge = kModes[state_].bridge;
            }
            break;

        case CONTROL_IDENTIFY:
            stationary_ = true;
            identifier_.update(i_ab, out_v_ab, out_i_ab);
            if (identifier_.failed()) {
                enter_fault_(CONTROL_FAULT_IDENTIFY);
                bridge = DRIVE_BRIDGE_SHUTDOWN;
            } else if (identifier_.done()) {
                identified_ = true;
                identified_rs_r_ = identifier_.rs_r();
                identified_ls_h_ = identifier_.ls_h();
                identify_count_++;
                derive_rl(*config_, identified_rs_r_, identified_ls_h_);
                observer_.reset_still(config_->phi0_v_s_per_rad);
                current_.reset();
                observe_ = false;
                if (purpose_ == PURPOSE_RUN) {
                    begin_run_();
                } else {
                    enter_(CONTROL_TRACK);
                }
            }
            break;

        default:
            /* BEEP: open loop on the d axis at angle zero, rotor at rest */
            out_v_ab[0] = audio_step_();
            out_v_ab[1] = 0.0f;
            out_i_ab[0] = out_i_ab[1] = 0.0f;
            if (!audio_steps_ || cmd_->run) {
                enter_off_();
                bridge = DRIVE_BRIDGE_OFF;
            }
            break;
    }
    return bridge;
}


/* A fault this step: the drive's first, then the bus, then the gate driver's */
CONTROL_RARE void MotorControl::fault_check_(uint32_t drive_fault,
                                             float vbus) {
    const uint32_t code = drive_fault ? drive_fault :
                          vbus > limits_.vbus_trip_v ?
                          CONTROL_FAULT_VBUS_OVERVOLTAGE : cmd_->external_fault;
    if (state_ != CONTROL_FAULT) {
        enter_fault_(code);
    }
}


CONTROL_RARE void MotorControl::arm_(void) {
    /* In flight, a restart: the same parameters, whatever the bus voltage */
    if (!in_flight_) {
        (void)take_setup_();
        if (vbus_v_ < limits_.vbus_min_v) {
            return;
        }
        flight_fault_ = 0u;
        /* An arm measures R and L again until the supervisor has stored
           them; a restart in flight keeps what this flight measured */
        identified_ = false;
    }
    if (!have_params_) {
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
quarter of the noise in each half. With one change only (a fast rotor), the
direction comes from the current at the start point, which built up from
zero after the bridge was switched on, and the speed from the magnitude and
phi0. Results that do not hang together (noise, or phi far from what mot_kv
says) are tried again after the hold-off, and after CONTROL_PROBE_TRIES the
rotor is taken to be at rest.

Each sample is kept with the running sum, so the evaluation at the last one
is a fixed number of operations (two atan2, a square root, a division and
the observer's reset) whatever the probe's length.
*/
void MotorControl::probe_step_(const float i_ab[2], bool ready) {
    const float i_sq = i_ab[0] * i_ab[0] + i_ab[1] * i_ab[1];
    const float i_max_sq = limits_.probe_max_a * limits_.probe_max_a;

    if (!ready || !probe_count_) {
        if (probe_count_ && i_sq > i_max_sq) {
            /*
            The start point is over the limit after part of a period: a
            whole one would be far too much.
            */
            enter_fault_(CONTROL_FAULT_PROBE);
            return;
        }
        probe_i_[0][0] = probe_sum_[1][0] = i_ab[0];
        probe_i_[0][1] = probe_sum_[1][1] = i_ab[1];
        probe_count_ = 1u;
        return;
    }

    const uint32_t n = probe_count_++;
    const bool limited = i_sq >= i_max_sq;
    probe_i_[n][0] = i_ab[0];
    probe_i_[n][1] = i_ab[1];
    probe_sum_[n + 1u][0] = probe_sum_[n][0] + i_ab[0];
    probe_sum_[n + 1u][1] = probe_sum_[n][1] + i_ab[1];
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
        omega = turn * (kProbeRecip[h] * config_->inv_t);
        phi = std::abs(omega) > 0.0f ? e_mag / std::abs(omega) : 0.0f;
        /* The two halves should agree in magnitude, and phi with mot_kv */
        if (!(a_sq < 2.25f * b_sq && b_sq < 2.25f * a_sq &&
              phi > config_->observer.phi_min &&
              phi < config_->observer.phi_max)) {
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
        phi = config_->phi0_v_s_per_rad;
        omega = (cross >= 0.0f ? 1.0f : -1.0f) * e_mag *
                (1.0f / phi);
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


/*
Mean back-EMF from probe sample j to sample k (j < k, k - j at most
CONTROL_PROBE_MAX_STEPS / 2): the trapezoid sum of the currents from the
running sums
*/
void MotorControl::probe_emf_(float out_e[2], uint32_t j, uint32_t k) const {
    const float inv_n = kProbeRecip[k - j];
    const float l_t = config_->ls_h * config_->inv_t * inv_n;
    const float r = config_->rs_r * inv_n;
    for (uint32_t x = 0; x < 2u; x++) {
        const float trapezoid = probe_sum_[k + 1u][x] - probe_sum_[j + 1u][x] +
                                0.5f * (probe_i_[j][x] - probe_i_[k][x]);
        out_e[x] = -l_t * (probe_i_[k][x] - probe_i_[j][x]) - r * trapezoid;
    }
}


CONTROL_RARE void MotorControl::probe_done_(enum probe_result_t result, float theta,
                               float omega, float phi) {
    if (result == PROBE_UNKNOWN && ++probe_tries_ >= CONTROL_PROBE_TRIES) {
        result = PROBE_STILL;
    }
    if (result == PROBE_UNKNOWN) {
        /* Again after the hold-off */
        enter_off_();
        return;
    }
    probe_tries_ = 0u;

    /* The observer for the next sample: this step leaves it alone */
    const bool moving = result == PROBE_TURNING;
    stationary_ = !moving;
    current_.reset();
    if (moving) {
        observer_.reset(theta, omega, phi);
    } else {
        observer_.reset_still(config_->phi0_v_s_per_rad);
    }
    observe_ = false;

    if (purpose_ == PURPOSE_BEEP) {
        if (!moving && audio_steps_) {
            enter_(CONTROL_BEEP);
        } else {
            enter_off_();
        }
        return;
    }

    if (!trusted_()) {
        if (moving) {
            if (purpose_ == PURPOSE_RUN) {
                enter_fault_(CONTROL_FAULT_TURNING);
            } else {
                enter_off_();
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
RUN with the throttle the other way, braked to where the observer cannot
see the rotor much longer: start the other way from the present angle
(review issue 7), at the current worked out from rest
*/
CONTROL_RARE void MotorControl::reverse_(float drive_limit,
                                         float brake_limit) {
    direction_ = -direction_;
    locked_ = false;
    observer_.restart(0.0f);
    i_ref_a_ = run_reference_(drive_limit, brake_limit);
}


CONTROL_RARE void MotorControl::telemetry_restart_(void) {
    sums_[sums_bank_].count = tel_step_;
    sums_bank_ ^= 1u;
    struct telemetry_sums_t& s = sums_[sums_bank_];
    s.i_d = s.i_q = s.v_d = s.v_q = s.power = 0.0f;
    tel_step_ = 0u;
    tel_end_ = tel_period_;
}


bool MotorControl::read_telemetry(struct control_telemetry_t& out) const {
    if (!telemetry_.try_read(out)) {
        return false;
    }
    /* The division the control interrupt leaves to the main loop */
    const float n = out.average_steps ? 1.0f / float(out.average_steps) : 0.0f;
    out.i_dq_a[0] *= n;
    out.i_dq_a[1] *= n;
    out.v_dq_v[0] *= n;
    out.v_dq_v[1] *= n;
    out.power_w *= float(0.86602540378) * n;
    return true;
}


struct control_telemetry_t MotorControl::snapshot(void) const {
    struct control_telemetry_t t;
    const struct telemetry_sums_t& s = sums_[sums_bank_ ^ 1u];
    const float n = s.count ? 1.0f / float(s.count) : 0.0f;

    std::memset(&t, 0, sizeof(t));
    t.command_serial = cmd_->serial;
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
    t.direction = int8_t(params_->reverse ? -direction_ : direction_);
    t.reverse = params_->reverse;
    t.in_flight = in_flight_;
    t.angle_rad = mirror_ * observer_.theta();
    t.phi_v_s_per_rad = observer_.phi();
    t.omega_rad_per_s = mirror_ * observer_.omega();
    t.average_steps = 1u;
    t.i_dq_a[0] = s.i_d * n;
    t.i_dq_a[1] = s.i_q * n;
    t.v_dq_v[0] = s.v_d * n;
    t.v_dq_v[1] = s.v_q * n;
    t.i_ref_a = i_ref_a_;
    t.vbus_v = vbus_v_;
    t.power_w = float(0.86602540378) * s.power * n;
    t.flight_fault = flight_fault_;
    return t;
}
