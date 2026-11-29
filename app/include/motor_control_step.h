/*
Copyright (C) 2026 Thiemar Pty Ltd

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

/*
The control step itself (MotorControl::step and finish) and the pieces it
runs at every step, inline, for the chip drive's control interrupt: the
drive includes this header, so the whole step compiles into the interrupt,
with no calls and nothing passed through memory between its parts. The
rest of the core (motor_control.cpp) is the rare paths and the main loop's.
The host tests include it too.
*/

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include "branch.h"
#include "motor_control.h"
#include "protection.h"


/*
The control interrupt's path: the pieces it runs at every step are inlined,
and the rare branches are laid out of the way, since every taken branch
costs a refill from flash
*/
#define CONTROL_INLINE inline __attribute__((always_inline))
#define CONTROL_RARE __attribute__((noinline))


inline float MotorControl::clampf_(float x, float lo, float hi) {
    return std::min(hi, std::max(lo, x));
}


inline float MotorControl::signf_(float x) {
    return x >= 0.0f ? 1.0f : -1.0f;
}


/*
A square wave while a beep lasts, else zero: the same work either way, in
integer operations on the float's bits (the sign from the phase's top bit)
*/
CONTROL_INLINE float MotorControl::audio_step_(void) {
    const uint32_t n = audio_steps_;
    const uint32_t on = (n | (0u - n)) >> 31u;     /* 1 while n > 0 */
    audio_steps_ = n - on;
    audio_phase_ += audio_turn_step_;
    const uint32_t w = (bits_(audio_v_) ^ (audio_phase_ & 0x80000000u)) &
                       (0u - on);
    float v;
    std::memcpy(&v, &w, sizeof(v));
    return v;
}


/*
This sample's output. OFF, TRACK, RUN, STOP and FAULT all run the current
loop (its inputs zero while the bridge is off, so it holds still); PROBE,
IDENTIFY and BEEP put their own output in its place. The decisions that do
not change this output wait for finish.
*/
CONTROL_INLINE void MotorControl::step(const struct drive_sample_t& in,
                                       struct drive_output_t& out) {
    /* The supervisor's latest command, for this step and its finish */
    cmd_ = &command_.front();

    const float mirror = mirror_;
    const float i_ab[2] = {in.i_ab_a[0], mirror * in.i_ab_a[1]};
    const float vbus = in.vbus_v;
    float v_out[2], i_out[2];
    enum drive_bridge_t bridge;

    steps_++;
    probe_holdoff_ -= probe_holdoff_ ? 1u : 0u;
    observe_ = true;
    vbus_v_ = vbus;
    drive_fault_ = in.fault;

    /* Faults: the drive's, the bus, the gate driver's (from the supervisor) */
    if (UNLIKELY((in.fault | cmd_->external_fault) != 0u ||
                 vbus > vbus_trip_v_)) {
        fault_check_(in.fault, vbus);
    }

    const struct mode_t* m = &kModes[state_];
    observe_mode_ = m;
    float on_out;
    if (LIKELY(m->foc)) {
        /*
        OFF, TRACK, RUN, STOP, FAULT: the current set by the last finish
        (zero but in RUN and STOP), at the observer's predicted angle
        */
        const float on = m->observed;
        const float w = v_weight_;
        const float i_in[2] = {on * i_ab[0], on * i_ab[1]};
        const float audio_v = m->audio ? audio_step_() : 0.0f;
        foc_output_(i_in, vbus, i_ref_a_, audio_v, v_out, i_out);
        bridge = m->bridge;
        on_out = m->on;
        observe_i_ab_[0] = i_in[0];
        observe_i_ab_[1] = i_in[1];
        observe_v_ab_[0] = on * (v_prev_[0] + (v_last_[0] - v_prev_[0]) * w);
        observe_v_ab_[1] = on * (v_prev_[1] + (v_last_[1] - v_prev_[1]) * w);
    } else {
        bridge = special_step_(i_ab, in.bridge_ready, v_out, i_out);
        on_out = bridge == DRIVE_BRIDGE_ON ? 1.0f : 0.0f;
        i_dq_a_[0] = i_dq_a_[1] = 0.0f;
        observe_i_ab_[0] = observe_i_ab_[1] = 0.0f;
        observe_v_ab_[0] = observe_v_ab_[1] = 0.0f;
    }

    /* What the bridge applies over the next period */
    const float on = on_out;
    v_prev_[0] = v_last_[0];
    v_prev_[1] = v_last_[1];
    v_last_[0] = on * v_out[0];
    v_last_[1] = on * v_out[1];

    out.v_ab_v[0] = v_last_[0];
    out.v_ab_v[1] = mirror * v_last_[1];
    out.i_ab_a[0] = on * i_out[0];
    out.i_ab_a[1] = (on * mirror) * i_out[1];
    out.bridge = bridge;
}


/*
The rest of a step, once the drive has written its output: none of this
changes it. The same work at every step: the braking derating, the observer
update with this step's sample (unless the step reset the observer for the
next one), the lock test, the outer loop's current and STOP's braking
current; then the state's decisions, from those, for the next step, and a
word of telemetry.
*/
CONTROL_INLINE void MotorControl::finish(void) {
    const struct control_config_t& c = *config_;
    const float scale = cmd_->current_scale;
    const float drive_limit = c.max_current_a * scale;
    const float brake_limit = c.braking_current_a * scale *
        protection_braking_scale_at(vbus_v_, cmd_->regen_start_v,
                                    cmd_->regen_slope_per_v);
    if (UNLIKELY(cmd_->beep_count != beep_count_seen_)) {
        audio_update_();
    }
    /* A zero throttle or the command timeout ends a flight */
    if (UNLIKELY(in_flight_ && !cmd_->run)) {
        land_();
    }

    if (LIKELY(observe_)) {
        /* Forced until locked, phi adapted once locked (as the step's state asks) */
        const struct mode_t& m = *observe_mode_;
        observer_.update(observe_i_ab_, observe_v_ab_, direction_,
                         locked_ ? 0.0f : m.forced, locked_ ? m.adapt : 0.0f);
    }

    const bool locked = lock_test_();
    const float i_run = run_reference_(drive_limit, brake_limit);
    const float i_stop = stop_reference_(brake_limit);

    switch (state_) {
        case CONTROL_RUN:
            locked_ = locked;
            phi_locked_steps_ += locked ? 1u : 0u;
            flight_steps_ = locked ? flight_steps_ + 1u : 0u;
            /*
            The stall count: up a step unlocked, down a step locked (to
            zero), so a stall is more unlocked than locked for
            CONTROL_STALL_S. A held rotor's estimate can cross the lock test
            for milliseconds at a time, which must not start the count
            again; a turning rotor the observer follows poorly (uncompensated
            dead time at a low voltage) can drop out of the lock as briefly,
            which must not end in a stall.
            */
            {
                const uint32_t n = unlocked_steps_;
                unlocked_steps_ = locked ? n - (n != 0u ? 1u : 0u) : n + 1u;
            }
            i_ref_a_ = i_run;
            if (UNLIKELY(unlocked_steps_ > stall_steps_)) {
                enter_fault_(CONTROL_FAULT_STALL);
            } else if (UNLIKELY(!cmd_->run)) {
                enter_(CONTROL_STOP);
                i_ref_a_ = i_stop;
            } else if (UNLIKELY(cmd_->throttle * direction_ < 0.0f) &&
                       (!locked || slow_())) {
                reverse_(drive_limit, brake_limit);
            } else if (UNLIKELY(flight_steps_ == c.takeoff_steps)) {
                /* Locked (so neither stalled nor reversing), still commanded */
                take_off_();
            }
            break;

        case CONTROL_OFF:
            disarmed_();
            break;

        case CONTROL_TRACK:
            locked_ = locked;
            stationary_ = !locked;
            if (purpose_ != PURPOSE_RUN) {
                disarmed_();
            } else if (UNLIKELY(steps_ - state_since_ >= settle_steps_)) {
                /* Settled after a probe of a turning rotor */
                begin_run_();
            }
            break;

        case CONTROL_STOP:
            if (UNLIKELY(cmd_->run)) {
                /* Throttle back before the motor stopped: carry on */
                begin_run_();
                break;
            }
            locked_ = locked;
            if (UNLIKELY(!locked || slow_() ||
                         steps_ - state_since_ >= stop_steps_)) {
                /* The bridge goes off (or tracks) from the next step */
                direction_ = 0.0f;
                if (limits_.can_coast) {
                    enter_off_();
                } else {
                    purpose_ = PURPOSE_TRACK;
                    enter_(CONTROL_TRACK);
                }
            } else {
                i_ref_a_ = i_stop;
            }
            break;

        case CONTROL_FAULT:
            /* In flight, only until the supervisor has cleared the gate driver */
            if (UNLIKELY(!cmd_->external_fault && !drive_fault_ &&
                         (in_flight_ ||
                          (steps_ - state_since_ >= fault_hold_steps_ &&
                           !cmd_->run &&
                           vbus_v_ < 0.95f * limits_.vbus_trip_v)))) {
                fault_ = 0u;
                probe_holdoff_ = 0u;
                enter_off_();
            }
            break;

        default:
            /* PROBE, IDENTIFY, BEEP: decided in step, with their output */
            break;
    }

    telemetry_step_();
}


/*
OFF and disarmed TRACK: arm, or start tracking or a beep. On a board that
cannot coast, the disarmed state is TRACK (zero current), once R and L are
known.
*/
CONTROL_INLINE void MotorControl::disarmed_(void) {
    if (state_ == CONTROL_OFF) {
        /*
        With the bridge off nothing depends on the parameters: take a change
        now, so the disarmed behaviour (tracking where the board cannot
        coast, beeps) follows it too. Not in flight: a restart keeps the
        parameters the flight started with.
        */
        if (UNLIKELY(setup_pending_ != 0u) && !in_flight_) {
            (void)take_setup_();
        }
    }

    if (UNLIKELY(cmd_->run)) {
        arm_();
        return;
    }

    if (state_ == CONTROL_OFF) {
        if (!have_params_ || vbus_v_ < limits_.vbus_min_v || probe_holdoff_ ||
                cmd_->park) {
            return;
        }
        const bool want_track = cmd_->track || !limits_.can_coast;
        if (want_track && (trusted_() || cmd_->track)) {
            begin_probe_(PURPOSE_TRACK);
        } else if (audio_steps_) {
            begin_probe_(PURPOSE_BEEP);
        }
    } else {
        purpose_ = PURPOSE_TRACK;
        if ((!cmd_->track && limits_.can_coast) || (cmd_->park && !locked_)) {
            /* Parked once at rest: a turning rotor is tracked meanwhile */
            enter_off_();
        }
    }
}


/*
Voltage-mode throttle: the current that would bring the applied q voltage to
the setpoint through gain / R, limited to the acceleration current around
the present setpoint, low-passed at ctl_bw, then limited to the motor
current or, when the current opposes the rotation, the braking current.
Worked out at every step from the observer as it is after this step's
update, the same work in every state; RUN uses it.
*/
CONTROL_INLINE float MotorControl::run_reference_(float drive_limit,
                                                  float brake_limit) const {
    const struct control_config_t& c = *config_;
    const float throttle = cmd_->throttle;
    const float i_ref = i_ref_a_;

    /* The throttle's share of the voltage, at least the acceleration voltage */
    const float v_abs = std::max(c.accel_voltage_v,
                                 std::min(std::abs(throttle), 1.0f) *
                                 std::min(c.max_voltage_v, vbus_v_));
    const float v_sp = throttle > 0.0f ? v_abs :
                       (throttle < 0.0f ? -v_abs : 0.0f);

    /* Review issue 6: the band around the magnitude, so braking is not capped */
    const float band = c.accel_current_a +
        (std::abs(observer_.emf()) > 1.0f ? std::abs(i_ref) : 0.0f);
    const float target = clampf_(
        c.inv_r_gain * (v_sp - observer_.v_q_filtered()), -band, band);
    const float i_next = i_ref + (target - i_ref) * c.outer_lpf;

    const float limit = i_next * observer_.omega() < 0.0f ? brake_limit :
                        drive_limit;
    return clampf_(i_next, -limit, limit);
}


/*
STOP: brake gently, within the braking limit and its derating, until the
back-EMF is low or the observer loses the rotor
*/
CONTROL_INLINE float MotorControl::stop_reference_(float brake_limit) const {
    return -signf_(observer_.omega()) *
           std::min(brake_limit, config_->stop_current_a);
}


/* Back-EMF below CONTROL_STOP_EMF_V: too slow to brake or reverse on the observer */
CONTROL_INLINE bool MotorControl::slow_(void) const {
    return std::abs(observer_.emf()) < CONTROL_STOP_EMF_V;
}


/*
Locked: the back-EMF, in the direction of rotation (either while tracking),
is large enough for the observer to follow, both as the observer has it
(w phi) and as the motor model measures it (the filtered q back-EMF, v - R i
- L di/dt, in the direction of w). The estimate alone is no test: before
the lock phi is the one from Kv, so it is a speed test, and with the rotor
held the forced start's speed estimate is driven by the model's errors
alone (an inductance above the measured one makes it run away to
omega_max), while the measured back-EMF stays at what those errors leave,
a fraction of the threshold.
*/
CONTROL_INLINE bool MotorControl::lock_test_(void) const {
    const float threshold = locked_ ? CONTROL_STOP_EMF_V : CONTROL_LOCK_EMF_V;
    const float e_q = observer_.e_dq_filtered()[1];
    const float measured = observer_.omega() >= 0.0f ? e_q : -e_q;
    return observer_.emf() > threshold && measured > threshold;
}


/*
The current loop and the output voltage, from the observer's angle and
speed at this sample (its prediction from the last update: the observer
itself updates after the output, in finish). The controller works in the
frame of this sample's angle; the output takes effect T - P/2 after the
sample, for T, so it is placed at the angle of the middle of that period,
turned from this one by a series (no second sin_cos). The only difference
from updating the observer first is that the output leaves out this
sample's angle correction, a small fraction of the angle error.
*/
CONTROL_INLINE void MotorControl::foc_output_(
        const float i_ab[2], float vbus, float i_ref, float audio_v,
        float out_v_ab[2], float out_i_ab[2]) {
    float i_dq[2], v_dq[2], s, c;
    const float omega = observer_.omega();
    const float sn = observer_.sin_next(), cn = observer_.cos_next();

    park_transform(i_dq, i_ab, sn, cn);
    i_dq_a_[0] = i_dq[0];
    i_dq_a_[1] = i_dq[1];
    current_.update(v_dq, i_dq, 0.0f, i_ref, omega, observer_.phi(), vbus,
                    audio_v);

    /* |omega lead| is at most 0.75 rad (observer_config_t.omega_max) */
    RotorObserver::rotate_far_(s, c, sn, cn, omega * lead_s_);
    inverse_park_transform(out_v_ab, v_dq, s, c);
    out_i_ab[0] = -i_ref * s;
    out_i_ab[1] = i_ref * c;
}


inline uint32_t MotorControl::bits_(float x) {
    uint32_t w;
    std::memcpy(&w, &x, sizeof(w));
    return w;
}


CONTROL_INLINE bool MotorControl::armed_(void) const {
    return state_ == CONTROL_RUN || state_ == CONTROL_STOP ||
           state_ == CONTROL_IDENTIFY ||
           ((state_ == CONTROL_PROBE || state_ == CONTROL_TRACK) &&
            purpose_ == PURPOSE_RUN);
}


CONTROL_INLINE bool MotorControl::bridge_on_(void) const {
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
              offsetof(struct control_telemetry_t, in_flight) == 39u &&
              offsetof(struct control_telemetry_t, angle_rad) == 40u &&
              offsetof(struct control_telemetry_t, omega_rad_per_s) == 48u &&
              offsetof(struct control_telemetry_t, average_steps) == 60u &&
              offsetof(struct control_telemetry_t, i_dq_a) == 64u &&
              offsetof(struct control_telemetry_t, power_w) == 80u &&
              offsetof(struct control_telemetry_t, flight_fault) == 84u,
              "telemetry_word_ follows the layout");


CONTROL_INLINE uint32_t MotorControl::state_word_(void) const {
    return uint32_t(state_) | uint32_t(armed_()) << 8u |
           uint32_t(bridge_on_()) << 16u | uint32_t(locked_) << 24u;
}


CONTROL_INLINE uint32_t MotorControl::flags_word_(void) const {
    const bool reverse = params_->reverse;
    const int8_t direction = int8_t(reverse ? -direction_ : direction_);
    return uint32_t(stationary_) | uint32_t(uint8_t(direction)) << 8u |
           uint32_t(reverse) << 16u | uint32_t(in_flight_) << 24u;
}


/* Word k of the telemetry: now, or the last period's sums and their count */
CONTROL_INLINE uint32_t MotorControl::telemetry_word_(uint32_t k) const {
    const struct telemetry_sums_t& s = sums_[sums_bank_ ^ 1u];

    switch (k) {
        case 0u: return cmd_->serial;
        case 1u: return identify_count_;
        case 2u: return bits_(identified_rs_r_);
        case 3u: return bits_(identified_ls_h_);
        case 4u: return params_revision_;
        case 5u: return phi_locked_steps_;
        case 6u: return steps_;
        case 7u: return fault_;
        case 8u: return state_word_();
        case 9u: return flags_word_();
        case 10u: return bits_(mirror_ * observer_.theta());
        case 11u: return bits_(observer_.phi());
        case 12u: return bits_(mirror_ * observer_.omega());
        case 13u: return bits_(i_ref_a_);
        case 14u: return bits_(vbus_v_);
        case 15u: return s.count;
        case 16u: return bits_(s.i_d);
        case 17u: return bits_(s.i_q);
        case 18u: return bits_(s.v_d);
        case 19u: return bits_(s.v_q);
        case 20u: return bits_(s.power);
        default: return flight_fault_;    /* 21, and the scratch word */
    }
}


/*
Every step: this step into the period's sums, and a word of the last
period's telemetry (once they are all out, the last one again, into a
scratch word). The same work every step; the end of a period (at its length,
or at a change of state or fault) swaps the banks and clears the new one.
*/
CONTROL_INLINE void MotorControl::telemetry_step_(void) {
    struct telemetry_sums_t& s = sums_[sums_bank_];
    const uint32_t k = tel_step_;
    const float* i = i_dq_a_;
    const float* v = observer_.v_dq();

    s.i_d += i[0];
    s.i_q += i[1];
    s.v_d += v[0];
    s.v_q += v[1];
    s.power += v[0] * i[0] + v[1] * i[1];

    /* Past the last word, the same again into the publisher's scratch word */
    const uint32_t w = k < CONTROL_TELEMETRY_WORDS ? k : CONTROL_TELEMETRY_WORDS;
    telemetry_.put(w, telemetry_word_(w));
    if (UNLIKELY(k == CONTROL_TELEMETRY_WORDS - 1u)) {
        telemetry_.publish();
    }

    tel_step_ = k + 1u;
    if (UNLIKELY(k + 1u >= tel_end_)) {
        telemetry_restart_();
    }
}
