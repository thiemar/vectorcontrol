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
#include "seqlock.h"
#include "observer.h"
#include "current_loop.h"
#include "identifier.h"


/*
The motor control core: portable, run once per control period from the
drive layer's interrupt (drive.h), with no hardware access. It owns the
control state machine; the main loop (the supervisor, main.cpp) talks to it
only through these (seqlock.h), none of which waits:

    supervisor --control_params_t--> core   motor and control parameters,
                                            derived in the main loop into
                                            the bank the core is not using,
                                            taken when the motor is armed
    supervisor --control_command_t-> core   throttle, arm, beep, derating,
                                            gate driver faults (read in place
                                            at every step)
    core --control_telemetry_t--> supervisor   state, estimates, faults, every
                                               10 ms, a word per step

Units. Voltages are line-to-line amplitude: |v| = Vbus is the edge of linear
space-vector modulation (svm.h). Currents are phase amplitude
(amplitude-invariant Clarke transform). R, L and phi are in the same units,
so the motor model is v = R i + L di/dt + w phi in the rotor frame, and real
power is (sqrt(3) / 2) (v_d i_d + v_q i_q). The direction parameter mirrors
the beta axis, so inside the core a positive throttle is always a positive
electrical speed.

States (control_state_t):

    OFF       disarmed, bridge off, the rotor coasts
    TRACK     bridge on at zero current, observer following the rotor
              (disarmed on boards that cannot coast, esc_index enumeration,
              the settling time after a probe, beeps)
    PROBE     a few periods of zero vector: the current that builds up gives
              the back-EMF vector, so the rotor's speed, direction and angle
    IDENTIFY  measuring R and L (rotor at rest only)
    RUN       voltage-mode throttle through the current loop, with a forced
              start while the observer has not locked
    STOP      braking to a low speed after a zero throttle or a timeout
    BEEP      an open-loop tone with the rotor at rest (beeps while OFF)
    FAULT     bridge off until the cause has gone and the motor is disarmed
              (in flight, until the gate driver has been cleared)

Arming (run = true while OFF or TRACK) takes the latest parameters, then
probes the rotor: at rest it identifies R and L if asked and starts; turning,
it initialises the observer from the probe, tracks it for
CONTROL_SETTLE_S, then runs.

In flight (the flight_override parameter): once RUN has been locked for
takeoff_s without a break, no limit stops the motor until run goes false (a
zero throttle or the command timeout). A bus overvoltage does not trip, and
the drive's phase overcurrent trip switches the outputs off only until the
step's output. A stall,
or a probe over its current, starts the motor again from a probe, as at an
arm (without new parameters, and below the minimum bus voltage too); a gate
driver fault shuts the bridge down only until the supervisor has cleared it
(it does so at once in flight), then starts again the same way. Each is
reported in the telemetry (flight_fault) instead of latching a fault, and
the supervisor does not derate for temperature.

Constant time. Every control step does the same work whatever the state:
the observer update, the current loop, the outer loop, the lock test and a
word of telemetry run at every step (with zero inputs while the bridge is
off, and their results used only where the state needs them). PROBE,
IDENTIFY and BEEP put their own output in place of the current loop's, at no
more cost. What the state changes is a few assignments: the parameters
are derived in the main loop (taking them is a pointer), the probe and the
identifier keep running sums, so that their last step costs about what any
other does, and every time limit is a step count worked out at init.
*/

enum control_state_t : uint8_t {
    CONTROL_OFF = 0,
    CONTROL_TRACK = 1,
    CONTROL_PROBE = 2,
    CONTROL_IDENTIFY = 3,
    CONTROL_RUN = 4,
    CONTROL_STOP = 5,
    CONTROL_BEEP = 6,
    CONTROL_FAULT = 7
};


/* Fault codes, reported in NodeStatus vendor_specific_status_code */
#define CONTROL_FAULT_PHASE_OVERCURRENT 0x5001u  /* drive: a phase sample over the trip */
#define CONTROL_FAULT_VBUS_OVERVOLTAGE 0x5002u   /* bus above the board's trip */
#define CONTROL_FAULT_STALL 0x5003u              /* the observer mostly unlocked for the start time */
#define CONTROL_FAULT_IDENTIFY 0x5004u           /* R/L out of range, or no current in range */
#define CONTROL_FAULT_TURNING 0x5005u            /* identification asked for a turning rotor */
#define CONTROL_FAULT_PROBE 0x5006u              /* probe current over twice the limit in a period */
/* Gate driver faults: drv8305.h (0x1000-0x3FFF), and 0x6001 for a DRV8302 FAULT */


/* Board limits and timing, fixed at start-up */
struct control_limits_t {
    float t_s;                  /* control period */
    float pwm_period_s;         /* PWM period: t_s is a whole number of these */
    float vbus_trip_v;          /* bus above this latches a fault */
    float vbus_min_v;           /* not armed below this */
    float max_modulation;       /* largest |v| / Vbus the drive applies while
                                   still sampling the currents */
    bool can_coast;             /* the bridge can be switched off with the rotor free */
    float probe_max_a;          /* a probe stops at this current */
    float probe_still_a;        /* a probe current change below this: at rest */
    struct identifier_limits_t identify;
};


/* Motor and control parameters (configuration.h), taken at each arm */
struct control_params_t {
    float rs_r;              /* used unless identify is set */
    float ls_h;
    float kv_rpm_per_v;      /* initial phi */
    uint32_t num_poles;
    float max_current_a;
    float max_voltage_v;
    float accel_voltage_v;   /* start-up current is accel_voltage_v / rs_r */
    float bandwidth_hz;      /* outer loop; current loop 10x, observer 3x */
    float gain;              /* voltage-mode gain, multiplies 1 / rs_r */
    float braking_frac;      /* braking current limit / max_current_a */
    bool reverse;            /* mirror the direction of rotation */
    bool identify;           /* measure R and L at this arm */
    bool flight_override;    /* past takeoff, no limit stops the motor */
    float takeoff_s;         /* takeoff: RUN locked for this long */
};


/* From the supervisor, read at every step */
struct control_command_t {
    uint32_t serial;         /* the supervisor's count of commands: telemetry
                                echoes the last one the core took */
    float throttle;          /* -1 .. 1: fraction of min(max_voltage_v, Vbus) */
    bool run;                /* armed: a non-zero throttle, not timed out */
    bool track;              /* follow the rotor while disarmed (enumeration) */
    bool park;               /* disarmed: bridge off even where the board cannot
                                coast (TRACK at rest goes to OFF), for a flash
                                write */
    uint32_t beep_count;     /* a change starts a beep */
    float beep_frequency_hz;
    float beep_duration_s;
    float current_scale;     /* derating: motor and braking current limits */
    float regen_start_v;     /* braking derates from here, to zero 10 % above
                                (the core applies it each step: protection.h) */
    float regen_slope_per_v; /* 10 / regen_start_v, 0 to brake without limit */
    uint32_t external_fault; /* gate driver fault from the supervisor, 0 if none */
};


/*
To the supervisor, every CONTROL_TELEMETRY_S, put a word per step
(WordPublisher) so that it costs every step the same. The averages are over
the last period; the other fields are as they were at the step that put
them, and a field is never older than one listed before it, so the state is
never older than the command it was seen with, and identification results
never older than their count. Whole words only, in this order (the core's
telemetry_word_ follows it). The core puts the sums and their count;
read_telemetry, in the main loop, divides.
*/
struct control_telemetry_t {
    uint32_t command_serial;      /* serial of the last command the core took */
    uint32_t identify_count;      /* successful identifications since start */
    float identified_rs_r;
    float identified_ls_h;
    uint32_t params_revision;     /* revision of the parameters in use */
    uint32_t phi_locked_steps;    /* steps run locked since the last arm */
    uint32_t steps;               /* control steps since start */
    uint32_t fault;               /* latched fault code, 0 if none */
    /* One word: */
    enum control_state_t state;
    bool armed;                   /* running, or on the way (probe, identify) */
    bool bridge_on;
    bool locked;                  /* the observer is tracking (not forced) */
    /* One word: */
    bool stationary;              /* the rotor is at rest, as far as is known */
    int8_t direction;             /* commanded rotation (motor frame), 0 if none */
    bool reverse;                 /* the direction parameter in use: the
                                     throttle's frame is the motor's mirrored */
    bool in_flight;               /* past takeoff with the flight override */
    float angle_rad;              /* electrical, in the motor's frame */
    float phi_v_s_per_rad;
    float omega_rad_per_s;        /* electrical, in the motor's frame (the
                                     stationary frame of the phases); the
                                     observer's, smooth already */
    float i_ref_a;
    float vbus_v;                 /* the drive's, lightly filtered */
    /* Averages over the period: */
    uint32_t average_steps;       /* the steps they are over */
    float i_dq_a[2];
    float v_dq_v[2];
    float power_w;                /* real power into the motor; negative regenerates */
    /*
    The last fault the flight override did not latch (low 16 bits), and
    how many since the arm (high 16, saturating); 0 if none
    */
    uint32_t flight_fault;
};

/* The telemetry period, and how many words it is */
#define CONTROL_TELEMETRY_S 0.01f
#define CONTROL_TELEMETRY_WORDS 22u

/*
Constants derived from the parameters (MotorControl::derive, in the main
loop), and the part that depends on R and L again after identification
(derive_rl, in the control interrupt: two divisions)
*/
struct control_config_t {
    float rs_r, ls_h, phi0_v_s_per_rad;
    float accel_current_a, max_current_a, braking_current_a;
    float stop_current_a;         /* STOP brakes at this, within the limit */
    float max_voltage_v, accel_voltage_v;
    float gain;
    float inv_r_gain;             /* gain / R */
    float w_c;                    /* current loop bandwidth, rad/s */
    float inv_t;                  /* 1 / T */
    float outer_lpf;              /* outer loop low-pass per step */
    uint32_t takeoff_steps;       /* RUN locked this long: in flight (or never) */
    struct current_loop_config_t current;
    struct observer_config_t observer;
};


/* A bank of parameters: what an arm takes */
struct control_setup_t {
    struct control_params_t params;
    struct control_config_t config;
    uint32_t revision;
};


/* Drive layer interface: one sample per control period */
struct drive_sample_t {
    float i_ab_a[2];       /* phase current at the sample instant */
    float vbus_v;          /* bus voltage, lightly filtered */
    uint32_t fault;        /* fault found by the drive at this sample, 0 if none */
    bool bridge_ready;     /* the bridge has been on for the whole last period */
};


enum drive_bridge_t : uint8_t {
    DRIVE_BRIDGE_OFF = 0,      /* outputs off; the rotor coasts where the board can */
    DRIVE_BRIDGE_ON = 1,
    DRIVE_BRIDGE_SHUTDOWN = 2  /* fault: off, and the gate driver disabled */
};


struct drive_output_t {
    float v_ab_v[2];       /* voltage for the next period */
    float i_ab_a[2];       /* expected current over it, for dead-time compensation */
    enum drive_bridge_t bridge;
};


/* Tuning constants (electrical rad/s, seconds, volts, amps) */
#define CONTROL_FORCE_RAD_PER_S float(2.0 * M_PI)  /* slowest forced advance */
#define CONTROL_LOCK_EMF_V 0.4f     /* the observer takes over above this back-EMF */
#define CONTROL_STALL_S 2.0f        /* RUN unlocked this much more than locked: stall fault */
#define CONTROL_STOP_TIMEOUT_S 3.0f /* braking for longer: coast */
#define CONTROL_STOP_EMF_V 0.25f    /* and lets go below: braking (STOP, reversing) ends */
#define CONTROL_SETTLE_S 0.01f      /* tracking after a probe before running */
#define CONTROL_PROBE_STEPS 8u      /* probe length, in control periods */
#define CONTROL_PROBE_MAX_STEPS 32u /* and for a rotor too slow to show its direction in it */
#define CONTROL_PROBE_TURN_RAD 0.15f /* rotation between the halves that shows it */
#define CONTROL_PROBE_TRIES 3u      /* inconsistent probes before assuming rest */
#define CONTROL_FAULT_HOLD_S 0.1f   /* a fault stays at least this long */


class MotorControl {
public:
    void init(const struct control_limits_t& limits);

    /*
    Control interrupt, one control period in two parts. step: this sample's
    output (the fault checks, the current loop at the observer's predicted
    angle), which the drive writes before the next update event; finish,
    after the drive has written it: the supervisor's command, the observer
    update, the lock test, the outer loop, the state's decisions for the
    next step and a word of telemetry. Call finish after every step.
    */
    void step(const struct drive_sample_t& in, struct drive_output_t& out);
    void finish(void);

    /*
    Main loop. set_params derives the constants (the divisions) into the
    bank the core is not using and offers it; the core takes it at the next
    arm, or at once while the bridge is off. Never waits.
    */
    void set_params(const struct control_params_t& params, uint32_t revision);
    void set_command(const struct control_command_t& command) {
        command_.write(command);
    }
    /*
    The last telemetry published, its averages divided out; false, with `out`
    part written, if a publish came part way through the copy (read again).
    Never waits.
    */
    bool read_telemetry(struct control_telemetry_t& out) const;
    /* Changes with every telemetry published */
    uint32_t telemetry_sequence(void) const { return telemetry_.sequence(); }

    /*
    The telemetry's fields as they are now, all at once, with the averages
    of the last period that ended: for the host tests, which check the core
    step by step. Not for the main loop, which would race the interrupt.
    */
    struct control_telemetry_t snapshot(void) const;

    /*
    The constants for a set of parameters and R, L (main loop, and the
    tests); derive_rl redoes the part that depends on R and L, with two
    divisions (the control interrupt, after identification).
    */
    static void derive(const struct control_params_t& params, float rs_r,
                       float ls_h, const struct control_limits_t& limits,
                       struct control_config_t& out);
    static void derive_rl(struct control_config_t& config, float rs_r,
                          float ls_h);

private:
    enum probe_result_t : uint8_t {
        PROBE_STILL = 0,
        PROBE_TURNING,
        PROBE_UNKNOWN        /* inconsistent: try again */
    };

    enum purpose_t : uint8_t {
        PURPOSE_RUN = 0,     /* armed */
        PURPOSE_TRACK,       /* tracking while disarmed */
        PURPOSE_BEEP
    };

    /* What a state does at every step (motor_control.cpp, kModes) */
    struct mode_t {
        float observed;      /* 1: its samples feed the observer */
        float forced;        /* 1: the angle is forced until locked */
        float adapt;         /* 1: phi adapts while locked */
        enum drive_bridge_t bridge;
        float on;            /* 1 if the bridge is on */
        bool foc;            /* the current loop's output, else special_step_ */
        bool audio;          /* the beeps on v_q */
    };
    static const struct mode_t kModes[8];

    static float clampf_(float x, float lo, float hi);
    static float signf_(float x);
    static uint32_t bits_(float x);
    void use_setup_(uint32_t bank);
    bool take_setup_(void);
    void enter_(enum control_state_t state);
    void enter_off_(void);
    void enter_fault_(uint32_t code);
    void take_off_(void);
    void land_(void);
    bool trusted_(void) const { return !params_->identify || identified_; }
    void arm_(void);
    void disarmed_(void);
    void begin_probe_(enum purpose_t purpose);
    enum drive_bridge_t special_step_(const float i_ab[2], bool ready,
                                      float out_v_ab[2], float out_i_ab[2]);
    void probe_step_(const float i_ab[2], bool ready);
    void probe_emf_(float out_e[2], uint32_t j, uint32_t k) const;
    void probe_done_(enum probe_result_t result, float theta, float omega,
                     float phi);
    void begin_run_(void);
    void fault_check_(uint32_t drive_fault, float vbus);
    void foc_output_(const float i_ab[2], float vbus, float i_ref,
                     float audio_v, float out_v_ab[2], float out_i_ab[2]);
    float run_reference_(float drive_limit, float brake_limit) const;
    float stop_reference_(float brake_limit) const;
    void reverse_(float drive_limit, float brake_limit);
    bool lock_test_(void) const;
    bool slow_(void) const;
    void audio_update_(void);
    float audio_step_(void);
    bool armed_(void) const;
    bool bridge_on_(void) const;
    void telemetry_step_(void);
    void telemetry_restart_(void);
    uint32_t telemetry_word_(uint32_t k) const;
    uint32_t state_word_(void) const;
    uint32_t flags_word_(void) const;

    struct control_limits_t limits_;
    const struct control_params_t* params_;
    struct control_config_t* config_;
    uint32_t params_revision_;
    float mirror_;               /* -1 with params reverse, else 1 */

    const struct control_command_t* cmd_;   /* command_'s front, from this step */

    RotorObserver observer_;
    CurrentController current_;

    enum control_state_t state_;
    enum purpose_t purpose_;
    uint32_t fault_;
    uint32_t drive_fault_;       /* the drive's, at this step */
    uint32_t steps_;
    uint32_t state_since_;       /* steps_ when the state was entered */
    uint32_t probe_holdoff_;     /* steps until another probe is allowed */
    float direction_;            /* +1, -1, or 0 (no direction: tracking) */
    bool locked_;
    bool stationary_;
    bool identified_;            /* config_ R/L measured since the last arm */
    bool have_params_;
    bool in_flight_;             /* past takeoff with the flight override */

    /* Time limits in steps, from limits_.t_s */
    uint32_t settle_steps_, stall_steps_, stop_steps_, fault_hold_steps_;
    uint32_t probe_holdoff_steps_;

    float i_ref_a_;              /* the current for the next step */
    float vbus_v_;               /* this step's bus voltage, for finish */
    float vbus_trip_v_;          /* limits_.vbus_trip_v, or never in flight */
    float lead_s_;               /* sample to the middle of its output: 3T/2 - P/2 */
    float v_weight_;             /* P / 2T: the last output's share of a period */

    /* The observer update the step leaves to finish */
    bool observe_;               /* false if the step reset the observer */
    const struct mode_t* observe_mode_;   /* the step's state's */
    float observe_i_ab_[2];
    float i_dq_a_[2];            /* this sample's, at the angle the current loop used */
    float observe_v_ab_[2];
    float v_last_[2];            /* voltage output last step (core frame) */
    float v_prev_[2];            /* and the step before */

    /* Audio (beeps): a square wave on v_q, or on v_d at rest */
    uint32_t beep_count_seen_;
    uint32_t audio_steps_;
    uint32_t audio_phase_;       /* 2^32 to the turn */
    uint32_t audio_turn_step_;
    float audio_v_;

    uint32_t unlocked_steps_;    /* the stall count: RUN steps unlocked less locked */
    uint32_t phi_locked_steps_;
    uint32_t flight_steps_;      /* RUN locked without a break, to takeoff */
    uint32_t flight_fault_;      /* telemetry flight_fault */
    uint32_t identify_count_;
    float identified_rs_r_, identified_ls_h_;

    /*
    Telemetry: sums over the period into one bank while the words of the
    last period are put from the other; the period restarts when the state
    or the fault changes, so the supervisor sees that within
    CONTROL_TELEMETRY_WORDS steps.
    */
    struct telemetry_sums_t {
        float i_d, i_q, v_d, v_q, power;
        uint32_t count;          /* written when the period ends */
    };
    struct telemetry_sums_t sums_[2];
    uint32_t sums_bank_;         /* the bank summing now */
    uint32_t tel_step_;          /* steps into the period */
    uint32_t tel_end_;           /* its length, or 0 to end it at this step */
    uint32_t tel_period_;        /* steps in a period */

    /*
    The large and the rarely used, after the rest: the control step reaches
    the members it uses at every step within VLDR's offset from this
    (1020 bytes), with no address arithmetic.

    Parameter banks: the core uses setup_[setup_active_]; the main loop
    fills the other and offers it through setup_pending_ (1 + its index),
    withdrawing an offer the core has not taken before it writes again. Only
    the core changes setup_active_, only when it takes an offer.
    */
    struct control_setup_t setup_[2];
    volatile uint32_t setup_active_;
    volatile uint32_t setup_pending_;

    Mailbox<struct control_command_t> command_;
    WordPublisher<struct control_telemetry_t> telemetry_;
    MotorIdentifier identifier_;

    /*
    Probe: the start point and up to CONTROL_PROBE_MAX_STEPS samples, with
    their running sums, so that the back-EMF over any span is a few
    operations
    */
    float probe_i_[CONTROL_PROBE_MAX_STEPS + 1u][2];
    float probe_sum_[CONTROL_PROBE_MAX_STEPS + 2u][2];   /* [m + 1]: to m */
    uint32_t probe_count_;
    uint32_t probe_length_;      /* CONTROL_PROBE_STEPS, or the longest */
    uint32_t probe_tries_;       /* inconsistent probes in a row */
};
