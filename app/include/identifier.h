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


/* The test signal limits, from the board (BOARD_IDENTIFY_* in board.h) */
struct identifier_limits_t {
    float start_frequency_hz;  /* first AC test; each next one is half */
    float min_voltage_v;
    float start_voltage_v;
    float max_voltage_v;
    float min_current_a;       /* current amplitude in each test */
    float max_current_a;
};


/*
Winding resistance and inductance, measured with the rotor at rest (review
issue 9 covers what was wrong before).

Four AC tests apply a voltage vector rotating at 2.8 kHz, 1.4 kHz, 703 Hz
and 352 Hz (for a 2812.5 Hz start), far too fast to turn the rotor, and
measure the fundamental of the current in the frame of the voltage's. The
discrete model the observer uses (identifier.cpp) relates the two exactly,
with the bridge's timing, and its imaginary part gives L; a voltage error in
phase with the current, such as what the dead-time compensation leaves,
moves the real part instead. L is the mean of the four, weighted by the
square of the frequency (the higher frequencies measure it best).

Two DC tests then apply V and 2 V along alpha. R is the change in voltage
over the change in current, so the dead-time voltage drop, which is about the
same at both currents, cancels (it biased the single low-voltage DC test).

Each test changes its voltage by a factor of two until its current is within
range, up to six times, and stops at once, halving the voltage, if any
single sample exceeds twice max_current_a. The AC tests take
[max(min_current_a, max_current_a / 4), max_current_a], so that the dead
time's error is small against the test voltage. The first DC test takes
[min_current_a, max_current_a / 2], so the second stays within the
overcurrent guard; at min_voltage_v it takes up to max_current_a (a
low-resistance motor: R down to min_voltage_v / max_current_a). At
max_voltage_v a test takes a quarter of min_current_a (a high-impedance
motor). A test that cannot get its current into range fails the
identification, as do R or L outside the parameter ranges, or
R T / L >= 0.5 (the current loop would be unstable).
*/
class MotorIdentifier {
public:
    /*
    Main context (MotorControl::init): every test's constants, so that a
    step of the test, and the step that ends one, cost about the same as any
    other (no sin_cos, one division at the end of a test)
    */
    void configure(float t_s, float pwm_period_s,
                   const struct identifier_limits_t& limits);
    void start(void);

    /*
    i_ab: this sample. Gives the voltage to apply next, and the current
    expected over it (for dead-time compensation).
    */
    void update(const float i_ab[2], float out_v_ab[2], float out_i_ab[2]);

    bool done(void) const { return phase_ == PHASE_DONE; }
    bool failed(void) const { return phase_ == PHASE_FAILED; }
    float rs_r(void) const { return rs_r_; }
    float ls_h(void) const { return ls_h_; }

    /* Result checks, shared with the parameter ranges (configuration.cpp) */
    static bool plausible(float rs_r, float ls_h, float t_s);

private:
    enum phase_t : uint8_t {
        PHASE_AC = 0,     /* tests 0-3 */
        PHASE_DC1,
        PHASE_DC2,
        PHASE_DONE,
        PHASE_FAILED
    };

    /* A test's constants: rotations of the voltage phasor, and its length */
    struct test_t {
        float step_s, step_c;    /* by the angle step d */
        float half_s, half_c;    /* by d / 2 */
        float lead_s, lead_c;    /* by d times the output's lead */
        float k_r, k_i;          /* the bridge's timing (end_test_) */
        float l_scale;           /* T / (2 sin(d / 2)) */
        uint32_t samples;
    };

    void begin_test_(void);
    void end_test_(void);
    void lower_or_fail_(bool high);
    void finish_(void);

    float t_s_;
    struct identifier_limits_t limits_;
    struct test_t tests_[5];     /* the four AC tests, then DC */
    float inv_counts_[5];        /* 1 / the samples each averages */
    float floor_a_;              /* an AC test's lowest current */

    enum phase_t phase_;
    uint8_t ac_index_;
    uint8_t retries_;
    uint32_t samples_;
    const struct test_t* test_;
    float inv_count_;

    float v_;
    float phasor_[2];        /* the voltage's direction: sin, cos */
    float inductance_[4];
    float dc_v_[2];
    float dc_i_[2];
    float acc_[2];           /* current in the voltage's frame, second half */

    float rs_r_;
    float ls_h_;
};
