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


/*
The power stage drive: TIM1's PWM, the ADC's phase current and bus voltage
samples, and the control interrupt that runs the control core. One
implementation per chip family (app/chip/stm32f302/drive.cpp,
app/chip/stm32f446/drive.cpp), parameterised by the board's constants
(boards/<board>/board.h) and its gate driver hooks (power_stage.h).

Timing. TIM1 counts centre-aligned; its update event (UEV) comes every
BOARD_CONTROL_DIV PWM periods, at the counter's trough, and loads the duties
written in the last control step. The ADC samples the shunts once every PWM
period near the peak, the middle of the low-side window, at a point the last
step chose from its duties (preloaded with them, so a sample always matches
the duties in force). The control interrupt runs at the end of every sample:

  1. the phase currents, offset-corrected in hardware, the phase with the
     highest duty rebuilt from the other two (three shunts), and the bus
     voltage, filtered;
  2. the phase overcurrent trip where the board defines one (every sample);
  3. only if the timer's update flag is set (the first sample after a UEV,
     so once per control period, whatever the interrupt's run time: review
     issue 11): MotorControl::step, then the bridge state, then the duties
     from the output voltage with the per-phase dead-time correction
     (svm.h) and the next sample point;
  4. MotorControl::finish: the observer, outer loop and telemetry, none of
     which changes the duties just written.

The duties must be written before the next UEV, T - P/2 after the sample
(T the control period, P the PWM period), less the conversion time: about
14 us with one step per PWM period at 31.25 kHz. Steps 1-3 are the
deadline path; step 4 only has to finish before the next sample. A step
whose duties are written after the UEV is an overrun: they load one period
late. The drive counts them (checked before step 4), and the longest
interrupt in cycles. Outside RUN, TRACK and STOP the duties are the zero
vector or the identifier's test voltage, and an occasional overrun there
(the end of a probe or of an identification test, taking parameters at an
arm) repeats the last period's duties, which those states allow for.
*/


/* The board's limits and timing for the control core */
void drive_limits(struct control_limits_t& out);

/*
Start the timer and ADC with the bridge off, wake the gate driver and
configure it (board_gate_init), measure the current sense offsets (4096
samples each), then run `core` from the control interrupt.
*/
void drive_start(MotorControl& core);

/* Bridge off now, from any context (fault handlers, a restart) */
void drive_emergency_off(void);

/*
Main loop, once a millisecond: the MCU temperature from a slow ADC
conversion, filtered (about 64 ms)
*/
float drive_temperature_degc(void);

/*
0 while the gate driver is disabled or waking up; otherwise a number that
changes each time it is enabled (a gate driver that may lose its settings
while disabled is configured again after each wake: board.cpp)
*/
uint32_t drive_gate_awake(void);

/* Control periods whose interrupt overran */
uint32_t drive_overruns(void);

/* The longest control interrupt since start, in CPU cycles */
uint32_t drive_cycles_max(void);
