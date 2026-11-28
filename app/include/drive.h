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
implementation per chip family (app/src/stm32f30x/drive.cpp,
app/src/stm32f4/drive.cpp), parameterised by the board's constants
(boards/<board>/board.h) and its gate driver hooks (power_stage.h).

The control interrupt, at the top priority, once per control period
(BOARD_CONTROL_DIV PWM periods):

  1. the phase currents at the PWM peak after the timer's update event (the
     centre of the low-side window), offset-corrected in hardware, the phase
     with the highest duty rebuilt from the other two (three shunts);
  2. the phase overcurrent trip where the board defines one (every PWM
     period, before anything else);
  3. MotorControl::step;
  4. the bridge state, then the duties from the output voltage with the
     per-phase dead-time correction (svm.h), loaded at the next update.

The sample rate is held by the hardware, not by the interrupt's run time
(review issue 11). The drive reports the number of control periods whose
interrupt ran past the next update event.
*/


/* The board's limits and timing for the control core */
void drive_limits(struct control_limits_t& out);

/*
Start the timer and ADC with the bridge off, measure the current sense
offsets (4096 samples each), then run `core` from the control interrupt.
*/
void drive_start(MotorControl& core);

/* Bridge off now, from any context (fault handlers, a restart) */
void drive_emergency_off(void);

/* Main loop: the MCU temperature, filtered, from a slow ADC conversion */
float drive_temperature_degc(void);

/* Control periods whose interrupt overran */
uint32_t drive_overruns(void);
