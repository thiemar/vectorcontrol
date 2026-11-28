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
#include "supervisor.h"


/*
Board hooks for the power stage: implemented by each board
(boards/<board>/board.cpp) for what differs between boards with the same
chip, the gate driver above all. The chip drive (drive.h) calls
board_gate_enable from the control interrupt on bridge changes; the rest
run in the main loop.

The board's constants (boards/<board>/board.h):

  BOARD_PWM_FREQUENCY_HZ        PWM frequency
  BOARD_CONTROL_DIV             PWM periods per control period (1 or 2)
  BOARD_CURRENT_A_PER_V         phase current per volt at the ADC, about the
                                mid-scale reference (shunt and amplifier)
  BOARD_VBUS_V_PER_V            bus voltage per volt at the ADC (divider)
  BOARD_SHUNT_SETTLING_NS       settling after a low side turns on
  BOARD_DEAD_TIME_NS            dead time the timer inserts (complementary
                                outputs; 0 where the gate driver does it)
  BOARD_DEAD_TIME_COMP_NS       dead time the duties are corrected for (svm.h)
  BOARD_DEAD_TIME_BAND_A        current over which the correction ramps
  BOARD_CAN_COAST               the bridge off lets the rotor turn freely
  BOARD_GATE_WAKE_US            after board_gate_enable(true), the gate
                                driver switches only this much later
  BOARD_GATE_OFF_TO_COAST       the gate driver must be disabled to coast
                                (bridge off), not only its inputs held low
  BOARD_PHASE_CURRENT_TRIP_A    optional: a phase sample over this trips the
                                bridge off at once (boards without hardware
                                overcurrent protection)
  BOARD_PROBE_MAX_A, BOARD_PROBE_STILL_A, BOARD_IDENTIFY_*: control_limits_t
  BOARD_VBUS_TRIP_V, BOARD_VBUS_REGEN_MAX_V, BOARD_TEMP_*: protection.h
*/


/* Clocks and pins of the board's peripherals; before anything else */
void board_init(void);

/*
The gate driver's configuration (SPI registers, pins); returns 0, or a fault
code that latches until board_gate_clear succeeds
*/
uint32_t board_gate_init(void);

/*
Enable or disable the gate driver (EN_GATE). Called by the drive from the
control interrupt and from fault handlers, so it is a pin write and nothing
else. A board without the line does nothing.
*/
void board_gate_enable(bool on);

/* Latched faults and warnings: main loop, each millisecond */
void board_gate_poll(struct gate_status_t& out);

/* Clear the latched faults (disarmed, bridge off); main loop */
void board_gate_clear(void);


/* Fault codes of the board's own */
#define BOARD_FAULT_GATE_CONFIG 0x6002u   /* gate driver registers did not read back */
#define BOARD_FAULT_DRV8302 0x6001u       /* DRV8302 nFAULT */
