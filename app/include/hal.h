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

#include <cstddef>
#include <cstdint>


/*
System services for the main loop, the same on every board: start-up, the
millisecond clock, the cycle counter, the unique ID, the watchdog and
restarts; and the parameter storage (configuration.h). The power stage is
the chip drive's (drive.h) and the board's (power_stage.h).
*/


/*
Clocks and pins (board_init), the cycle counter, the millisecond clock, and
CAN at `can_bitrate` with its receive interrupts (can.h). Interrupts are
enabled on return.
*/
void hal_init(uint32_t can_bitrate);

/* Milliseconds since hal_init (SysTick), wrapping */
uint32_t hal_time_ms(void);

/* Core clock cycles (DWT CYCCNT), wrapping */
static inline uint32_t hal_cycles(void) {
    return *(volatile const uint32_t*)0xE0001004u;
}

/* The MCU's 96-bit unique ID, zero-padded to DroneCAN's 16 bytes */
void hal_unique_id(uint8_t out[16]);

/* Start the independent watchdog; kick it from the main loop */
void hal_watchdog_start(void);
void hal_watchdog_kick(void);

/* Bridge off, then a system reset */
void __attribute__((noreturn)) hal_restart(void);

/* Bridge off and wait for the watchdog (fault handlers, failed checks) */
extern "C" void __attribute__((noreturn)) hal_fault_stop(void);
