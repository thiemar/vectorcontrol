/*
Copyright (C) 2014-2015 Thiemar Pty Ltd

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

/*
Board protection limits. Each board configuration header defines:

BOARD_VBUS_TRIP_V             bus voltage above this latches a fault
BOARD_VBUS_REGEN_MAX_V        regenerative braking derates from the lower of
                              this and the bus voltage at boot, reaching zero
                              10 % higher
BOARD_TEMP_DERATE_START_DEGC  current limit starts derating here
BOARD_TEMP_DERATE_END_DEGC    current limit reaches its floor here
BOARD_TEMP_DERATE_FLOOR       fraction of the current limit left at and above
                              BOARD_TEMP_DERATE_END_DEGC

Boards without hardware overcurrent protection (S2740VC) also define
BOARD_PHASE_CURRENT_TRIP_A: the chip drive checks every phase current sample
against it and switches the bridge off at once (CONTROL_FAULT_PHASE_OVERCURRENT,
motor_control.h).
*/
struct protection_limits_t {
  float vbus_trip_v;
  float vbus_regen_max_v;
  float temp_derate_start_degc;
  float temp_derate_end_degc;
  float temp_derate_floor;
};

// clang-format off
#define PROTECTION_LIMITS_FROM_BOARD                                        \
  {BOARD_VBUS_TRIP_V, BOARD_VBUS_REGEN_MAX_V, BOARD_TEMP_DERATE_START_DEGC, \
   BOARD_TEMP_DERATE_END_DEGC, BOARD_TEMP_DERATE_FLOOR}
// clang-format on

/*
True if any phase current exceeds the trip level. The third phase is
-(i_a + i_b) for a balanced (star or delta) load.
*/
inline bool protection_phase_overcurrent(float i_a_a, float i_b_a,
                                         float trip_a) {
  float i_c_a = -(i_a_a + i_b_a);
  return i_a_a > trip_a || i_a_a < -trip_a || i_b_a > trip_a ||
         i_b_a < -trip_a || i_c_a > trip_a || i_c_a < -trip_a;
}

/*
Integer version for the ADC interrupt: phase current samples in ADC counts,
trip level in the same units.
*/
inline bool protection_phase_overcurrent_lsb(int32_t i_a_lsb, int32_t i_b_lsb,
                                             int32_t trip_lsb) {
  int32_t i_c_lsb = -(i_a_lsb + i_b_lsb);
  return i_a_lsb > trip_lsb || i_a_lsb < -trip_lsb || i_b_lsb > trip_lsb ||
         i_b_lsb < -trip_lsb || i_c_lsb > trip_lsb || i_c_lsb < -trip_lsb;
}

/* Bus voltage at which regenerative braking starts to derate */
float protection_regen_start_v(float boot_vbus_v,
                               const struct protection_limits_t& limits);

/*
Fraction of the braking current allowed at this bus voltage: 1 up to
regen_start_v, falling linearly to 0 at 10 % above it.
*/
float protection_braking_scale(float vbus_v, float regen_start_v);

/*
The same, as the core applies it every step without a division: the
supervisor gives it regen_start_v and protection_regen_slope_per_v of it
(10 / regen_start_v, or the largest float if regen_start_v is not positive,
so that braking is not allowed).
*/
float protection_regen_slope_per_v(float regen_start_v);

static inline float protection_braking_scale_at(float vbus_v,
                                                float regen_start_v,
                                                float slope_per_v) {
  const float x = 1.0f - slope_per_v * (vbus_v - regen_start_v);
  return x >= 1.0f ? 1.0f : (x > 0.0f ? x : 0.0f);
}

/*
Fraction of the motor current limit allowed at this temperature: 1 up to the
derate start, falling linearly to the floor at the derate end. A NaN reading
gives 1, and a floor of 1 turns the derating off.
*/
float protection_temperature_scale(float temp_degc,
                                   const struct protection_limits_t& limits);
