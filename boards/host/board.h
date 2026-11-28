// Board configuration for the host unit tests: the S2740VC values of the constants that the
// portable control code reads from the board configuration header.
#pragma once

#define PE_TEST_CYCLES 64.0f
#define PE_START_FREQ_HZ 2812.5f
#define PE_MIN_V_V float(1.0/8.0)
#define PE_START_V_V 0.25f
#define PE_MAX_V_V 4.0f
#define PE_MIN_I_A 0.5f
#define PE_MAX_I_A 6.0f

#define BOARD_PHASE_CURRENT_TRIP_A 70.0f
#define BOARD_VBUS_TRIP_V 32.0f
#define BOARD_VBUS_REGEN_MAX_V 27.0f
#define BOARD_TEMP_DERATE_START_DEGC 90.0f
#define BOARD_TEMP_DERATE_END_DEGC 110.0f
#define BOARD_TEMP_DERATE_FLOOR 0.25f
