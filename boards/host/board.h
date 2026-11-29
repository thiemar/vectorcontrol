// Board configuration for the host tests: the S2740VC's protection limits
// (protection.h), for the tests that build a protection_limits_t from
// PROTECTION_LIMITS_FROM_BOARD. The portable code itself reads no board
// constants: the chip drive and main.cpp pass them in.
#pragma once

#define BOARD_VBUS_TRIP_V 32.0f
#define BOARD_VBUS_REGEN_MAX_V 27.0f
#define BOARD_TEMP_DERATE_START_DEGC 90.0f
#define BOARD_TEMP_DERATE_END_DEGC 110.0f
#define BOARD_TEMP_DERATE_FLOOR 0.25f
