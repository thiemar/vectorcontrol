// Review issue 4: bus voltage, regeneration and temperature limits, and the per-sample phase
// overcurrent check used by the S2740VC ADC interrupt.
#include <initializer_list>
#include <limits>

#include "check.hpp"
#include "protection.h"

namespace {

const protection_limits_t kLimits = PROTECTION_LIMITS_FROM_BOARD;

void regen_start_is_capped_by_the_board_rating()
{
    // Boot at 16.8 V (4S full): derating starts there, as before
    CHECK_NEAR(protection_regen_start_v(16.8f, kLimits), 16.8f, 1e-6);
    // Boot from a supply above the rating: the board limit wins (the old code used whatever
    // the bus read at boot)
    CHECK_NEAR(protection_regen_start_v(30.0f, kLimits), 27.0f, 1e-6);
}

void braking_derates_to_zero_ten_percent_above_start()
{
    CHECK_NEAR(protection_braking_scale(16.0f, 20.0f), 1.0f, 1e-6);
    CHECK_NEAR(protection_braking_scale(20.0f, 20.0f), 1.0f, 1e-6);
    CHECK_NEAR(protection_braking_scale(21.0f, 20.0f), 0.5f, 1e-5);
    CHECK_NEAR(protection_braking_scale(22.0f, 20.0f), 0.0f, 1e-5);
    CHECK_NEAR(protection_braking_scale(30.0f, 20.0f), 0.0f, 1e-6);
    // No valid start voltage yet: no braking
    CHECK_NEAR(protection_braking_scale(16.0f, 0.0f), 0.0f, 1e-6);

    // The core's form, with the slope worked out once, agrees
    for (float start : {0.0f, -1.0f, 12.0f, 20.0f, 33.0f}) {
        const float k = protection_regen_slope_per_v(start);
        for (float v = 6.0f; v < 40.0f; v += 0.25f) {
            CHECK_NEAR(protection_braking_scale_at(v, start, k), protection_braking_scale(v, start),
                       1e-5);
        }
    }
}

void temperature_derates_linearly_to_the_floor()
{
    CHECK_NEAR(protection_temperature_scale(25.0f, kLimits), 1.0f, 1e-6);
    CHECK_NEAR(protection_temperature_scale(90.0f, kLimits), 1.0f, 1e-6);
    CHECK_NEAR(protection_temperature_scale(100.0f, kLimits), 0.625f, 1e-5);
    CHECK_NEAR(protection_temperature_scale(110.0f, kLimits), 0.25f, 1e-6);
    CHECK_NEAR(protection_temperature_scale(150.0f, kLimits), 0.25f, 1e-6);
}

void temperature_nan_or_unit_floor_keeps_the_full_limit()
{
    // A NaN reading is no measurement: the limits stay whole instead of becoming NaN
    const float nan = std::numeric_limits<float>::quiet_NaN();
    CHECK_NEAR(protection_temperature_scale(nan, kLimits), 1.0f, 1e-6);

    // A floor of 1 (PX4ESC 1.6, whose reading is not a temperature) never derates
    protection_limits_t off = kLimits;
    off.temp_derate_floor = 1.0f;
    for (float t : {25.0f, 100.0f, 110.0f, 1000.0f, std::numeric_limits<float>::infinity(),
                    -std::numeric_limits<float>::infinity(), nan}) {
        CHECK_NEAR(protection_temperature_scale(t, off), 1.0f, 1e-6);
    }
}

void phase_overcurrent_checks_all_three_phases()
{
    const float trip = 70.0f;
    CHECK(!protection_phase_overcurrent(40.0f, -20.0f, trip));
    CHECK(protection_phase_overcurrent(71.0f, 0.0f, trip));
    CHECK(protection_phase_overcurrent(0.0f, -71.0f, trip));
    // Phase C is -(A + B): 40 + 40 = 80 A in C, though A and B are each below the trip
    CHECK(protection_phase_overcurrent(40.0f, 40.0f, trip));

    const int32_t trip_lsb = 1737;
    CHECK(!protection_phase_overcurrent_lsb(1000, -900, trip_lsb));
    CHECK(protection_phase_overcurrent_lsb(1738, 0, trip_lsb));
    CHECK(protection_phase_overcurrent_lsb(-1738, 0, trip_lsb));
    CHECK(protection_phase_overcurrent_lsb(1000, 1000, trip_lsb));
    // A saturated sample (12-bit signed full scale) always trips
    CHECK(protection_phase_overcurrent_lsb(2047, -2047, trip_lsb));
}

}  // namespace

TEST_MAIN({
    regen_start_is_capped_by_the_board_rating();
    braking_derates_to_zero_ten_percent_above_start();
    temperature_derates_linearly_to_the_floor();
    temperature_nan_or_unit_floor_keeps_the_full_limit();
    phase_overcurrent_checks_all_three_phases();
})
