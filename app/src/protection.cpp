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

#include <cstdint>
#include <cstring>
#include <algorithm>
#include <limits>
#include "protection.h"


float protection_regen_start_v(
    float boot_vbus_v,
    const struct protection_limits_t& limits
) {
    /*
    Regenerative braking can push current back into the source. Start
    limiting it at the bus voltage seen at boot, so a battery that is not
    full is protected too, but never above the board's rating.
    */
    return std::min(boot_vbus_v, limits.vbus_regen_max_v);
}


float protection_regen_slope_per_v(float regen_start_v) {
    return regen_start_v > 0.0f ? 10.0f / regen_start_v :
                                  std::numeric_limits<float>::max();
}


float protection_braking_scale(float vbus_v, float regen_start_v) {
    float excess;

    if (!(regen_start_v > 0.0f)) {
        return 0.0f;
    }
    if (vbus_v <= regen_start_v) {
        return 1.0f;
    }

    excess = (vbus_v - regen_start_v) / regen_start_v;
    return std::max(0.0f, std::min(1.0f, 1.0f - 10.0f * excess));
}


/*
Bit test, because the firmware is built with -ffast-math, which lets the
compiler drop x != x and std::isnan.
*/
static bool protection_is_nan_(float x) {
    uint32_t bits;

    std::memcpy(&bits, &x, sizeof(bits));
    return (bits & 0x7FFFFFFFu) > 0x7F800000u;
}


float protection_temperature_scale(
    float temp_degc,
    const struct protection_limits_t& limits
) {
    float frac;

    /*
    A reading that is not a number is no measurement: keep the full limits,
    as without temperature derating, rather than pass a NaN to the current
    limits.
    */
    if (protection_is_nan_(temp_degc) ||
            temp_degc <= limits.temp_derate_start_degc) {
        return 1.0f;
    }
    if (temp_degc >= limits.temp_derate_end_degc) {
        return limits.temp_derate_floor;
    }

    frac = (temp_degc - limits.temp_derate_start_degc) /
           (limits.temp_derate_end_degc - limits.temp_derate_start_degc);
    return 1.0f - frac * (1.0f - limits.temp_derate_floor);
}
