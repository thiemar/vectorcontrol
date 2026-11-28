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

#include "drv8305.h"


/*
ProfiCNC JC-ESC 1.0: drive strength 1000/1250 mA for 880 ns; 3-input PWM,
88 ns dead time, 1.75 us VDS blanking and deglitch; current sense lines
clamped to 3V3; 500 ns shunt blanking, 20 V/V gain; VDS overcurrent at
1175 mV with latched shutdown (the value the code has always written; the
original comment described 511 mV, about 50 A through 10 milliohms).
*/
inline constexpr struct drv8305_settings_t drv8305_jcesc_1_0_settings = {
    DRV8305_TDRIVE_880ns | DRV8305_IDRIVEN_1250mA | DRV8305_IDRIVEP_1000mA,
    DRV8305_TDRIVE_880ns | DRV8305_IDRIVEN_1250mA | DRV8305_IDRIVEP_1000mA,
    DRV8305_PWM_3IN | DRV8305_DEADTIME_88ns | DRV8305_TBLANK_1p75us |
        DRV8305_TVDS_1p75us,
    DRV8305_SNS_CLAMP_EN,
    DRV8305_CS_BLANK_500ns | DRV8305_GAIN_CS3_20VpV | DRV8305_GAIN_CS2_20VpV |
        DRV8305_GAIN_CS1_20VpV,
    DRV8305_VDS_THRES_1175mV | DRV8305_VDS_MODE_SHDN
};
