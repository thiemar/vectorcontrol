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


/*
The throttle, from esc.RawCommand to the control core's run and throttle
(motor_control.h). A non-zero value arms and runs the motor; zero stops it
at once (review issue 3: it used to mean "no command", so the last voltage
stayed applied until the timeout); a value not refreshed for
COMMAND_TIMEOUT_MS stops it too. Negative values run the other way.
*/
#define COMMAND_TIMEOUT_MS 500u


class ThrottleCommand {
public:
    void reset(void) {
        active_ = false;
        throttle_ = 0.0f;
        last_ms_ = 0u;
    }

    /* A RawCommand value addressed to this ESC: -8192 .. 8191 */
    void receive(int16_t raw, uint32_t now_ms);

    /* Every main loop iteration, received or not */
    void update(uint32_t now_ms);

    bool run(void) const { return active_; }
    /* -1 .. 1: the fraction of the lower of mot_v_max and the bus voltage */
    float throttle(void) const { return active_ ? throttle_ : 0.0f; }

private:
    bool active_ = false;
    float throttle_ = 0.0f;
    uint32_t last_ms_ = 0u;
};
