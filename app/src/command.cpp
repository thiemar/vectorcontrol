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

#include "command.h"


void ThrottleCommand::receive(int16_t raw, uint32_t now_ms) {
    last_ms_ = now_ms;
    if (raw == 0) {
        active_ = false;
        throttle_ = 0.0f;
    } else {
        active_ = true;
        throttle_ = raw > 0 ? float(raw) * float(1.0 / 8191.0) :
                              float(raw) * float(1.0 / 8192.0);
    }
}


void ThrottleCommand::update(uint32_t now_ms) {
    if (active_ && now_ms - last_ms_ > COMMAND_TIMEOUT_MS) {
        active_ = false;
        throttle_ = 0.0f;
    }
}
