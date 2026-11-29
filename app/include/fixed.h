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

#include <cstddef>
#include <cstdint>
#include <cfloat>
#include <cmath>


#ifndef M_PI
#define M_PI 3.141592653589793f
#endif


/* sin(pi x) for x in [-1, 1], to about 0.001 */
inline float __attribute__((always_inline)) sin_half_turns(float x) {
    const float Q = 3.1f;
    const float P = 3.6f;
    const float y = x - x * std::abs(x);
    return y * (Q + P * std::abs(y));
}


inline void __attribute__((always_inline))
sin_cos(
    float& sinx,
    float& cosx,
    float x /* x must be in the range [-pi, pi] */
) {
    x *= float(1.0 / M_PI);
    sinx = sin_half_turns(x);

    /* Calculate the cosine */
    x += 0.5f;
    if (x > 1.0f) {
        x -= 2.0f;
    }
    cosx = sin_half_turns(x);
}


inline float __attribute__((always_inline)) __VSQRTF(float x) {
#if defined(__arm__)
    float result;
    asm ("vsqrt.f32 %0, %1" : "=w" (result) : "w" (x) );
    return result;
#else
    return std::sqrt(x);
#endif
}


/*
atan2 to about 0.005 rad, for the rare paths (the rotor probe), not the
control step.
*/
inline float fast_atan2(float y, float x) {
    const float ax = std::abs(x), ay = std::abs(y);
    const float mx = ax > ay ? ax : ay;
    const float mn = ax > ay ? ay : ax;
    if (mx == 0.0f) {
        return 0.0f;
    }
    const float a = mn / mx;
    const float s = a * a;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    if (ay > ax) {
        r = float(M_PI / 2.0) - r;
    }
    if (x < 0.0f) {
        r = float(M_PI) - r;
    }
    return y < 0.0f ? -r : r;
}
