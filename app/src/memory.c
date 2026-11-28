/*
Copyright (C) 2026 Thiemar Pty Ltd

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

#include <stddef.h>
#include <stdint.h>
#include <string.h>


/*
memcpy and memset for the firmware, in place of the byte loops the NuttX
layer had (arch/src/libc.c): a word at a time when the pointers are aligned,
four words to a loop. The main loop copies the core's telemetry and every CAN frame
with these, and -Os turns the larger struct copies into calls to them.
Built with -fno-tree-loop-distribute-patterns (firmware.cmake), so that the
compiler does not turn their loops back into calls to themselves.
*/

void* memcpy(void* restrict dst, const void* restrict src, size_t n) {
    uint8_t* d = (uint8_t*)dst;
    const uint8_t* s = (const uint8_t*)src;

    if ((((uintptr_t)d | (uintptr_t)s) & 3u) == 0u) {
        uint32_t* dw = (uint32_t*)d;
        const uint32_t* sw = (const uint32_t*)s;
        for (; n >= 16u; n -= 16u, dw += 4, sw += 4) {
            const uint32_t a = sw[0], b = sw[1], c = sw[2], e = sw[3];
            dw[0] = a;
            dw[1] = b;
            dw[2] = c;
            dw[3] = e;
        }
        for (; n >= 4u; n -= 4u) {
            *dw++ = *sw++;
        }
        d = (uint8_t*)dw;
        s = (const uint8_t*)sw;
    }
    while (n--) {
        *d++ = *s++;
    }
    return dst;
}


void* memset(void* dst, int value, size_t n) {
    uint8_t* d = (uint8_t*)dst;
    const uint8_t b = (uint8_t)value;

    if ((((uintptr_t)d) & 3u) == 0u) {
        uint32_t* dw = (uint32_t*)d;
        const uint32_t w = 0x01010101u * b;
        for (; n >= 16u; n -= 16u, dw += 4) {
            dw[0] = w;
            dw[1] = w;
            dw[2] = w;
            dw[3] = w;
        }
        for (; n >= 4u; n -= 4u) {
            *dw++ = w;
        }
        d = (uint8_t*)dw;
    }
    while (n--) {
        *d++ = b;
    }
    return dst;
}
