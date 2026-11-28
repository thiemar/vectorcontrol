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

#pragma once

#include <atomic>
#include <cstdint>


/*
A value passed between the control interrupt and the main loop, with one
writer. The writer makes the sequence number odd while it copies the value
and even again afterwards; a reader that sees an odd number, or a number that
changed while it copied, has a torn copy and drops it.

There is one core, so a compiler barrier is all the ordering needed: the
interrupt runs to completion before the main loop resumes, and the main loop
cannot run while the interrupt does.

- Main loop to interrupt (commands, parameters): the interrupt uses
  try_read() and keeps its previous copy if the main loop was part way
  through a write. It cannot wait, because the main loop cannot finish the
  write until the interrupt returns.
- Interrupt to main loop (telemetry): the main loop uses read(), which
  retries; an interrupt writes the whole value before the main loop resumes,
  so it retries at most once per interrupt.
*/
template <typename T>
class Seqlock {
public:
    void write(const T& value) {
        const uint32_t seq = seq_;
        seq_ = seq + 1u;
        barrier_();
        data_ = value;
        barrier_();
        seq_ = seq + 2u;
    }

    /* False, and `out` unchanged, if the copy would be torn */
    bool try_read(T& out) const {
        const uint32_t seq = seq_;
        barrier_();
        if (seq & 1u) {
            return false;
        }
        const T copy = data_;
        barrier_();
        if (seq_ != seq) {
            return false;
        }
        out = copy;
        return true;
    }

    T read(void) const {
        T value;
        while (!try_read(value)) {
        }
        return value;
    }

    /* Even; changes on every write */
    uint32_t sequence(void) const { return seq_ & ~1u; }

private:
    static void barrier_(void) {
        std::atomic_signal_fence(std::memory_order_seq_cst);
    }

    volatile uint32_t seq_ = 0u;
    T data_{};
};
