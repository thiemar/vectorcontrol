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
Values passed between the control interrupt and the main loop. There is one
core, so a compiler barrier is all the ordering needed: the interrupt runs
to completion before the main loop resumes, and the main loop cannot run
while the interrupt does. Nothing here waits: a reader that finds a copy
torn says so, and keeps what it had.
*/
namespace seqlock_detail {

static inline void barrier(void) {
    std::atomic_signal_fence(std::memory_order_seq_cst);
}

}  // namespace seqlock_detail


/*
Main loop to interrupt (commands, parameters), one writer. The writer makes
the sequence number odd while it copies the value and even again afterwards;
the interrupt's try_read() refuses a copy that saw an odd number, or a
number that changed, and the interrupt keeps its previous value. It cannot
wait: the main loop cannot finish the write until the interrupt returns.
The copies are plain struct copies: in the interrupt's code (-O2) a few
load and store multiples, in the main loop's (-Os) calls to memcpy, which
goes a word at a time (app/src/memory.c; the NuttX layer's went a byte at a
time).
*/
template <typename T>
class Seqlock {
public:
    void write(const T& value) {
        const uint32_t seq = seq_;
        seq_ = seq + 1u;
        seqlock_detail::barrier();
        data_ = value;
        seqlock_detail::barrier();
        seq_ = seq + 2u;
    }

    /* False, and `out` unchanged, if the copy would be torn */
    bool try_read(T& out) const {
        const uint32_t seq = seq_;
        seqlock_detail::barrier();
        if (seq & 1u) {
            return false;
        }
        const T copy = data_;
        seqlock_detail::barrier();
        if (seq_ != seq) {
            return false;
        }
        out = copy;
        return true;
    }

    /* Even; changes on every write */
    uint32_t sequence(void) const { return seq_ & ~1u; }

private:
    volatile uint32_t seq_ = 0u;
    T data_{};
};


/*
Interrupt to main loop (telemetry), one writer, published a word at a time
so that publishing costs every control step the same: the interrupt puts
words into the back of two buffers over as many steps as it likes, then
publish() makes the back the front with one store. The main loop copies the
front; only a publish part way through its copy (one per telemetry period)
makes try_read() fail, and then the next try succeeds.
*/
template <typename T>
class WordPublisher {
    static_assert(sizeof(T) % 4u == 0u && alignof(T) >= 4u,
                  "a value made of whole, aligned words");
    typedef uint32_t __attribute__((__may_alias__)) word_t;

public:
    static constexpr uint32_t kWords = sizeof(T) / 4u;

    /* Interrupt: word k of the next value */
    void put(uint32_t k, uint32_t word) {
        back_[k] = word;
    }

    /* Interrupt: the words put since the last publish become the value */
    void publish(void) {
        seqlock_detail::barrier();
        const uint32_t seq = seq_ + 1u;
        seq_ = seq;
        back_ = buffers_[(seq + 1u) & 1u];
    }

    /* Main loop: false, and `out` part written, if a publish came in the copy */
    bool try_read(T& out) const {
        const uint32_t seq = seq_;
        seqlock_detail::barrier();
        word_t* dst = reinterpret_cast<word_t*>(&out);
        const volatile uint32_t* src = buffers_[seq & 1u];
        for (uint32_t k = 0u; k < kWords; k++) {
            dst[k] = src[k];
        }
        seqlock_detail::barrier();
        return seq_ == seq;
    }

    /* Changes on every publish; 0 until the first */
    uint32_t sequence(void) const { return seq_; }

private:
    volatile uint32_t seq_ = 0u;
    volatile uint32_t* back_ = buffers_[1];
    volatile uint32_t buffers_[2][kWords] = {};
};
