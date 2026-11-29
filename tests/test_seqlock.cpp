// The mailbox and the word publisher between the control interrupt and the main loop
// (seqlock.h, review issue 17). A timer signal stands in for the interrupt: on one thread, like
// the single core, it runs to completion in the middle of whatever the "main loop" was doing,
// including part way through a write or a copy. No read may ever see a torn value, and no read
// waits.
#include <csignal>
#include <cstdint>
#include <cstring>
#include <sys/time.h>

#include "check.hpp"
#include "seqlock.h"

namespace {

// Large enough that a copy is often interrupted
struct Block {
    uint32_t v[64];
};

bool consistent(const Block& b)
{
    for (uint32_t k = 1; k < 64u; k++) {
        if (b.v[k] != b.v[0]) {
            return false;
        }
    }
    return true;
}

Block filled(uint32_t x)
{
    Block b;
    for (uint32_t k = 0; k < 64u; k++) {
        b.v[k] = x;
    }
    return b;
}

Mailbox<Block> g_to_isr;             // main loop writes, the "interrupt" reads in place
WordPublisher<Block> g_from_isr;     // the "interrupt" puts words, the main loop try_reads
volatile uint32_t g_isr_count = 0;
volatile uint32_t g_isr_new = 0;       // the interrupt saw a newer value than last time
volatile uint32_t g_isr_bad = 0;       // the interrupt saw a torn or older value (must stay 0)
volatile uint32_t g_isr_last = 0;
uint32_t g_isr_value = 1;
uint32_t g_isr_word = 0;

// A few words per tick, published once all 64 are out, as the core does its telemetry
void on_timer(int)
{
    const Block& b = g_to_isr.front();
    if (!consistent(b) || b.v[0] < g_isr_last) {
        g_isr_bad = g_isr_bad + 1u;
    }
    if (b.v[0] > g_isr_last) {
        g_isr_new = g_isr_new + 1u;
    }
    g_isr_last = b.v[0];
    for (uint32_t k = 0; k < 16u; k++) {
        g_from_isr.put(g_isr_word, g_isr_value);
        if (++g_isr_word == 64u) {
            g_isr_word = 0;
            g_from_isr.publish();
            g_isr_value++;
        }
    }
    g_isr_count = g_isr_count + 1u;
}

void no_torn_values_either_way()
{
    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_timer;
    sigemptyset(&sa.sa_mask);
    CHECK(sigaction(SIGALRM, &sa, nullptr) == 0);

    itimerval timer{};
    timer.it_interval.tv_usec = 50;
    timer.it_value.tv_usec = 50;
    CHECK(setitimer(ITIMER_REAL, &timer, nullptr) == 0);

    uint32_t main_bad = 0, main_retries = 0, x = 0, last_seen = 0;
    while (g_isr_count < 4000u) {
        g_to_isr.write(filled(++x));
        if (g_from_isr.sequence() == 0u) {
            continue;
        }
        Block b;
        if (!g_from_isr.try_read(b)) {
            main_retries++;
            continue;
        }
        if (!consistent(b) || b.v[0] < last_seen) {
            main_bad++;
        }
        last_seen = b.v[0];
    }

    timer = itimerval{};
    setitimer(ITIMER_REAL, &timer, nullptr);
    signal(SIGALRM, SIG_DFL);

    CHECK(main_bad == 0u);
    CHECK(g_isr_bad == 0u);
    // The test only means something if the interrupt did land inside the copies
    CHECK(g_isr_new > 1000u);
    CHECK(main_retries > 0u);
    CHECK(last_seen > 100u);
}

void the_mailbox_front_is_the_last_write()
{
    Mailbox<int> s;
    const uint32_t a = s.sequence();
    CHECK(s.front() == 0);
    s.write(3);
    CHECK(s.sequence() != a);
    CHECK(s.front() == 3);
    // The interrupt's last front is not written over by the next write, only by the one after
    const int* last = &s.front();
    s.write(4);
    CHECK(*last == 3 && s.front() == 4);
}

}  // namespace

void the_publisher_shows_only_whole_values()
{
    WordPublisher<Block> p;
    Block b = filled(7);
    CHECK(p.sequence() == 0u);
    CHECK(p.try_read(b));
    CHECK(consistent(b) && b.v[0] == 0u);     // nothing published yet: zeros
    for (uint32_t k = 0; k < 63u; k++) {
        p.put(k, 5u);
    }
    CHECK(p.try_read(b));
    CHECK(b.v[0] == 0u);                       // part put: still the old value
    p.put(63u, 5u);
    p.publish();
    CHECK(p.sequence() == 1u);
    CHECK(p.try_read(b));
    CHECK(consistent(b) && b.v[0] == 5u);
    for (uint32_t k = 0; k < 64u; k++) {
        p.put(k, 6u);
    }
    p.publish();
    CHECK(p.try_read(b));
    CHECK(consistent(b) && b.v[0] == 6u);
}

TEST_MAIN({
    the_mailbox_front_is_the_last_write();
    the_publisher_shows_only_whole_values();
    no_torn_values_either_way();
})
