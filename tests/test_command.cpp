// The throttle (command.h). Review issue 3: a zero RawCommand used to be treated as "no
// command", so the last nonzero voltage stayed applied until the 500 ms throttle timeout. Zero
// now stops the motor at once; a stale command times out.
#include "check.hpp"
#include "command.h"

namespace {

void zero_stops_at_once()
{
    ThrottleCommand c;
    c.reset();
    c.receive(4096, 1000u);
    c.update(1000u);
    CHECK(c.run());
    c.receive(0, 1002u);
    c.update(1002u);
    CHECK(!c.run());
    CHECK(c.throttle() == 0.0f);
}

void scaling_covers_both_directions()
{
    ThrottleCommand c;
    c.reset();
    c.receive(8191, 0u);
    CHECK_NEAR(c.throttle(), 1.0f, 1e-7);
    c.receive(-8192, 0u);
    CHECK_NEAR(c.throttle(), -1.0f, 1e-7);
    c.receive(4096, 0u);
    CHECK_NEAR(c.throttle(), 4096.0 / 8191.0, 1e-7);
    c.receive(-1, 0u);
    CHECK(c.run());
    CHECK(c.throttle() < 0.0f);
}

void stale_commands_time_out_after_500_ms()
{
    ThrottleCommand c;
    c.reset();
    c.receive(2000, 1000u);
    c.update(1500u);
    CHECK(c.run());
    c.update(1501u);
    CHECK(!c.run());
    CHECK(c.throttle() == 0.0f);
    // A fresh command runs again
    c.receive(2000, 1600u);
    c.update(1600u);
    CHECK(c.run());
}

void timeout_survives_the_millisecond_counter_wrapping()
{
    ThrottleCommand c;
    c.reset();
    c.receive(2000, 0xFFFFFF00u);
    c.update(0x00000010u);  // 272 ms later
    CHECK(c.run());
    c.update(0x00000200u);  // 768 ms later
    CHECK(!c.run());
}

// RawCommand every 2 ms at half throttle, then the flight controller sends zero (disarm): the
// motor must stop on the first zero, not 500 ms later
void disarm_sequence_stops_on_the_first_zero()
{
    ThrottleCommand c;
    c.reset();
    uint32_t stop_time = 0u;
    bool was_running = false;
    for (uint32_t t = 0u; t < 2000u; t++) {
        if (t % 2u == 0u) {
            c.receive(t < 1000u ? 4096 : 0, t);
        }
        c.update(t);
        if (was_running && !c.run() && !stop_time) {
            stop_time = t;
        }
        was_running = c.run();
    }
    CHECK(stop_time == 1000u);
}

}  // namespace

TEST_MAIN({
    zero_stops_at_once();
    scaling_covers_both_directions();
    stale_commands_time_out_after_500_ms();
    timeout_survives_the_millisecond_counter_wrapping();
    disarm_sequence_stops_on_the_first_zero();
})
