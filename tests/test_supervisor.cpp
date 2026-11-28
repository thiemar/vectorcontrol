// The supervisor (supervisor.h) with the parameters, the control core and a simulated motor and
// drive, run as main.cpp runs them: online parameter changes taken at the next arm,
// identification written back and saved, Kv learned, flash writes only with the bridge off
// (review issue 19), gate driver faults latched and warnings only reported (review issue 18),
// derating and the throttle timeout.
#include <cmath>
#include <cstdint>

#include "check.hpp"
#include "host_support.h"
#include "motor_sim.hpp"
#include "supervisor.h"

using namespace vectorcontrol::test;

namespace {

const protection_limits_t kProtection = PROTECTION_LIMITS_FROM_BOARD;

struct EraseStorage {
    EraseStorage() { erase_param_storage(); }
};

// The board's main loop around the core: the supervisor each millisecond, RawCommand at 200 Hz
// while a throttle is set, the supervisor's flash and gate requests carried out
struct Board {
    EraseStorage erase;
    MotorSim m;
    DriveSim d;
    Configuration config;
    Supervisor sup;
    supervisor_input_t in{};
    supervisor_output_t out{};
    uint32_t last_ms = 0u;
    bool sending = false;
    int16_t raw = 0;
    int clears = 0;
    bool clear_ends_fault = false;   // the gate driver's fault goes with a clear
    int writes_with_bridge_on = 0;
    supervisor_reply_t reply = SUPERVISOR_REPLY_NONE;

    explicit Board(const control_limits_t& l = test_limits()) : d(l)
    {
        m.hold_speed = false;
        m.measurement_noise_a = 0.02;
        in.temperature_degc = 30.0f;
        sup.init(config, d.core, d.limits, kProtection, 0u);
    }

    // The motor's true values, so a test can skip identification
    void set_motor_params(bool identify = false)
    {
        CHECK(config.set_param_value_by_name("mot_rs", float(m.r_ohm)));
        CHECK(config.set_param_value_by_name("mot_ls", float(m.l_h)));
        CHECK(config.set_param_value_by_name("mot_kv", 909.0f));
        CHECK(config.set_param_value_by_name("mot_ident", identify ? 1.0f : 0.0f));
    }

    void throttle(float x)
    {
        raw = int16_t(std::lround(x * 8191.0f));
        sending = true;
        in.throttle_received = true;
        in.throttle_raw = raw;
    }
    void silence() { sending = false; }

    void step()
    {
        d.step(m);
        const uint32_t now = uint32_t(d.t * 1000.0);
        if (now == last_ms) {
            return;
        }
        last_ms = now;
        if (sending && now % 5u == 0u) {
            in.throttle_received = true;
            in.throttle_raw = raw;
        }
        in.now_ms = now;
        out = sup.update(in);
        in.throttle_received = false;
        in.beep_received = false;
        if (out.clear_gate_faults) {
            clears++;
            if (clear_ends_fault) {
                in.gate.fault = 0u;
            }
        }
        if (out.write_params) {
            if (d.out.bridge == DRIVE_BRIDGE_ON || sup.telemetry().bridge_on) {
                writes_with_bridge_on++;
            }
            if (out.erase_params) {
                config.reset_params();
            }
            config.write_params();
        }
        if (out.flash_reply != SUPERVISOR_REPLY_NONE) {
            reply = out.flash_reply;
            in.flash_request = SUPERVISOR_FLASH_NONE;
        }
    }
    void run(double seconds)
    {
        const int n = int(seconds / double(d.limits.t_s) + 0.5);
        for (int k = 0; k < n; k++) {
            step();
        }
    }
    template <typename F>
    bool run_until(F done, double seconds)
    {
        const int n = int(seconds / double(d.limits.t_s) + 0.5);
        for (int k = 0; k < n && !done(); k++) {
            step();
        }
        return done();
    }
    const control_telemetry_t& tel() const { return sup.telemetry(); }
    bool running_locked() const { return tel().state == CONTROL_RUN && tel().locked; }
    bool off() const { return tel().state == CONTROL_OFF && !tel().armed; }
};

void identification_is_written_back_and_saved_once_disarmed()
{
    Board b;
    b.run(0.01);
    CHECK(b.config.get_param_value_by_index(PARAM_MOTOR_IDENTIFY) == 1.0f);
    b.throttle(0.3f);
    CHECK(b.run_until([&] { return b.running_locked(); }, 1.5));
    CHECK(b.tel().identify_count == 1u);
    CHECK(b.config.get_param_value_by_index(PARAM_MOTOR_IDENTIFY) == 0.0f);
    CHECK_NEAR(b.config.get_param_value_by_index(PARAM_MOTOR_RS), b.m.r_ohm, 0.05 * b.m.r_ohm);
    CHECK_NEAR(b.config.get_param_value_by_index(PARAM_MOTOR_LS), b.m.l_h, 0.25 * b.m.l_h);
    // Not while the motor runs
    b.run(0.3);
    CHECK(param_storage_writes == 0);

    // Kv from the flux linkage after a second or more locked, written at disarm
    b.run(1.0);
    b.throttle(0.0f);
    CHECK(b.run_until([&] { return b.off() && param_storage_writes > 0; }, 4.0));
    CHECK(param_storage_writes == 1);
    CHECK(b.writes_with_bridge_on == 0);
    // 60 / (2 pi phi pole_pairs) = 909 rpm/V
    CHECK_NEAR(b.config.get_param_value_by_index(PARAM_MOTOR_KV), 909.0, 45.0);
    {
        Configuration reloaded;
        CHECK(reloaded.get_param_value_by_index(PARAM_MOTOR_IDENTIFY) == 0.0f);
        CHECK(reloaded.get_param_value_by_index(PARAM_MOTOR_RS) ==
              b.config.get_param_value_by_index(PARAM_MOTOR_RS));
    }
    b.run(0.1);
    CHECK(param_storage_writes == 1);
}

void parameter_changes_apply_at_the_next_arm()
{
    Board b;
    b.set_motor_params();
    b.throttle(0.3f);
    CHECK(b.run_until([&] { return b.running_locked(); }, 1.0));
    b.run(0.3);
    const uint32_t first = b.config.revision();
    CHECK(b.tel().params_revision == first);
    CHECK(b.m.omega_rad_per_s > 1000.0);

    // Reversing the direction while running changes nothing until the motor is re-armed
    CHECK(b.config.set_param_value_by_name("ctl_dir", 1.0f));
    CHECK(b.config.revision() != first);
    b.run(0.3);
    CHECK(b.tel().params_revision == first);
    CHECK(b.running_locked());
    CHECK(b.m.omega_rad_per_s > 1000.0);

    b.throttle(0.0f);
    CHECK(b.run_until([&] { return !b.tel().armed; }, 4.0));
    b.run(0.05);
    b.throttle(0.3f);
    b.run(2.0);
    CHECK(b.tel().params_revision == b.config.revision());
    CHECK(b.tel().state == CONTROL_RUN);
    CHECK(b.m.omega_rad_per_s < -1000.0);
    // The core reports the motor's frame; the status messages the throttle's
    CHECK(b.tel().omega_rad_per_s < -1000.0f);
    CHECK(b.sup.esc_state().angular_velocity_rad_per_s > 1000.0f);
}

void save_is_refused_while_armed_and_done_once_disarmed()
{
    Board b;
    b.set_motor_params();
    b.throttle(0.3f);
    CHECK(b.run_until([&] { return b.running_locked(); }, 1.0));
    b.in.flash_request = SUPERVISOR_FLASH_SAVE;
    b.run(0.002);
    CHECK(b.reply == SUPERVISOR_REPLY_REFUSED);
    CHECK(param_storage_writes == 0);

    b.throttle(0.0f);
    CHECK(b.run_until([&] { return b.off(); }, 4.0));
    b.reply = SUPERVISOR_REPLY_NONE;
    b.in.flash_request = SUPERVISOR_FLASH_ERASE;
    CHECK(b.run_until([&] { return b.reply != SUPERVISOR_REPLY_NONE; }, 0.05));
    CHECK(b.reply == SUPERVISOR_REPLY_OK);
    CHECK(param_storage_writes == 1);
    CHECK(b.writes_with_bridge_on == 0);
    // Erased: the defaults, mot_ident among them
    CHECK(b.config.get_param_value_by_index(PARAM_MOTOR_IDENTIFY) == 1.0f);
}

void a_board_that_cannot_coast_parks_for_a_save()
{
    Board b(test_limits(32e-6f, 16e-6f, false));
    b.set_motor_params();
    // At rest, disarmed: the bridge is on at zero current
    CHECK(b.run_until([&] { return b.tel().state == CONTROL_TRACK; }, 0.1));
    b.run(0.02);
    CHECK(b.tel().bridge_on);
    b.in.flash_request = SUPERVISOR_FLASH_SAVE;
    CHECK(b.run_until([&] { return b.reply != SUPERVISOR_REPLY_NONE; }, 0.1));
    CHECK(b.reply == SUPERVISOR_REPLY_OK);
    CHECK(param_storage_writes == 1);
    CHECK(b.writes_with_bridge_on == 0);
    // And back to tracking
    CHECK(b.run_until([&] { return b.tel().state == CONTROL_TRACK && b.tel().bridge_on; }, 0.1));

    // Turning, the bridge must stay on (off would short the windings): refused after 200 ms
    b.m.hold_speed = true;
    b.m.omega_rad_per_s = 1500.0;
    b.run(0.1);
    CHECK(b.tel().locked);
    b.reply = SUPERVISOR_REPLY_NONE;
    b.in.flash_request = SUPERVISOR_FLASH_SAVE;
    CHECK(b.run_until([&] { return b.reply != SUPERVISOR_REPLY_NONE; }, 0.3));
    CHECK(b.reply == SUPERVISOR_REPLY_REFUSED);
    CHECK(param_storage_writes == 1);
    CHECK(b.tel().bridge_on);
}

void gate_faults_latch_and_warnings_do_not()
{
    Board b;
    b.set_motor_params();
    b.throttle(0.3f);
    CHECK(b.run_until([&] { return b.running_locked(); }, 1.0));

    // A warning: reported, the motor keeps running
    b.in.gate.warning = 0x4002u;
    b.run(0.05);
    CHECK(b.running_locked());
    CHECK(b.sup.esc_state().warning == 0x4002u);
    CHECK(b.sup.esc_state().fault == 0u);
    b.in.gate.warning = 0u;

    // A fault: the bridge off, latched with the gate driver's code
    b.in.gate.fault = 0x1004u;
    b.run(0.005);
    CHECK(b.tel().state == CONTROL_FAULT);
    CHECK(b.tel().fault == 0x1004u);
    CHECK(!b.tel().bridge_on);
    // No clear attempts while the throttle still asks to run
    b.run(0.3);
    CHECK(b.clears == 0);
    CHECK(b.tel().state == CONTROL_FAULT);

    // Disarmed: clears every 100 ms while the gate driver still reports it
    b.throttle(0.0f);
    b.run(0.5);
    CHECK(b.clears >= 4 && b.clears <= 6);
    CHECK(b.tel().state == CONTROL_FAULT);
    // Cleared: released, and the motor runs again
    b.in.gate.fault = 0u;
    CHECK(b.run_until([&] { return b.tel().state == CONTROL_OFF; }, 0.5));
    CHECK(b.tel().fault == 0u);
    b.throttle(0.3f);
    CHECK(b.run_until([&] { return b.running_locked(); }, 2.0));
}

// ctl_flight_override: in flight no derating, and a gate driver fault cleared at once; each
// limit ignored is reported until the next arm
void in_flight_gate_faults_clear_at_once_and_nothing_derates()
{
    Board b;
    b.set_motor_params();
    CHECK(b.config.set_param_value_by_name("ctl_flight_override", 1.0f));
    CHECK(b.config.set_param_value_by_name("ctl_takeoff_s", 0.2f));
    b.throttle(0.3f);
    CHECK(b.run_until([&] { return b.tel().in_flight; }, 2.0));
    CHECK(b.running_locked());

    b.in.temperature_degc = 100.0f;
    b.run(0.01);
    CHECK(b.sup.command().current_scale == 1.0f);
    CHECK(b.sup.esc_state().overridden == SUPERVISOR_OVERRIDE_TEMPERATURE);
    CHECK(b.sup.esc_state().warning == 0u);
    b.in.temperature_degc = 30.0f;

    b.clear_ends_fault = true;
    b.in.gate.fault = 0x1004u;
    CHECK(b.run_until([&] { return b.clears > 0; }, 0.05));
    CHECK(b.clears == 1);
    CHECK(b.sup.esc_state().overridden == 0x1004u);
    CHECK(b.sup.esc_state().fault == 0u);
    CHECK(b.run_until([&] { return b.running_locked(); }, 0.5));
    CHECK(b.tel().in_flight);
    CHECK(b.sup.esc_state().overridden == 0x1004u);

    // Landed: derating again, and the record kept until the next arm
    b.throttle(0.0f);
    CHECK(b.run_until([&] { return !b.tel().in_flight; }, 0.1));
    b.in.temperature_degc = 100.0f;
    b.run(0.01);
    CHECK(b.sup.command().current_scale < 1.0f);
    CHECK(b.sup.esc_state().overridden == 0x1004u);
    b.in.temperature_degc = 30.0f;
    b.throttle(0.3f);
    b.run(0.01);
    CHECK(b.sup.esc_state().overridden == 0u);
}

// The supervisor never waits on the core's telemetry, and finds a control interrupt that has
// stopped publishing it; a flash write (which stalls everything) is not taken for one
void a_stopped_control_interrupt_is_found()
{
    Board b;
    b.set_motor_params();
    b.run(0.2);
    CHECK(!b.out.control_stalled);
    CHECK(b.tel().state == CONTROL_OFF);

    // A save: the update after the write sees a long gap, as a flash erase gives
    b.in.flash_request = SUPERVISOR_FLASH_SAVE;
    CHECK(b.run_until([&] { return b.out.write_params; }, 0.5));
    b.in.flash_request = SUPERVISOR_FLASH_NONE;
    b.in.now_ms += 400u;
    b.out = b.sup.update(b.in);
    CHECK(!b.out.control_stalled);

    // The core stops: the main loop carries on, and says so once the telemetry is too old
    uint32_t stalled_after = 0u;
    for (uint32_t ms = 1u; ms <= 200u && !stalled_after; ms++) {
        b.in.now_ms++;
        b.out = b.sup.update(b.in);
        if (b.out.control_stalled) {
            stalled_after = ms;
        }
    }
    CHECK(stalled_after > SUPERVISOR_TELEMETRY_TIMEOUT_MS - 10u);
    CHECK(stalled_after <= SUPERVISOR_TELEMETRY_TIMEOUT_MS + 1u);
}

void derating_and_the_throttle_timeout()
{
    Board b;
    b.set_motor_params();
    b.in.temperature_degc = 100.0f;
    b.run(0.005);
    CHECK_NEAR(b.sup.command().current_scale, 0.625, 1e-4);
    CHECK(b.sup.esc_state().warning == SUPERVISOR_WARNING_DERATED);
    b.in.temperature_degc = 30.0f;
    b.run(0.005);
    CHECK(b.sup.esc_state().warning == 0u);

    b.throttle(0.3f);
    CHECK(b.run_until([&] { return b.running_locked(); }, 1.0));
    // The flight controller goes quiet: stopped 500 ms after its last command
    b.silence();
    const double t0 = b.d.t;
    CHECK(b.run_until([&] { return !b.sup.command().run; }, 1.0));
    CHECK(b.d.t - t0 > 0.49 && b.d.t - t0 < 0.51);
}

}  // namespace

TEST_MAIN({
    identification_is_written_back_and_saved_once_disarmed();
    parameter_changes_apply_at_the_next_arm();
    save_is_refused_while_armed_and_done_once_disarmed();
    a_board_that_cannot_coast_parks_for_a_save();
    gate_faults_latch_and_warnings_do_not();
    derating_and_the_throttle_timeout();
    in_flight_gate_faults_clear_at_once_and_nothing_derates();
    a_stopped_control_interrupt_is_found();
})
