// The control core (motor_control.h) on a simulated motor and drive: start-up, the observer,
// voltage-mode throttle, braking and reversing, catching a spinning rotor, stopping, faults,
// parameters taken at arming, and the disarmed bridge, at both PWM-to-control ratios.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <initializer_list>

#include "check.hpp"
#include "motor_sim.hpp"

using namespace vectorcontrol::test;

namespace {

// S2740VC timing (62.5 kHz PWM, a control step every two PWM periods), or one step per PWM
// period at 31.25 kHz (JC-ESC, miniquad)
control_limits_t limits_n(int n, bool can_coast = true)
{
    return n == 2 ? test_limits(32e-6f, 16e-6f, can_coast) : test_limits(32e-6f, 32e-6f, can_coast);
}

struct Rig {
    MotorSim m;
    DriveSim d;
    control_command_t c = idle_command();
    double peak_a = 0.0;

    explicit Rig(const control_limits_t& l = test_limits(), double noise_a = 0.05) : d(l)
    {
        m.hold_speed = false;
        m.measurement_noise_a = noise_a;
        d.core.set_params(test_params(m), 1u);
        d.core.set_command(c);
    }

    void command() { d.core.set_command(c); }
    void arm(float throttle)
    {
        c.throttle = throttle;
        c.run = true;
        command();
    }
    void disarm()
    {
        c.throttle = 0.0f;
        c.run = false;
        command();
    }
    void step()
    {
        d.step(m);
        peak_a = std::max(peak_a, m.current_amplitude_a());
    }
    void run(double seconds)
    {
        const int n = int(seconds / double(d.limits.t_s) + 0.5);
        for (int k = 0; k < n; k++) {
            step();
        }
    }
    // Runs until the core is in `state`, at most `seconds`
    bool run_until(control_state_t state, double seconds)
    {
        const int n = int(seconds / double(d.limits.t_s) + 0.5);
        for (int k = 0; k < n; k++) {
            if (d.tel().state == state) {
                return true;
            }
            step();
        }
        return d.tel().state == state;
    }
    control_telemetry_t tel() const { return d.tel(); }
    double angle_error() const { return std::fabs(angle_diff(tel().angle_rad, m.theta_rad)); }
};

// Running forward, the observer on the rotor
void check_running_forward(const Rig& r, double min_omega)
{
    const control_telemetry_t t = r.tel();
    CHECK(t.state == CONTROL_RUN);
    CHECK(t.locked);
    CHECK(t.fault == 0u);
    CHECK(r.m.omega_rad_per_s > min_omega);
    CHECK(r.angle_error() < 0.05);
    CHECK_NEAR(t.omega_rad_per_s, r.m.omega_rad_per_s, 0.01 * r.m.omega_rad_per_s + 5.0);
    CHECK(std::fabs(r.m.i_d()) < 0.5);
}

void starts_from_rest_at_any_rotor_angle()
{
    for (int n : {1, 2}) {
        for (double theta : {0.0, 1.5, 3.0, -1.5, -2.5}) {
            Rig r(limits_n(n));
            r.m.theta_rad = theta;
            r.run(0.002);
            CHECK(r.tel().state == CONTROL_OFF);
            r.arm(0.3f);
            // The forced start, until the observer locks, at the acceleration current
            // (mot_v_accel / R: 1 V / 0.12 ohm)
            double forced_peak = 0.0;
            for (int k = 0; k < int(0.3 / 32e-6); k++) {
                r.step();
                if (!r.tel().locked) {
                    forced_peak = std::max(forced_peak, r.m.current_amplitude_a());
                }
            }
            CHECK(forced_peak < 1.1 / 0.12);
            check_running_forward(r, 2000.0);
            // Then the voltage-mode loop: gain / R (v_sp - v_q), slewed at the
            // acceleration current around the setpoint
            CHECK(r.peak_a < 15.0);
        }
    }
}

void voltage_mode_gives_the_throttle_voltage()
{
    // Steady state: v_q settles where gain / R (v_sp - v_q) is the current the load takes
    Rig r;
    r.arm(0.3f);
    r.run(0.5);
    const control_telemetry_t t = r.tel();
    const double v_sp = 0.3 * std::min(14.8, 16.0);
    CHECK_NEAR(t.v_dq_v[1], v_sp - 0.12 * double(t.i_ref_a), 0.03);
    CHECK_NEAR(t.i_dq_a[1], t.i_ref_a, 0.1);
    // Real power into the motor, in the firmware's units
    CHECK_NEAR(t.power_w, 0.8660254 * double(t.v_dq_v[0] * t.i_dq_a[0] + t.v_dq_v[1] * t.i_dq_a[1]),
               0.01);
    CHECK(t.power_w > 0.0f);
}

void full_throttle_stays_within_the_limits()
{
    for (int n : {1, 2}) {
        Rig r(limits_n(n));
        r.arm(1.0f);
        double peak_v = 0.0;
        for (int k = 0; k < int(0.4 / 32e-6); k++) {
            r.step();
            peak_v = std::max(peak_v, double(std::hypot(r.d.out.v_ab_v[0], r.d.out.v_ab_v[1])));
        }
        check_running_forward(r, 6000.0);
        CHECK(r.peak_a < 40.0 * 1.05);
        CHECK(peak_v <= 0.95 * 16.0 + 1e-3);
    }
}

void braking_reaches_its_limit()
{
    // Review issue 6: braking used to settle at half the acceleration current
    for (float frac : {1.0f, 0.25f}) {
        Rig r;
        control_params_t p = test_params(r.m);
        p.braking_frac = frac;
        r.d.core.set_params(p, 2u);
        r.arm(1.0f);
        r.run(0.3);
        r.arm(0.05f);
        double lowest = 0.0;
        for (int k = 0; k < int(0.1 / 32e-6); k++) {
            r.step();
            lowest = std::min(lowest, double(r.tel().i_ref_a));
        }
        // At the limit (it can be short, as the rotor slows quickly)
        CHECK(lowest < -0.75 * 40.0 * double(frac));
        CHECK(lowest > -40.0 * double(frac) - 1e-3);
    }

    // Derating: the core derates braking from the bus voltage the supervisor gives it; a bus
    // 5 % over the regen start allows half
    Rig r;
    r.arm(1.0f);
    r.run(0.3);
    r.c.regen_start_v = r.d.vbus_v / 1.05f;
    r.c.regen_slope_per_v = protection_regen_slope_per_v(r.c.regen_start_v);
    r.arm(0.05f);
    double lowest = 0.0;
    for (int k = 0; k < int(0.1 / 32e-6); k++) {
        r.step();
        lowest = std::min(lowest, double(r.tel().i_ref_a));
    }
    CHECK(lowest < -0.9 * 20.0);
    CHECK(lowest > -20.0 - 1e-3);
}

void current_derating_scales_the_limit()
{
    Rig r;
    r.c.current_scale = 0.5f;
    r.arm(1.0f);
    r.run(0.3);
    CHECK(r.tel().state == CONTROL_RUN);
    CHECK(r.peak_a < 20.0 * 1.05);
}

void reverses_through_zero_speed()
{
    // Review issue 7: a negative throttle brakes, then starts the other way
    for (int n : {1, 2}) {
        Rig r(limits_n(n));
        r.arm(0.3f);
        r.run(0.3);
        CHECK(r.m.omega_rad_per_s > 2000.0);
        r.arm(-0.3f);
        r.run(1.0);
        const control_telemetry_t t = r.tel();
        CHECK(t.state == CONTROL_RUN);
        CHECK(t.locked);
        CHECK(t.direction == -1);
        CHECK(r.m.omega_rad_per_s < -2000.0);
        CHECK(r.angle_error() < 0.05);
        CHECK(std::fabs(r.m.i_d()) < 0.5);
        r.arm(0.3f);
        r.run(1.0);
        check_running_forward(r, 2000.0);
    }
}

void the_direction_parameter_mirrors_the_rotation()
{
    Rig r;
    control_params_t p = test_params(r.m);
    p.reverse = true;
    r.d.core.set_params(p, 2u);
    r.arm(0.3f);
    r.run(0.4);
    const control_telemetry_t t = r.tel();
    CHECK(t.state == CONTROL_RUN);
    CHECK(r.m.omega_rad_per_s < -2000.0);
    // Telemetry is in the motor's frame: the speed is negative, the direction reported -1
    CHECK_NEAR(t.omega_rad_per_s, r.m.omega_rad_per_s, 0.01 * std::fabs(r.m.omega_rad_per_s));
    CHECK(t.direction == -1);
    CHECK(r.angle_error() < 0.05);
}

void catches_a_spinning_rotor()
{
    for (double w : {300.0, 1500.0, 4000.0, 9000.0, -300.0, -1500.0, -4000.0, -9000.0}) {
        for (int n : {1, 2}) {
            Rig r(limits_n(n));
            r.m.hold_speed = true;
            r.m.omega_rad_per_s = w;
            r.m.theta_rad = 0.4;
            r.run(0.003);
            r.arm(0.3f);
            // The probe and the tracking that follows it, with the rotor still driven
            CHECK(r.run_until(CONTROL_RUN, 0.3));
            CHECK(r.angle_error() < 0.15);
            // The probe ends at probe_max_a (20 A); with the back-EMF near the bus the
            // current loop takes a little while to bring it down
            CHECK(r.peak_a < 2.25 * 20.0);
            // Let go: it brakes if need be and runs forward
            r.m.hold_speed = false;
            r.run(0.6);
            check_running_forward(r, 2000.0);
        }
    }
}

void a_slow_rotor_probe_finds_its_direction()
{
    // A slow rotor turns too little over a short probe for the direction to beat the current
    // noise, and a wrong direction puts the angle half a turn out: the probe runs longer
    for (double w : {250.0, -250.0, 400.0, -400.0}) {
        for (uint32_t seed : {1u, 2u, 3u, 4u, 5u, 6u}) {
            Rig r;
            r.m.noise_state = seed * 2654435761u;
            r.m.hold_speed = true;
            r.m.omega_rad_per_s = w;
            r.m.theta_rad = -1.0;
            r.run(0.002);
            r.arm(0.3f);
            CHECK(r.run_until(CONTROL_TRACK, 0.01));
            // The direction and the angle; the tracking that follows refines the speed
            CHECK(double(r.tel().omega_rad_per_s) * w > 0.0);
            CHECK_NEAR(r.tel().omega_rad_per_s, w, 0.4 * std::fabs(w));
            CHECK(r.angle_error() < 0.1);
        }
    }
}

void zero_throttle_stops_and_coasts()
{
    // Review issues 3 and 5: run off stops at once, and a stopped motor is not shorted
    Rig r;
    r.arm(0.5f);
    r.run(0.3);
    r.disarm();
    r.step();
    CHECK(r.tel().state == CONTROL_STOP);
    double worst_brake = 0.0;
    int n = 0;
    while (r.tel().state == CONTROL_STOP && n++ < int(4.0 / 32e-6)) {
        r.step();
        if (n > int(0.005 / 32e-6)) {
            worst_brake = std::max(worst_brake, std::fabs(r.m.i_q()));
        }
    }
    CHECK(r.tel().state == CONTROL_OFF);
    CHECK(!r.tel().bridge_on);
    CHECK(n * 32e-6 < 3.01);
    // Gentle: max(accel / 8, 0.5 A), with a little ripple
    CHECK(worst_brake < 1.04 + 0.5);
    r.run(0.05);
    CHECK(r.m.current_amplitude_a() == 0.0);
}

void a_disarmed_windmill_draws_no_current()
{
    // Coasting board: the bridge is off
    {
        Rig r(test_limits(32e-6f, 16e-6f, true));
        r.m.hold_speed = true;
        r.m.omega_rad_per_s = 6000.0;
        r.run(0.2);
        CHECK(r.tel().state == CONTROL_OFF);
        CHECK(r.peak_a == 0.0);
    }
    // A board that cannot coast tracks the rotor at zero current instead of shorting it
    for (double w : {700.0, 3000.0, -6000.0}) {
        Rig r(test_limits(32e-6f, 32e-6f, false));
        r.m.hold_speed = true;
        r.m.omega_rad_per_s = w;
        r.run(0.1);
        CHECK(r.tel().state == CONTROL_TRACK);
        CHECK(r.tel().locked);
        r.peak_a = 0.0;
        r.run(0.1);
        CHECK(r.peak_a < 1.0);
        CHECK(std::fabs(w) < 3000.0 || r.m.short_circuit_amplitude_a() > 25.0);
        CHECK_NEAR(r.tel().omega_rad_per_s, w, 0.01 * std::fabs(w));
        CHECK(r.angle_error() < 0.05);
        // Arming from tracking runs straight away
        r.m.hold_speed = false;
        r.arm(0.3f);
        r.step();
        r.step();
        CHECK(r.tel().state == CONTROL_RUN);
        r.run(0.6);
        check_running_forward(r, 2000.0);
    }
}

void a_held_rotor_stalls()
{
    Rig r;
    r.m.hold_speed = true;
    r.m.omega_rad_per_s = 0.0;
    r.arm(0.3f);
    CHECK(r.run_until(CONTROL_FAULT, 2.5));
    CHECK(r.tel().fault == CONTROL_FAULT_STALL);
    // Found after the step's output (finish): the bridge goes off from the next step
    r.step();
    CHECK(r.d.out.bridge == DRIVE_BRIDGE_SHUTDOWN);
    // Stays faulted while armed, clears once disarmed
    r.run(0.5);
    CHECK(r.tel().state == CONTROL_FAULT);
    r.disarm();
    CHECK(r.run_until(CONTROL_OFF, 0.2));
    CHECK(r.tel().fault == 0u);
}

// The bench S2740VC's motor as identified (0.162 ohm, 26.7 uH) at 2 V and 1 A from 8.88 V,
// Kv left at 1000, at 0.1 throttle (the 1 V acceleration voltage); then the motor as given
struct BenchCase {
    double l_h, r_ohm, dead_time_s;
    float max_current_a;
};

void bench_setup(Rig& r, const BenchCase& k)
{
    r.d.vbus_v = 8.88f;
    r.m.r_ohm = 0.162;
    r.m.l_h = 26.7e-6;
    control_params_t p = test_params(r.m);
    p.kv_rpm_per_v = 1000.0f;
    p.num_poles = 14u;
    p.max_voltage_v = 2.0f;
    p.max_current_a = k.max_current_a;
    r.d.core.set_params(p, 2u);
    r.m.l_h = k.l_h;
    r.m.r_ohm = k.r_ohm;
    r.d.dead_time_s = k.dead_time_s;
    r.d.compensate_dead_time = false;
}

void a_held_rotor_stalls_despite_model_errors()
{
    // Held, the forced start's speed estimate follows the model's errors alone, and the
    // lock test once took it at its word (w phi): an inductance above the identified one ran
    // it away to omega_max, locked within 0.02 s; a resistance above it, dead time or the
    // full 40 A let it cross the test for milliseconds at a time, each lock starting the
    // stall count again. The measured back-EMF stays well under the threshold.
    const BenchCase cases[] = {
        {35e-6, 0.162, 0.0, 1.0f},
        {26.7e-6, 0.2, 0.0, 1.0f},
        {26.7e-6, 0.162, 200e-9, 1.0f},
        {26.7e-6, 0.162, 0.0, 40.0f},
    };
    for (const BenchCase& k : cases) {
        Rig r;
        bench_setup(r, k);
        r.m.hold_speed = true;
        r.m.omega_rad_per_s = 0.0;
        r.arm(0.1f);
        bool ever_locked = false;
        for (int i = 0; i < int(2.1 / 32e-6) && r.tel().state != CONTROL_FAULT; i++) {
            r.step();
            ever_locked = ever_locked || r.tel().locked;
        }
        CHECK(r.tel().fault == CONTROL_FAULT_STALL);
        CHECK(!ever_locked);
    }
}

void a_poorly_followed_rotor_does_not_stall()
{
    // 200 ns of uncompensated dead time at 1 V: the observer follows the turning rotor
    // poorly and drops out of the lock now and then, more locked than not, so no stall
    Rig r;
    bench_setup(r, {26.7e-6, 0.162, 200e-9, 1.0f});
    r.m.phi_v_s_per_rad = 0.0017;
    r.arm(0.1f);
    r.run(3.0);
    CHECK(r.tel().fault == 0u);
    CHECK(r.tel().state == CONTROL_RUN);
    CHECK(r.m.omega_rad_per_s > 500.0);
}

void bus_overvoltage_faults_at_once()
{
    Rig r;
    r.arm(0.3f);
    r.run(0.2);
    r.d.vbus_v = 33.0f;
    r.step();
    CHECK(r.tel().state == CONTROL_FAULT);
    CHECK(r.tel().fault == CONTROL_FAULT_VBUS_OVERVOLTAGE);
    CHECK(r.d.out.bridge == DRIVE_BRIDGE_SHUTDOWN);
    r.disarm();
    r.run(0.3);
    CHECK(r.tel().state == CONTROL_FAULT);   // still over the trip
    r.d.vbus_v = 16.0f;
    CHECK(r.run_until(CONTROL_OFF, 0.01));
}

void drive_and_gate_driver_faults_latch()
{
    {
        Rig r;
        r.arm(0.3f);
        r.run(0.2);
        r.d.fault = CONTROL_FAULT_PHASE_OVERCURRENT;
        r.step();
        CHECK(r.tel().state == CONTROL_FAULT);
        CHECK(r.tel().fault == CONTROL_FAULT_PHASE_OVERCURRENT);
        r.run(0.2);
        CHECK(r.tel().state == CONTROL_FAULT);
        r.disarm();
        CHECK(r.run_until(CONTROL_OFF, 0.01));
    }
    {
        Rig r;
        r.arm(0.3f);
        r.run(0.2);
        r.c.external_fault = 0x1004u;
        r.command();
        // The command is read at the start of a step: an external fault shuts the
        // bridge in that step
        r.step();
        CHECK(r.d.out.bridge == DRIVE_BRIDGE_SHUTDOWN);
        r.step();
        CHECK(r.tel().fault == 0x1004u);
        CHECK(r.d.out.bridge == DRIVE_BRIDGE_SHUTDOWN);
        r.disarm();
        r.run(0.3);
        CHECK(r.tel().state == CONTROL_FAULT);   // the gate driver still reports it
        r.c.external_fault = 0u;
        r.command();
        CHECK(r.run_until(CONTROL_OFF, 0.01));
        // And it runs again
        r.arm(0.3f);
        r.run(0.4);
        CHECK(r.tel().state == CONTROL_RUN);
    }
}

// ctl_flight_override, with a short takeoff
void set_flight_override(Rig& r, float takeoff_s)
{
    control_params_t p = test_params(r.m);
    p.flight_override = true;
    p.takeoff_s = takeoff_s;
    r.d.core.set_params(p, 2u);
}

void before_takeoff_limits_still_apply()
{
    Rig r;
    set_flight_override(r, 0.3f);
    r.arm(0.3f);
    CHECK(r.run_until(CONTROL_RUN, 0.1));
    r.run(0.1);
    CHECK(r.tel().locked);
    CHECK(!r.tel().in_flight);
    r.d.vbus_v = 33.0f;
    r.step();
    CHECK(r.tel().state == CONTROL_FAULT);
    CHECK(r.tel().fault == CONTROL_FAULT_VBUS_OVERVOLTAGE);
    CHECK(r.tel().flight_fault == 0u);
}

void in_flight_no_limit_stops_the_motor()
{
    Rig r;
    set_flight_override(r, 0.2f);
    r.arm(0.3f);
    r.run(0.6);
    check_running_forward(r, 2000.0);
    CHECK(r.tel().in_flight);

    // The bus over its trip: carries on
    r.d.vbus_v = 33.0f;
    r.run(0.05);
    check_running_forward(r, 2000.0);
    r.d.vbus_v = 16.0f;

    // The drive's overcurrent trip: the outputs come back on at once
    r.d.fault = CONTROL_FAULT_PHASE_OVERCURRENT;
    r.step();
    CHECK(r.tel().state == CONTROL_RUN);
    CHECK(r.d.out.bridge == DRIVE_BRIDGE_ON);
    CHECK((r.tel().flight_fault & 0xFFFFu) == CONTROL_FAULT_PHASE_OVERCURRENT);
    CHECK((r.tel().flight_fault >> 16u) == 1u);
    r.run(0.05);
    check_running_forward(r, 2000.0);

    // A gate driver fault: shut down until it is cleared, then the turning rotor caught again
    r.c.external_fault = 0x1004u;
    r.command();
    r.step();
    CHECK(r.d.out.bridge == DRIVE_BRIDGE_SHUTDOWN);
    CHECK(r.tel().state == CONTROL_FAULT);
    CHECK(r.tel().fault == 0u);
    CHECK((r.tel().flight_fault & 0xFFFFu) == 0x1004u);
    r.run(0.02);
    CHECK(r.tel().state == CONTROL_FAULT);
    r.c.external_fault = 0u;
    r.command();
    CHECK(r.run_until(CONTROL_TRACK, 0.01));
    CHECK(r.run_until(CONTROL_RUN, 0.05));
    r.run(0.2);
    check_running_forward(r, 2000.0);
    CHECK(r.tel().in_flight);

    // A held rotor: no stall fault, started again and again until it turns
    r.m.hold_speed = true;
    r.m.omega_rad_per_s = 0.0;
    bool faulted = false;
    for (int k = 0; k < int(3.0 / 32e-6); k++) {
        r.step();
        faulted = faulted || r.tel().state == CONTROL_FAULT;
    }
    CHECK(!faulted);
    CHECK((r.tel().flight_fault & 0xFFFFu) == CONTROL_FAULT_STALL);
    r.m.hold_speed = false;
    r.run(1.0);
    check_running_forward(r, 2000.0);
    CHECK(r.tel().in_flight);

    // A zero throttle ends the flight: limits apply again
    r.disarm();
    r.step();
    CHECK(!r.tel().in_flight);
    r.d.vbus_v = 33.0f;
    r.step();
    CHECK(r.tel().state == CONTROL_FAULT);
    CHECK(r.tel().fault == CONTROL_FAULT_VBUS_OVERVOLTAGE);
}

void a_restart_in_flight_keeps_the_measured_r_and_l()
{
    Rig r;
    r.m.hold_speed = true;   // at rest
    control_params_t p = test_params(r.m, true);
    p.rs_r = 1e-3f;
    p.ls_h = 1e-3f;
    p.flight_override = true;
    p.takeoff_s = 0.2f;
    r.d.core.set_params(p, 5u);
    r.arm(0.3f);
    CHECK(r.run_until(CONTROL_IDENTIFY, 0.05));
    CHECK(r.run_until(CONTROL_RUN, 1.0));
    r.m.hold_speed = false;
    r.run(0.6);
    check_running_forward(r, 2000.0);
    CHECK(r.tel().in_flight);
    CHECK(r.tel().identify_count == 1u);

    // A restart in flight (here after a gate driver fault) catches the
    // turning rotor on the R and L this flight measured: no TURNING fault
    // for want of a measurement, no identification
    r.c.external_fault = 0x1004u;
    r.command();
    r.run(0.02);
    CHECK(r.tel().state == CONTROL_FAULT);
    r.c.external_fault = 0u;
    r.command();
    bool identifying = false;
    for (int k = 0; k < int(0.3 / 32e-6); k++) {
        r.step();
        identifying = identifying || r.tel().state == CONTROL_IDENTIFY;
    }
    CHECK(!identifying);
    CHECK((r.tel().flight_fault & 0xFFFFu) == 0x1004u);
    CHECK((r.tel().flight_fault >> 16u) == 1u);
    check_running_forward(r, 2000.0);
    CHECK(r.tel().identify_count == 1u);
    CHECK(r.tel().in_flight);
}

void does_not_arm_below_the_minimum_bus_voltage()
{
    Rig r;
    r.d.vbus_v = 5.0f;
    r.arm(0.3f);
    r.run(0.1);
    CHECK(r.tel().state == CONTROL_OFF);
    CHECK(r.peak_a == 0.0);
    r.d.vbus_v = 12.0f;
    r.run(0.3);
    CHECK(r.tel().state == CONTROL_RUN);
}

void parameters_apply_at_the_next_arm()
{
    Rig r;
    r.arm(1.0f);
    r.run(0.3);
    CHECK(r.tel().params_revision == 1u);
    // A lower current limit sent while running waits for the next arm
    control_params_t p = test_params(r.m);
    p.max_current_a = 10.0f;
    r.d.core.set_params(p, 2u);
    r.arm(0.05f);
    r.run(0.05);
    r.arm(1.0f);
    r.peak_a = 0.0;
    r.run(0.1);
    CHECK(r.tel().params_revision == 1u);
    CHECK(r.peak_a > 15.0);
    // Stopping and running again (STOP back to RUN) is the same arm
    r.disarm();
    r.run(0.01);
    r.arm(1.0f);
    r.run(0.05);
    CHECK(r.tel().params_revision == 1u);
    // Disarmed, then armed: the new limit
    r.disarm();
    CHECK(r.run_until(CONTROL_OFF, 3.5));
    r.run(0.06);
    r.arm(1.0f);
    r.run(0.05);
    CHECK(r.tel().params_revision == 2u);
    r.peak_a = 0.0;
    r.run(0.2);
    CHECK(r.tel().state == CONTROL_RUN);
    CHECK(r.peak_a < 10.0 * 1.1);
}

void identifies_r_and_l_when_asked()
{
    for (int n : {1, 2}) {
        Rig r(limits_n(n));
        r.m.hold_speed = true;   // at rest
        control_params_t p = test_params(r.m, true);
        p.rs_r = 1e-3f;          // the defaults: wrong until measured
        p.ls_h = 1e-3f;
        r.d.core.set_params(p, 5u);
        r.arm(0.3f);
        CHECK(r.run_until(CONTROL_IDENTIFY, 0.05));
        CHECK(r.run_until(CONTROL_RUN, 1.0));
        control_telemetry_t t = r.tel();
        CHECK(t.identify_count == 1u);
        CHECK_NEAR(t.identified_rs_r, r.m.r_ohm, 0.03 * r.m.r_ohm);
        CHECK_NEAR(t.identified_ls_h, r.m.l_h, 0.03 * r.m.l_h);
        CHECK(r.peak_a < 2.0 * 6.0 + 1.0);
        // And runs on them
        r.m.hold_speed = false;
        r.run(0.4);
        check_running_forward(r, 2000.0);
        // The supervisor stores them and clears identify: the next arm does not measure
        p.rs_r = t.identified_rs_r;
        p.ls_h = t.identified_ls_h;
        p.identify = false;
        r.d.core.set_params(p, 6u);
        r.disarm();
        CHECK(r.run_until(CONTROL_OFF, 3.5));
        r.run(0.06);
        r.arm(0.3f);
        r.run(0.3);
        t = r.tel();
        CHECK(t.params_revision == 6u);
        CHECK(t.identify_count == 1u);
        check_running_forward(r, 1000.0);
    }
}

void identification_needs_the_rotor_at_rest()
{
    Rig r;
    r.m.hold_speed = true;
    r.m.omega_rad_per_s = 3000.0;
    r.d.core.set_params(test_params(r.m, true), 2u);
    r.arm(0.3f);
    CHECK(r.run_until(CONTROL_FAULT, 0.1));
    CHECK(r.tel().fault == CONTROL_FAULT_TURNING);
    CHECK(r.tel().identify_count == 0u);
}

void a_failed_identification_faults()
{
    // A winding far outside the ranges (open phase: tiny current at the highest voltage)
    Rig r;
    r.m.hold_speed = true;
    r.m.r_ohm = 50.0;
    r.m.l_h = 0.05;
    r.d.core.set_params(test_params(r.m, true), 2u);
    r.arm(0.3f);
    CHECK(r.run_until(CONTROL_FAULT, 2.0));
    CHECK(r.tel().fault == CONTROL_FAULT_IDENTIFY);
}

void beeps_with_the_rotor_at_rest()
{
    Rig r;
    r.m.hold_speed = true;
    r.run(0.06);
    r.c.beep_count = 1u;
    r.c.beep_frequency_hz = 1000.0f;
    r.c.beep_duration_s = 0.1f;
    r.command();
    CHECK(r.run_until(CONTROL_BEEP, 0.01));
    // A square wave on the d axis: current both ways, no torque
    double lo = 0.0, hi = 0.0;
    for (int k = 0; k < int(0.05 / 32e-6); k++) {
        r.step();
        lo = std::min(lo, r.m.i_ab_a[0]);
        hi = std::max(hi, r.m.i_ab_a[0]);
    }
    CHECK(hi > 1.0 && lo < -1.0);
    CHECK(r.run_until(CONTROL_OFF, 0.1));
    // Not on a turning rotor
    r.m.omega_rad_per_s = 2000.0;
    r.run(0.06);
    r.c.beep_count = 2u;
    r.command();
    r.run(0.02);
    CHECK(r.tel().state != CONTROL_BEEP);
}

void beeps_while_running()
{
    Rig r;
    r.arm(0.3f);
    r.run(0.4);
    r.c.beep_count = 1u;
    r.c.beep_frequency_hz = 2000.0f;
    r.c.beep_duration_s = 0.05f;
    r.command();
    r.run(0.01);
    // The tone rides on v_q, outside the current loop, and the motor keeps running
    CHECK(r.tel().state == CONTROL_RUN);
    check_running_forward(r, 2000.0);
}

// The telemetry the main loop reads (review: the main loop must never wait on the interrupt):
// one every 10 ms, a word per step, averages over the period, and a state change out within
// CONTROL_TELEMETRY_WORDS steps
void telemetry_is_published_every_period_with_averages()
{
    Rig r;
    r.arm(0.5f);
    CHECK(r.run_until(CONTROL_RUN, 0.5));
    r.run(0.5);
    CHECK(r.tel().locked);

    control_telemetry_t t{};
    uint32_t seq = r.d.core.telemetry_sequence(), publishes = 0;
    double iq_sum = 0.0;
    int iq_n = 0;
    const int steps = int(0.2 / 32e-6);
    for (int k = 0; k < steps; k++) {
        r.step();
        iq_sum += double(r.d.core.snapshot().i_dq_a[1]);
        iq_n++;
        if (r.d.core.telemetry_sequence() != seq) {
            seq = r.d.core.telemetry_sequence();
            publishes++;
            CHECK(r.d.core.read_telemetry(t));
        }
    }
    CHECK(publishes >= 19u && publishes <= 21u);
    CHECK(t.state == CONTROL_RUN && t.armed && t.bridge_on && t.locked);
    CHECK(t.command_serial == r.c.serial);
    CHECK(t.params_revision == 1u);
    // The averages follow the instantaneous values over the period
    CHECK_NEAR(t.i_dq_a[1], iq_sum / iq_n, 0.1 * std::fabs(iq_sum / iq_n) + 0.2);
    CHECK_NEAR(t.vbus_v, r.d.vbus_v, 0.01);
    CHECK_NEAR(t.omega_rad_per_s, r.tel().omega_rad_per_s, 0.05 * std::fabs(double(t.omega_rad_per_s)));
    CHECK(t.power_w > 0.0f);

    // A state change restarts the period: out within the words' count of steps
    r.c.serial = 77u;
    r.disarm();
    int n = 0;
    while (r.tel().state == CONTROL_RUN && n++ < 100) {
        r.step();
    }
    CHECK(r.tel().state == CONTROL_STOP);
    for (n = 0; n <= int(CONTROL_TELEMETRY_WORDS); n++) {
        r.step();
        if (r.d.core.read_telemetry(t) && t.state == CONTROL_STOP) {
            break;
        }
    }
    CHECK(t.state == CONTROL_STOP);
    CHECK(t.command_serial == 77u);
    CHECK(n <= int(CONTROL_TELEMETRY_WORDS));
}

void dead_time_with_compensation()
{
    // 200 ns per phase at 62.5 kHz: 0.2 V per phase at 16 V
    Rig r;
    r.d.dead_time_s = 200e-9;
    r.m.theta_rad = 2.0;
    r.arm(0.3f);
    r.run(0.4);
    check_running_forward(r, 2000.0);
}

}  // namespace

TEST_MAIN({
    starts_from_rest_at_any_rotor_angle();
    voltage_mode_gives_the_throttle_voltage();
    full_throttle_stays_within_the_limits();
    braking_reaches_its_limit();
    current_derating_scales_the_limit();
    reverses_through_zero_speed();
    the_direction_parameter_mirrors_the_rotation();
    catches_a_spinning_rotor();
    a_slow_rotor_probe_finds_its_direction();
    zero_throttle_stops_and_coasts();
    a_disarmed_windmill_draws_no_current();
    a_held_rotor_stalls();
    a_held_rotor_stalls_despite_model_errors();
    a_poorly_followed_rotor_does_not_stall();
    bus_overvoltage_faults_at_once();
    drive_and_gate_driver_faults_latch();
    before_takeoff_limits_still_apply();
    in_flight_no_limit_stops_the_motor();
    a_restart_in_flight_keeps_the_measured_r_and_l();
    does_not_arm_below_the_minimum_bus_voltage();
    parameters_apply_at_the_next_arm();
    identifies_r_and_l_when_asked();
    identification_needs_the_rotor_at_rest();
    a_failed_identification_faults();
    beeps_with_the_rotor_at_rest();
    beeps_while_running();
    dead_time_with_compensation();
    telemetry_is_published_every_period_with_averages();
})
