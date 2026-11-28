// The modulator (svm.h): min-max space-vector modulation in the firmware's voltage units (a
// line-to-line amplitude, so |v| = Vbus is the edge of linear modulation), the per-phase
// dead-time correction (review issue 14) and the three-shunt current reconstruction.
#include <algorithm>
#include <cmath>
#include <cstdint>

#include "check.hpp"
#include "svm.h"

namespace {

// S2740VC: 72 MHz, 62.5 kHz centre-aligned, ARR = 576
const modulator_config_t kConfig = {576.0f, 0.0f, 2.0f};

struct Duties {
    double d[3];
    modulator_output_t out;
};

Duties modulate(const modulator_config_t& config, double v_alpha, double v_beta, double vbus,
                double i_alpha = 0.0, double i_beta = 0.0)
{
    const float v[2] = {float(v_alpha), float(v_beta)};
    const float i[2] = {float(i_alpha), float(i_beta)};
    Duties r{};
    modulator_update(config, v, i, float(1.0 / vbus), r.out);
    for (int p = 0; p < 3; p++) {
        CHECK(r.out.ticks[p] <= uint16_t(config.full_ticks));
        r.d[p] = double(r.out.ticks[p]) / double(config.full_ticks);
    }
    return r;
}

// Line-to-line voltages from the duties, in volts
void line_voltages(const Duties& r, double vbus, double out[3])
{
    out[0] = (r.d[0] - r.d[1]) * vbus;
    out[1] = (r.d[1] - r.d[2]) * vbus;
    out[2] = (r.d[2] - r.d[0]) * vbus;
}

void zero_vector_is_fifty_percent_on_every_phase()
{
    const Duties r = modulate(kConfig, 0.0, 0.0, 16.0);
    CHECK(r.out.ticks[0] == 288u && r.out.ticks[1] == 288u && r.out.ticks[2] == 288u);
    CHECK(r.out.max_phase != r.out.mid_phase);
    CHECK(r.out.max_phase < 3u && r.out.mid_phase < 3u);
}

void line_voltage_amplitude_is_the_input_magnitude()
{
    // Firmware voltages are line-to-line amplitudes: v_ab = (V, 0) gives a line-to-line
    // amplitude of V, and the vector's angle is the phase-A voltage's
    const double vbus = 16.0, v = 12.0;
    for (int k = 0; k < 72; k++) {
        const double theta = 2.0 * M_PI * k / 72.0 + 0.01;
        const Duties r = modulate(kConfig, v * std::cos(theta), v * std::sin(theta), vbus);
        double vl[3];
        line_voltages(r, vbus, vl);
        // Each line voltage has amplitude V and leads its first phase by 30 degrees (to within
        // a tick of each duty)
        CHECK_NEAR(vl[0], v * std::cos(theta + M_PI / 6.0), 0.06);
        CHECK_NEAR(vl[1], v * std::cos(theta + M_PI / 6.0 - 2.0 * M_PI / 3.0), 0.06);
        CHECK_NEAR(vl[2], v * std::cos(theta + M_PI / 6.0 + 2.0 * M_PI / 3.0), 0.06);
    }
}

void linear_up_to_the_bus_voltage_and_centred()
{
    // |v| = Vbus is the largest circle the hexagon holds: nothing is clamped, and min-max
    // injection centres the duties (max + min = 1)
    const double vbus = 12.0;
    for (int k = 0; k < 360; k++) {
        const double theta = 2.0 * M_PI * k / 360.0;
        const Duties r = modulate(kConfig, 0.999 * vbus * std::cos(theta),
                                  0.999 * vbus * std::sin(theta), vbus);
        const double hi = std::max(r.d[0], std::max(r.d[1], r.d[2]));
        const double lo = std::min(r.d[0], std::min(r.d[1], r.d[2]));
        CHECK(hi < 1.0 + 1e-9 && lo > -1e-9);
        CHECK_NEAR(hi + lo, 1.0, 2.0 / 576.0);
        CHECK(r.d[r.out.max_phase] == hi);
        const uint8_t lo_phase = uint8_t(3u - r.out.max_phase - r.out.mid_phase);
        CHECK(r.d[lo_phase] == lo);
        double vl[3];
        line_voltages(r, vbus, vl);
        CHECK_NEAR(std::max(std::fabs(vl[0]), std::max(std::fabs(vl[1]), std::fabs(vl[2]))),
                   0.999 * vbus * std::max({std::fabs(std::cos(theta + M_PI / 6.0)),
                                            std::fabs(std::cos(theta - M_PI / 2.0)),
                                            std::fabs(std::cos(theta + 5.0 * M_PI / 6.0))}),
                   0.05);
    }
}

void beyond_the_bus_voltage_clamps_to_the_rails()
{
    const Duties r = modulate(kConfig, 30.0, 0.0, 12.0);
    CHECK(r.out.ticks[r.out.max_phase] == 576u);
    const uint8_t lo_phase = uint8_t(3u - r.out.max_phase - r.out.mid_phase);
    CHECK(r.out.ticks[lo_phase] == 0u);
    CHECK(r.out.max_phase == 0u);
}

void dead_time_correction_follows_each_phase_current()
{
    // 2 % of the period per phase, ramping over 0.5 A
    const modulator_config_t config = {576.0f, 0.02f, 2.0f};
    const double vbus = 16.0, v = 4.0;
    for (int k = 0; k < 24; k++) {
        const double theta = 2.0 * M_PI * k / 24.0 + 0.1;
        const double i = 10.0;
        const double ia = i * std::cos(theta - 0.3), ib = i * std::sin(theta - 0.3);
        const Duties plain = modulate(kConfig, v * std::cos(theta), v * std::sin(theta), vbus);
        const Duties comp = modulate(config, v * std::cos(theta), v * std::sin(theta), vbus,
                                     ia, ib);
        const double ip[3] = {ia, -0.5 * ia + 0.8660254 * ib, -0.5 * ia - 0.8660254 * ib};
        // The skipped phase is the one with the highest duty after the correction
        CHECK(comp.d[comp.out.max_phase] == std::max(comp.d[0], std::max(comp.d[1], comp.d[2])));
        CHECK(comp.out.mid_phase != comp.out.max_phase);
        for (int p = 0; p < 3; p++) {
            // A phase sourcing current loses the dead time from its duty: it gets it back
            const double want = 0.02 * std::max(-1.0, std::min(1.0, ip[p] / 0.5));
            CHECK_NEAR(comp.d[p] - plain.d[p], want, 1.5 / 576.0);
        }
    }
    // Within the band the correction ramps through zero
    const Duties small = modulate(config, 0.0, 0.0, vbus, 0.1, 0.0);
    CHECK_NEAR(small.d[0] - 0.5, 0.02 * 0.2, 1.0 / 576.0);
    // Two phases at the same voltage, reordered by their currents: B sources, C sinks
    const Duties tie = modulate(config, -2.0, 0.0, vbus, 0.0, 2.0);
    CHECK(tie.d[1] > tie.d[2]);
    CHECK(tie.out.max_phase == 1u && tie.out.mid_phase == 2u);
}

void currents_rebuild_the_skipped_phase()
{
    for (int k = 0; k < 12; k++) {
        const double theta = 2.0 * M_PI * k / 12.0 + 0.2, amp = 7.0;
        const float i[3] = {float(amp * std::cos(theta)),
                            float(amp * std::cos(theta - 2.0 * M_PI / 3.0)),
                            float(amp * std::cos(theta + 2.0 * M_PI / 3.0))};
        for (uint8_t skip = 0; skip < 3u; skip++) {
            float ab[2];
            float corrupted[3] = {i[0], i[1], i[2]};
            corrupted[skip] += 50.0f;  // the reading of the skipped phase is not used
            modulator_currents(ab, corrupted, skip);
            // Amplitude invariant: the phase amplitude
            CHECK_NEAR(ab[0], amp * std::cos(theta), 1e-4);
            CHECK_NEAR(ab[1], amp * std::sin(theta), 1e-4);
        }
    }
}

}  // namespace

void phase_order_follows_the_duties()
{
    // max_phase: the highest duty (the first on a tie); mid_phase: the higher of the other
    // two, the one after max_phase (A, B, C, A) on a tie
    const modulator_config_t config = {576.0f, 0.02f, 2.0f};
    int ties = 0;
    for (int k = 0; k < 4000; k++) {
        const double theta = 0.0157 * k, v = (k % 7) * 2.0, i = ((k % 5) - 2) * 0.3;
        const Duties r = modulate(config, v * std::cos(theta), v * std::sin(theta), 12.0,
                                  i * std::cos(theta + 0.3), i * std::sin(theta + 0.3));
        const uint16_t* t = r.out.ticks;
        uint8_t mx = 0u;
        if (t[1] > t[mx]) mx = 1u;
        if (t[2] > t[mx]) mx = 2u;
        const uint8_t a = mx == 2u ? 0u : uint8_t(mx + 1u), b = mx == 0u ? 2u : uint8_t(mx - 1u);
        CHECK(r.out.max_phase == mx);
        CHECK(r.out.mid_phase == (t[a] >= t[b] ? a : b));
        ties += t[0] == t[1] || t[1] == t[2] || t[0] == t[2];
    }
    CHECK(ties > 100);
}

TEST_MAIN({
    zero_vector_is_fifty_percent_on_every_phase();
    line_voltage_amplitude_is_the_input_magnitude();
    linear_up_to_the_bus_voltage_and_centred();
    beyond_the_bus_voltage_clamps_to_the_rails();
    dead_time_correction_follows_each_phase_current();
    currents_rebuild_the_skipped_phase();
    phase_order_follows_the_duties();
})
