// Space vector modulation (svm.h). Pins down the voltage units the whole firmware uses (review
// item 15): an alpha-beta input of v / Vbus in Q15 gives a phase voltage amplitude of
// v / sqrt(3), so firmware voltages (and R, L and phi) are line-to-line amplitudes.
#include <cmath>
#include <cstdint>

#include "check.hpp"
#include "fixed.h"
#include "svm.h"

namespace {

// S2740VC: 72 MHz / 62.5 kHz, centre-aligned, ARR = half period - 1
const uint16_t kPeriod = 1152u;
const double kHalf = kPeriod / 2.0;

struct PhaseVoltages {
    double a, b, c;  // relative to the star point, per unit of Vbus
    uint8_t sector;
};

PhaseVoltages modulate(double alpha_frac, double beta_frac)
{
    uint16_t oc[3];
    const auto q15 = [](double x) { return int16_t(std::lround(x * 32768.0)); };
    PhaseVoltages p{};
    p.sector = svm_duty_cycle_from_v_alpha_beta(oc, q15(alpha_frac), q15(beta_frac), kPeriod);
    // Centre-aligned PWM mode 1: the high side is on while the counter is below CCR, so the
    // duty is CCR / ARR. Only the differences between phases reach the motor.
    double d[3];
    for (int k = 0; k < 3; k++) {
        CHECK(oc[k] <= kHalf);
        d[k] = double(oc[k]) / kHalf;
    }
    const double mean = (d[0] + d[1] + d[2]) / 3.0;
    p.a = d[0] - mean;
    p.b = d[1] - mean;
    p.c = d[2] - mean;
    return p;
}

void zero_vector_is_fifty_percent_on_every_phase()
{
    uint16_t oc[3];
    svm_duty_cycle_from_v_alpha_beta(oc, 0, 0, kPeriod);
    CHECK(oc[0] == kPeriod / 4u && oc[1] == kPeriod / 4u && oc[2] == kPeriod / 4u);
}

void output_follows_the_input_vector_at_one_over_sqrt3()
{
    const double m = 0.8;
    for (int k = 0; k < 72; k++) {
        const double theta = 2.0 * M_PI * k / 72.0 + 0.01;
        PhaseVoltages p = modulate(m * std::cos(theta), m * std::sin(theta));
        // Amplitude-invariant Clarke transform of the phase voltages
        const double alpha = (2.0 / 3.0) * (p.a - 0.5 * (p.b + p.c));
        const double beta = (p.b - p.c) / std::sqrt(3.0);
        CHECK_NEAR(std::hypot(alpha, beta), m / std::sqrt(3.0), 0.01);
        CHECK_NEAR(std::remainder(std::atan2(beta, alpha) - theta, 2.0 * M_PI), 0.0, 0.01);
        CHECK(p.sector >= 1u && p.sector <= 6u);
    }
}

void full_scale_stays_within_the_period()
{
    // |input| = 1.0 is the largest circle the hexagon holds; nothing may leave [0, ARR]
    for (int k = 0; k < 360; k++) {
        const double theta = 2.0 * M_PI * k / 360.0;
        modulate(0.999 * std::cos(theta), 0.999 * std::sin(theta));
    }
}

}  // namespace

TEST_MAIN({
    zero_vector_is_fifty_percent_on_every_phase();
    output_follows_the_input_vector_at_one_over_sqrt3();
    full_scale_stays_within_the_period();
})
