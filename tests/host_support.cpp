// Host definitions of the few HAL symbols the portable control code uses.
#include <cstdio>
#include <cstdlib>

#include "hal.h"

// S2740VC: 62.5 kHz PWM, one control step every two PWM periods.
extern const float hal_control_t_s = 32e-6f;

void __esc_assert_func(const char* file, int line, const char* func, const char* failedexpr)
{
    std::fprintf(stderr, "esc_assert failed: %s:%d: %s: %s\n", file, line, func, failedexpr);
    std::abort();
}
