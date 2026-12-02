#include "l1ifutil.h"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

static bool approx_eq(double a, double b, double tol) {
    return std::fabs(a - b) <= tol;
}

int main() {
    assert(approx_eq(L1IF_SAMPLES_PER_CHIP_D, 16.0, 1e-12));
    assert(approx_eq(L1IF_SAMPLES_PER_MS_D, 16368.0, 1e-12));

    uint32_t carr_dphase = l1if_freq_to_nco_u32(L1IF_IF_HZ);
    uint32_t code_dphase = l1if_freq_to_nco_u32(L1IF_CODE_HZ);
    assert(carr_dphase == 0x40000000U);
    assert(code_dphase == 0x10000000U);

    uint32_t ts_reg = (123U << 16) | 8U;
    float chip_frac = l1if_epoch_to_chips_f(ts_reg);
    assert(approx_eq((double)chip_frac, 0.5, 1e-6));

    std::printf("[PASS] test_clock_math\n");
    return 0;
}
