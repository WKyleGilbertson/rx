#include "l1ifutil.h"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

static bool approx_eq(double a, double b, double tol) {
    return std::fabs(a - b) <= tol;
}

int main() {
    assert(approx_eq(L1IF_SAMPLES_PER_CHIP_D, L1IF_TCXO_HZ / L1IF_CODE_HZ, 1e-12));
    assert(approx_eq(L1IF_SAMPLES_PER_MS_D, L1IF_TCXO_HZ / 1000.0, 1e-12));

    uint32_t carr_dphase = l1if_freq_to_nco_u32(L1IF_IF_HZ);
    uint32_t code_dphase = l1if_freq_to_nco_u32(L1IF_CODE_HZ);
    uint32_t exp_carr = (uint32_t)((int64_t)((L1IF_IF_HZ / L1IF_TCXO_HZ) * L1IF_NCO_SCALE_D));
    uint32_t exp_code = (uint32_t)((int64_t)((L1IF_CODE_HZ / L1IF_TCXO_HZ) * L1IF_NCO_SCALE_D));
    assert(carr_dphase == exp_carr);
    assert(code_dphase == exp_code);

    uint32_t ts_reg = (123U << 16) | 8U;
    float chip_frac = l1if_epoch_to_chips_f(ts_reg);
    assert(approx_eq((double)chip_frac, 8.0 / L1IF_SAMPLES_PER_CHIP_D, 1e-6));

    std::printf("[PASS] test_clock_math\n");
    return 0;
}
