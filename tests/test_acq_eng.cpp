#include "acq_eng_c.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

static void test_cfar_thresholds_and_finalize() {
    float t1 = l1if_c_acq_snr_threshold(1);
    float t2 = l1if_c_acq_snr_threshold(2);
    float t3 = l1if_c_acq_snr_threshold(3);
    float t5 = l1if_c_acq_snr_threshold(5);
    float t12 = l1if_c_acq_snr_threshold(12);
    float t16 = l1if_c_acq_snr_threshold(16);
    float t20 = l1if_c_acq_snr_threshold(20);
    float t80 = l1if_c_acq_snr_threshold(80);

    assert(std::fabs(t1 - 11.2f) < 1e-5f);
    assert(std::fabs(t2 - 11.2f) < 1e-5f);
    assert(t3 < t2 && t5 < t3 && t12 < t5 && t16 < t12 && t20 <= t16);
    assert(t20 >= 4.59f && t20 <= 4.9f);
    assert(std::fabs(t80 - 4.6f) < 1e-5f);

    assert(l1if_c_acq_vernier_threshold(2) < t2);
    assert(l1if_c_acq_vernier_threshold(20) < t20);
    assert(l1if_c_acq_vernier_threshold(20) >= 4.1f);

    /* Finalize with 20 ms allows 5.5 SNR detection, while 2 ms rejects 5.5 */
    l1if_c_acq_result_t r{};
    l1if_c_acq_finalize_result_ms(7, 1250.0, 5.5f, 320, 20, &r);
    assert(r.found && r.target_prn == 7 && r.sample_idx == 320 && r.optimal_chip >= 0 && r.optimal_chip < 1023);

    l1if_c_acq_finalize_result_ms(7, 1250.0, 5.5f, 320, 2, &r);
    assert(!r.found && r.target_prn == 7);

    /* Legacy finalize wrapper + wraparound + NULL guard */
    l1if_c_acq_finalize_result(7, 0.0, 12.0f, 0, nullptr);
    l1if_c_acq_finalize_result(7, 0.0, 10.0f, 0, &r);
    assert(!r.found);
    l1if_c_acq_finalize_result(7, -500.0, 14.0f, 16368 + 16352, &r);
    assert(r.found && r.optimal_chip >= 0 && r.optimal_chip < 1023);
}

static void test_dsp_helpers_and_guards() {
    static struct ComplexSample carrier[L1IF_ACQ_SAMPLES_PER_MS];
    static struct ComplexSample bb[L1IF_ACQ_SAMPLES_PER_MS];
    static struct ComplexSample prn_spec[L1IF_ACQ_FFT_SIZE];
    static uint32_t packed_a[L1IF_ACQ_FFT_SIZE];
    static uint32_t packed_b[L1IF_ACQ_FFT_SIZE];
    static int32_t prod_re[L1IF_ACQ_FFT_SIZE];
    static int32_t prod_im[L1IF_ACQ_FFT_SIZE];
    static uint64_t peaks[L1IF_ACQ_FFT_SIZE];

    l1if_c_acq_generate_carrier(0.0, nullptr);
    l1if_c_acq_generate_carrier(500.0, carrier);
    assert(carrier[0].i == 0 && carrier[0].q == 32767);

    l1if_c_acq_pack_prn_code(1, nullptr);
    l1if_c_acq_pack_prn_code(1, packed_a);
    assert((int16_t)(packed_a[0] & 0xFFFFU) != 0);

    l1if_c_acq_unpack_prn_conj(nullptr, prn_spec);
    l1if_c_acq_unpack_prn_conj(packed_a, nullptr);
    packed_a[0] = ((uint32_t)(uint16_t)(int16_t)1234 << 16) | (uint16_t)(int16_t)567;
    l1if_c_acq_unpack_prn_conj(packed_a, prn_spec);
    assert(prn_spec[0].i == 567 && prn_spec[0].q == -1234);

    for (int i = 0; i < L1IF_ACQ_SAMPLES_PER_MS; ++i) {
        bb[i].i = (int16_t)((i % 2) ? 10 : -10);
        bb[i].q = (int16_t)((i % 3) ? 5 : -5);
    }
    l1if_c_acq_mix_dc_block_pack(nullptr, carrier, packed_a);
    l1if_c_acq_mix_dc_block_pack(bb, carrier, packed_a);

    /* Large magnitudes to exercise shift loop & negative abs paths */
    for (int i = 0; i < L1IF_ACQ_FFT_SIZE; ++i) {
        int16_t re = (i % 2 == 0) ? 1000 : -1000;
        int16_t im = (i % 2 == 0) ? -800 : 800;
        packed_a[i] = ((uint32_t)(uint16_t)im << 16) | (uint16_t)re;
        prn_spec[i].i = 500;
        prn_spec[i].q = -400;
    }
    assert(l1if_c_acq_freq_mul_scale_pack(nullptr, prn_spec, prod_re, prod_im, packed_b) == 0);
    int shift = l1if_c_acq_freq_mul_scale_pack(packed_a, prn_spec, prod_re, prod_im, packed_b);
    assert(shift > 0);

    std::memset(peaks, 0, sizeof(peaks));
    l1if_c_acq_accum_ifft_power(nullptr, shift, peaks);
    l1if_c_acq_accum_ifft_power(packed_b, shift, peaks);
    assert(peaks[0] > 0ULL);

    /* Streaming per-ms code-drift alignment across dt_sec */
    int ds_zero = l1if_c_acq_code_drift_samples(2000.0, 0.0);
    int ds_pos  = l1if_c_acq_code_drift_samples(4000.0, 0.5);
    assert(ds_zero == 0 && ds_pos > 0);
    std::memset(packed_b, 0, sizeof(packed_b));
    std::memset(peaks, 0, sizeof(peaks));
    /* Place peak at idx=500 at t=0, and at idx=(500-25)=475 after +25 sample drift */
    packed_b[500] = (uint16_t)(int16_t)100;
    l1if_c_acq_accum_ifft_power_shifted(packed_b, 0, 0, peaks);
    packed_b[500] = 0;
    packed_b[475] = (uint16_t)(int16_t)100;
    l1if_c_acq_accum_ifft_power_shifted(packed_b, 0, 25, peaks);
    assert(peaks[500] == 20000ULL);
    /* Negative sample shift wraparound check */
    packed_b[475] = 0;
    packed_b[5] = (uint16_t)(int16_t)100;
    l1if_c_acq_accum_ifft_power_shifted(packed_b, 0, -10, peaks);
    assert(peaks[L1IF_ACQ_SAMPLES_PER_MS - 5] == 10000ULL);

    /* Peak & SNR + fixed_idx + NULL + zero floor */
    int max_idx = -1;
    assert(l1if_c_acq_peak_and_snr(nullptr, -1, &max_idx) == 0.0 && max_idx == 0);
    std::memset(peaks, 0, sizeof(peaks));
    assert(l1if_c_acq_peak_and_snr(peaks, -1, nullptr) == 0.0);
    for (int i = 0; i < L1IF_ACQ_SAMPLES_PER_MS; ++i) peaks[i] = 100ULL;
    peaks[500] = 1500ULL;
    double snr = l1if_c_acq_peak_and_snr(peaks, -1, &max_idx);
    assert(max_idx == 500 && std::fabs(snr - 15.0) < 0.05);
    double snr_fix = l1if_c_acq_peak_and_snr(peaks, 500, &max_idx);
    assert(std::fabs(snr_fix - 15.0) < 0.05);

    /* Parabolic Doppler interpolation & clamp paths */
    assert(std::fabs(l1if_c_acq_parabolic_doppler(1000.0, 250.0, 3.0, 5.0, 3.0) - 1000.0) < 1e-6);
    assert(l1if_c_acq_parabolic_doppler(1000.0, 250.0, 1.0, 4.0, 3.9) <= 1125.0 + 1e-6);
    assert(l1if_c_acq_parabolic_doppler(1000.0, 250.0, 3.9, 4.0, 1.0) >= 875.0 - 1e-6);
    assert(std::fabs(l1if_c_acq_parabolic_doppler(1000.0, 250.0, 5.0, 3.0, 5.0) - 1000.0) < 1e-6);
}

int main() {
    test_cfar_thresholds_and_finalize();
    test_dsp_helpers_and_guards();
    std::printf("[PASS] test_acq_eng (CFAR thresholds, 16 ms finalize, DSP helpers)\n");
    return 0;
}
