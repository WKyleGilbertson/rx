#ifndef L1IF_ACQ_ENG_C_H
#define L1IF_ACQ_ENG_C_H

#include <stdbool.h>
#include <stdint.h>
#include "l1ifutil.h"

#ifdef __cplusplus
extern "C" {
#endif

#define L1IF_ACQ_SAMPLES_PER_MS 16368
#define L1IF_ACQ_FFT_SIZE       16384

typedef struct {
    bool found;
    int target_prn;
    double doppler_hz;
    int sample_idx;
    float snr;
    int optimal_chip;
    float code_nco;
    double code_phase;
} l1if_c_acq_result_t;

void l1if_c_acq_generate_carrier(double doppler_hz,
                                 struct ComplexSample *carrier_ms);

void l1if_c_acq_pack_prn_code(uint8_t prn, uint32_t *in_packed_16k);

void l1if_c_acq_unpack_prn_conj(const uint32_t *out_packed_16k,
                                struct ComplexSample *spectrum_16k);

void l1if_c_acq_mix_dc_block_pack(const struct ComplexSample *bb_ms,
                                  const struct ComplexSample *carrier_ms,
                                  uint32_t *fft_in_16k);

int l1if_c_acq_freq_mul_scale_pack(const uint32_t *fwd_fft_out_16k,
                                   const struct ComplexSample *prn_fft_16k,
                                   int32_t *prod_re_16k,
                                   int32_t *prod_im_16k,
                                   uint32_t *ifft_in_16k);

int l1if_c_acq_code_drift_samples(double doppler_hz, double dt_sec);

void l1if_c_acq_accum_ifft_power_shifted(const uint32_t *ifft_out_16k,
                                         int shift,
                                         int sample_shift,
                                         uint64_t *integrated_peaks_16k);

void l1if_c_acq_accum_ifft_power(const uint32_t *ifft_out_16k,
                                 int shift,
                                 uint64_t *integrated_peaks_16k);

double l1if_c_acq_peak_and_snr(const uint64_t *integrated_peaks,
                               int fixed_idx,
                               int *out_max_idx);

double l1if_c_acq_parabolic_doppler(double f0_hz,
                                    double step_hz,
                                    double a_minus,
                                    double a0,
                                    double a_plus);

float l1if_c_acq_snr_threshold(int ms_to_process);

float l1if_c_acq_vernier_threshold(int ms_to_process);

void l1if_c_acq_finalize_result_ms(int prn,
                                   double best_doppler_hz,
                                   float best_snr,
                                   int best_idx,
                                   int ms_to_process,
                                   l1if_c_acq_result_t *out_res);

void l1if_c_acq_finalize_result(int prn,
                                double best_doppler_hz,
                                float best_snr,
                                int best_idx,
                                l1if_c_acq_result_t *out_res);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_ACQ_ENG_C_H */
