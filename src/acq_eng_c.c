#include "acq_eng_c.h"
#include "g2init.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define L1IF_ACQ_PI 3.14159265358979323846

void l1if_c_acq_generate_carrier(double doppler_hz, struct ComplexSample *carrier_ms) {
    if (!carrier_ms) return;
    double dtheta = 2.0 * L1IF_ACQ_PI * (L1IF_IF_HZ + doppler_hz) / L1IF_TCXO_HZ;
    for (int n = 0; n < L1IF_ACQ_SAMPLES_PER_MS; ++n) {
        double theta = dtheta * (double)n;
        carrier_ms[n].i = (int16_t)lrint(-32767.0 * sin(theta));
        carrier_ms[n].q = (int16_t)lrint( 32767.0 * cos(theta));
    }
}

void l1if_c_acq_pack_prn_code(uint8_t prn, uint32_t *in_packed_16k) {
    if (!in_packed_16k) return;
    g2init_t ca_ctx;
    g2init(&ca_ctx, prn);
    memset(in_packed_16k, 0, sizeof(uint32_t) * L1IF_ACQ_FFT_SIZE);

    for (int i = 0; i < L1IF_ACQ_SAMPLES_PER_MS; ++i) {
        int chip_idx = (int)((double)i / L1IF_SAMPLES_PER_CHIP_D);
        if (chip_idx >= L1IF_CA_CHIPS) chip_idx = L1IF_CA_CHIPS - 1;
        int16_t chip_val = (int16_t)(ca_ctx.CODE[chip_idx] * 2048);
        in_packed_16k[i] = (uint16_t)chip_val;
    }
}

void l1if_c_acq_unpack_prn_conj(const uint32_t *out_packed_16k, struct ComplexSample *spectrum_16k) {
    if (!out_packed_16k || !spectrum_16k) return;
    for (int i = 0; i < L1IF_ACQ_FFT_SIZE; ++i) {
        uint32_t out_val = out_packed_16k[i];
        int16_t re = (int16_t)(out_val & 0xFFFFU);
        int16_t im = (int16_t)((out_val >> 16) & 0xFFFFU);
        spectrum_16k[i].i = re;
        spectrum_16k[i].q = (int16_t)(-im);
    }
}

void l1if_c_acq_mix_dc_block_pack(const struct ComplexSample *bb_ms,
                                  const struct ComplexSample *carrier_ms,
                                  uint32_t *fft_in_16k) {
    if (!bb_ms || !carrier_ms || !fft_in_16k) return;
    int64_t sum_i = 0, sum_q = 0;
    for (int i = 0; i < L1IF_ACQ_SAMPLES_PER_MS; ++i) {
        sum_i += bb_ms[i].i;
        sum_q += bb_ms[i].q;
    }
    float mean_i = (float)sum_i / (float)L1IF_ACQ_SAMPLES_PER_MS;
    float mean_q = (float)sum_q / (float)L1IF_ACQ_SAMPLES_PER_MS;

    for (int i = 0; i < L1IF_ACQ_FFT_SIZE; ++i) {
        int16_t final_i = 0, final_q = 0;
        if (i < L1IF_ACQ_SAMPLES_PER_MS) {
            float bb_i = (float)bb_ms[i].i - mean_i;
            float bb_q = (float)bb_ms[i].q - mean_q;
            float mix_i = (bb_i * (float)carrier_ms[i].i) + (bb_q * (float)carrier_ms[i].q);
            float mix_q = (bb_q * (float)carrier_ms[i].i) - (bb_i * (float)carrier_ms[i].q);
            final_i = (int16_t)(mix_i / 6.0f);
            final_q = (int16_t)(mix_q / 6.0f);
        }
        fft_in_16k[i] = ((uint32_t)(uint16_t)final_q << 16) | (uint16_t)final_i;
    }
}

int l1if_c_acq_freq_mul_scale_pack(const uint32_t *fwd_fft_out_16k,
                                   const struct ComplexSample *prn_fft_16k,
                                   int32_t *prod_re_16k,
                                   int32_t *prod_im_16k,
                                   uint32_t *ifft_in_16k) {
    if (!fwd_fft_out_16k || !prn_fft_16k || !prod_re_16k || !prod_im_16k || !ifft_in_16k) return 0;
    int32_t max_val = 0;
    for (int i = 0; i < L1IF_ACQ_FFT_SIZE; ++i) {
        uint32_t out_val = fwd_fft_out_16k[i];
        int32_t f_re = (int16_t)(out_val & 0xFFFFU);
        int32_t f_im = (int16_t)((out_val >> 16) & 0xFFFFU);
        int32_t p_re = prn_fft_16k[i].i;
        int32_t p_im = prn_fft_16k[i].q;

        int32_t p_r = (f_re * p_re) - (f_im * p_im);
        int32_t p_i = -((f_re * p_im) + (f_im * p_re));

        prod_re_16k[i] = p_r;
        prod_im_16k[i] = p_i;
        int32_t abs_r = (p_r < 0) ? -p_r : p_r;
        int32_t abs_i = (p_i < 0) ? -p_i : p_i;
        if (abs_r > max_val) max_val = abs_r;
        if (abs_i > max_val) max_val = abs_i;
    }

    int shift = 0;
    while (max_val > 32767) {
        max_val >>= 1;
        shift++;
    }

    for (int i = 0; i < L1IF_ACQ_FFT_SIZE; ++i) {
        int16_t safe_re = (int16_t)(prod_re_16k[i] >> shift);
        int16_t safe_im = (int16_t)(prod_im_16k[i] >> shift);
        ifft_in_16k[i] = ((uint32_t)(uint16_t)safe_im << 16) | (uint16_t)safe_re;
    }
    return shift;
}

int l1if_c_acq_code_drift_samples(double doppler_hz, double dt_sec) {
    double code_freq_hz       = L1IF_CODE_HZ + (doppler_hz / 1540.0);
    double chips_per_hw_epoch = code_freq_hz * L1IF_HW_EPOCH_SEC;
    double chip_drift_per_sec = (chips_per_hw_epoch - (double)L1IF_CA_CHIPS) / L1IF_HW_EPOCH_SEC;
    double exact_epochs       = round(dt_sec / L1IF_HW_EPOCH_SEC);
    double exact_dt           = exact_epochs * L1IF_HW_EPOCH_SEC;
    return (int)llround(chip_drift_per_sec * exact_dt * L1IF_SAMPLES_PER_CHIP_D);
}

void l1if_c_acq_accum_ifft_power_shifted(const uint32_t *ifft_out_16k, int shift,
                                         int sample_shift,
                                         uint64_t *integrated_peaks_16k) {
    if (!ifft_out_16k || !integrated_peaks_16k) return;
    double ms_scale = ldexp(1.0, 2 * shift);
    int s_mod = sample_shift % L1IF_ACQ_SAMPLES_PER_MS;
    for (int i = 0; i < L1IF_ACQ_SAMPLES_PER_MS; ++i) {
        int src_i = i - s_mod;
        if (src_i < 0) src_i += L1IF_ACQ_SAMPLES_PER_MS;
        else if (src_i >= L1IF_ACQ_SAMPLES_PER_MS) src_i -= L1IF_ACQ_SAMPLES_PER_MS;
        uint32_t out_val = ifft_out_16k[src_i];
        int16_t raw_re = (int16_t)(out_val & 0xFFFFU);
        int16_t raw_im = (int16_t)(-((int32_t)((out_val >> 16) & 0xFFFFU)));
        double pwr = ((double)raw_re * (double)raw_re) + ((double)raw_im * (double)raw_im);
        integrated_peaks_16k[i] = (uint64_t)((double)integrated_peaks_16k[i] + pwr * ms_scale);
    }
}

void l1if_c_acq_accum_ifft_power(const uint32_t *ifft_out_16k, int shift,
                                 uint64_t *integrated_peaks_16k) {
    l1if_c_acq_accum_ifft_power_shifted(ifft_out_16k, shift, 0, integrated_peaks_16k);
}

double l1if_c_acq_peak_and_snr(const uint64_t *integrated_peaks, int fixed_idx, int *out_max_idx) {
    if (!integrated_peaks) {
        if (out_max_idx) *out_max_idx = 0;
        return 0.0;
    }
    double max_mag = 0.0;
    int max_idx = 0;
    for (int i = 0; i < L1IF_ACQ_SAMPLES_PER_MS; ++i) {
        double v = (double)integrated_peaks[i];
        if (v > max_mag) {
            max_mag = v;
            max_idx = i;
        }
    }
    if (out_max_idx) *out_max_idx = max_idx;

    int ref_idx = (fixed_idx >= 0 && fixed_idx < L1IF_ACQ_SAMPLES_PER_MS) ? fixed_idx : max_idx;
    double clean_sum = 0.0;
    int clean_cnt = 0;
    for (int i = 0; i < L1IF_ACQ_SAMPLES_PER_MS; ++i) {
        int dist = abs(i - ref_idx);
        if (dist > 16 && dist < (L1IF_ACQ_SAMPLES_PER_MS - 16)) {
            clean_sum += (double)integrated_peaks[i];
            clean_cnt++;
        }
    }

    double avg_mag = (clean_cnt > 0) ? (clean_sum / (double)clean_cnt) : 1.0;
    return (avg_mag > 0.0) ? ((double)integrated_peaks[ref_idx] / avg_mag) : 0.0;
}

double l1if_c_acq_parabolic_doppler(double f0_hz, double step_hz,
                                    double a_minus, double a0, double a_plus) {
    double denom = a_minus - (2.0 * a0) + a_plus;
    double delta = 0.0;
    if (denom < -1e-6) {
        delta = 0.5 * (a_minus - a_plus) / denom;
        if (delta < -0.5) delta = -0.5;
        if (delta >  0.5) delta =  0.5;
    }
    return f0_hz + (delta * step_hz);
}

float l1if_c_acq_snr_threshold(int ms_to_process) {
    if (ms_to_process <= 2) return 11.2f;
    if (ms_to_process > 64) ms_to_process = 64;
    float th = 1.0f + (15.5f / sqrtf((float)ms_to_process));
    if (th < 4.6f) th = 4.6f;
    if (th > 11.2f) th = 11.2f;
    return th;
}

float l1if_c_acq_vernier_threshold(int ms_to_process) {
    float th = 0.90f * l1if_c_acq_snr_threshold(ms_to_process);
    if (th < 4.1f) th = 4.1f;
    if (th > 10.5f) th = 10.5f;
    return th;
}

static void finalize_result_thresh(int prn, double best_doppler_hz, float best_snr,
                                   int best_idx, float min_snr, l1if_c_acq_result_t *out_res) {
    if (!out_res) return;
    memset(out_res, 0, sizeof(*out_res));
    out_res->target_prn = prn;
    if (best_snr <= min_snr) return;

    out_res->found = true;
    out_res->doppler_hz = best_doppler_hz;
    out_res->snr = best_snr;
    out_res->sample_idx = best_idx % L1IF_ACQ_SAMPLES_PER_MS;

    int rounded_chip = (int)round((double)out_res->sample_idx / L1IF_SAMPLES_PER_CHIP_D);
    out_res->code_nco = (float)L1IF_CODE_HZ + (float)(best_doppler_hz * (1.023 / 1575.42));
    out_res->optimal_chip = (L1IF_CA_CHIPS - rounded_chip + 2) % L1IF_CA_CHIPS;
    if (out_res->optimal_chip < 0) out_res->optimal_chip += L1IF_CA_CHIPS;
    out_res->code_phase = (double)out_res->optimal_chip;
}

void l1if_c_acq_finalize_result_ms(int prn, double best_doppler_hz, float best_snr,
                                   int best_idx, int ms_to_process,
                                   l1if_c_acq_result_t *out_res) {
    finalize_result_thresh(prn, best_doppler_hz, best_snr, best_idx,
                           l1if_c_acq_snr_threshold(ms_to_process), out_res);
}

void l1if_c_acq_finalize_result(int prn, double best_doppler_hz, float best_snr, int best_idx,
                                l1if_c_acq_result_t *out_res) {
    finalize_result_thresh(prn, best_doppler_hz, best_snr, best_idx, 10.5f, out_res);
}
