#define _GNU_SOURCE
#include "nav_search_c.h"
#include "l1if_hal.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>

#define L1IF_ACQ_PRN_CACHE_SLOTS 36
#define L1IF_ACQ_STREAM_MAX_BINS 5

static pthread_mutex_t g_hw_mtx = PTHREAD_MUTEX_INITIALIZER;
static hal_fft_dev_t g_fft_dev = { -1, NULL, NULL, NULL, NULL };
static bool g_fft_initialized = false;

/* Fixed zero-heap 1-ms streaming workspace (O(1) RAM for arbitrary ms_to_process) */
static struct ComplexSample g_bb_1ms[L1IF_ACQ_SAMPLES_PER_MS];
static struct ComplexSample g_carrier[L1IF_ACQ_SAMPLES_PER_MS];
static uint32_t g_fft_in[L1IF_ACQ_FFT_SIZE];
static uint32_t g_fft_out[L1IF_ACQ_FFT_SIZE];
static int32_t  g_prod_re[L1IF_ACQ_FFT_SIZE];
static int32_t  g_prod_im[L1IF_ACQ_FFT_SIZE];
static uint64_t g_stream_peaks[L1IF_ACQ_STREAM_MAX_BINS][L1IF_ACQ_FFT_SIZE];

static struct ComplexSample g_prn_spec[L1IF_ACQ_PRN_CACHE_SLOTS][L1IF_ACQ_FFT_SIZE];
static bool g_prn_spec_valid[L1IF_ACQ_PRN_CACHE_SLOTS];

static int64_t mono_ns_now(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + (int64_t)ts.tv_nsec;
}

static int prn_to_slot(int prn) {
    if (prn >= 1 && prn <= 32) return prn - 1;
    if (prn == 131) return 32;
    if (prn == 133) return 33;
    if (prn == 135) return 34;
    if (prn == 138) return 35;
    return -1;
}

static bool ensure_fft_open_locked(void) {
    if (g_fft_initialized && g_fft_dev.map_base != NULL && g_fft_dev.map_base != MAP_FAILED) {
        return true;
    }
    g_fft_dev.uio_fd = -1;
    g_fft_dev.map_base = MAP_FAILED;
    if (!hal_fft_open(&g_fft_dev)) {
        perror("[-] AcqEng: Failed to open /dev/uio0 via C HAL");
        return false;
    }
    g_fft_initialized = true;
    return true;
}

static const struct ComplexSample *get_prn_spectrum_locked(int prn) {
    int slot = prn_to_slot(prn);
    if (slot >= 0 && g_prn_spec_valid[slot]) return g_prn_spec[slot];

    static struct ComplexSample tmp_spec[L1IF_ACQ_FFT_SIZE];
    struct ComplexSample *dst = (slot >= 0) ? g_prn_spec[slot] : tmp_spec;

    memset(g_fft_in, 0, sizeof(g_fft_in));
    memset(g_fft_out, 0, sizeof(g_fft_out));
    l1if_c_acq_pack_prn_code((uint8_t)prn, g_fft_in);
    hal_fft_execute_16k(&g_fft_dev, g_fft_in, g_fft_out);
    l1if_c_acq_unpack_prn_conj(g_fft_out, dst);
    if (slot >= 0) g_prn_spec_valid[slot] = true;
    return dst;
}

static bool stream_accum_bins_locked(hal_snap_dev_t *snap,
                                     const double *freqs_hz, int num_bins,
                                     int ms_to_process,
                                     const struct ComplexSample *prn_fft,
                                     int64_t *out_t0_ns) {
    for (int k = 0; k < num_bins; ++k) {
        memset(g_stream_peaks[k], 0, sizeof(g_stream_peaks[k]));
    }
    int64_t t0_ns = 0;
    for (int ms = 0; ms < ms_to_process; ++ms) {
        if (!hal_snap_capture_1ms(snap, g_bb_1ms, NULL)) return false;
        int64_t now_ns = mono_ns_now();
        if (ms == 0) t0_ns = now_ns;
        double dt_sec = (double)(now_ns - t0_ns) * 1e-9;

        for (int k = 0; k < num_bins; ++k) {
            l1if_c_acq_generate_carrier(freqs_hz[k], g_carrier);
            l1if_c_acq_mix_dc_block_pack(g_bb_1ms, g_carrier, g_fft_in);
            hal_fft_execute_16k(&g_fft_dev, g_fft_in, g_fft_out);

            int shift = l1if_c_acq_freq_mul_scale_pack(
                g_fft_out, prn_fft, g_prod_re, g_prod_im, g_fft_in);
            hal_fft_execute_16k(&g_fft_dev, g_fft_in, g_fft_out);

            int drift_samp = (ms == 0) ? 0 : l1if_c_acq_code_drift_samples(freqs_hz[k], dt_sec);
            l1if_c_acq_accum_ifft_power_shifted(g_fft_out, shift, drift_samp, g_stream_peaks[k]);
        }
    }
    if (out_t0_ns) *out_t0_ns = t0_ns;
    return true;
}

bool l1if_c_acq_hw_acquire_stream(int prn, double center_dop_hz,
                                  double half_span_hz, double step_hz,
                                  int ms_to_process,
                                  int64_t *out_t0_ms,
                                  l1if_c_acq_result_t *out_res) {
    if (out_t0_ms) *out_t0_ms = 0;
    if (!out_res) return false;
    memset(out_res, 0, sizeof(*out_res));
    out_res->target_prn = prn;
    if (ms_to_process < 1) return false;
    if (ms_to_process > L1IF_ACQ_MAX_MS) ms_to_process = L1IF_ACQ_MAX_MS;
    if (step_hz < 50.0) step_hz = 250.0;
    if (half_span_hz < 0.0) half_span_hz = 0.0;

    int half_n = (int)floor((half_span_hz + 1e-6) / step_hz);
    double start_hz = center_dop_hz - ((double)half_n * step_hz);
    int total_bins = (2 * half_n) + 1;

    pthread_mutex_lock(&g_hw_mtx);
    if (!ensure_fft_open_locked()) {
        pthread_mutex_unlock(&g_hw_mtx);
        return false;
    }
    hal_snap_dev_t snap;
    if (!hal_snap_open(&snap)) {
        pthread_mutex_unlock(&g_hw_mtx);
        return false;
    }

    hal_fft_lock(&g_fft_dev);
    const struct ComplexSample *prn_fft = get_prn_spectrum_locked(prn);
    if (prn_fft[0].i == 0 && prn_fft[0].q == 0) {
        hal_fft_unlock(&g_fft_dev);
        hal_snap_close(&snap);
        pthread_mutex_unlock(&g_hw_mtx);
        return false;
    }

    float best_snr = 0.0f;
    double best_doppler = center_dop_hz;
    int best_idx = 0;
    int64_t best_t0_ns = mono_ns_now();
    bool have_interior_vernier = false;
    double v_a_minus = 0.0, v_a0 = 0.0, v_a_plus = 0.0;
    bool stream_ok = true;

    for (int b0 = 0; b0 < total_bins && stream_ok; b0 += L1IF_ACQ_STREAM_MAX_BINS) {
        int chunk_n = total_bins - b0;
        if (chunk_n > L1IF_ACQ_STREAM_MAX_BINS) chunk_n = L1IF_ACQ_STREAM_MAX_BINS;

        double freqs[L1IF_ACQ_STREAM_MAX_BINS];
        for (int k = 0; k < chunk_n; ++k) freqs[k] = start_hz + ((double)(b0 + k) * step_hz);

        int64_t chunk_t0_ns = 0;
        if (!stream_accum_bins_locked(&snap, freqs, chunk_n, ms_to_process, prn_fft, &chunk_t0_ns)) {
            stream_ok = false;
            break;
        }

        for (int k = 0; k < chunk_n; ++k) {
            int max_idx = 0;
            double snr = l1if_c_acq_peak_and_snr(g_stream_peaks[k], -1, &max_idx);
            if ((float)snr > best_snr) {
                best_snr = (float)snr;
                best_doppler = freqs[k];
                best_idx = max_idx;
                best_t0_ns = chunk_t0_ns;
                have_interior_vernier = (step_hz <= 250.0 && k > 0 && (k + 1) < chunk_n);
                if (have_interior_vernier) {
                    v_a_minus = sqrt(l1if_c_acq_peak_and_snr(g_stream_peaks[k - 1], max_idx, NULL));
                    v_a0      = sqrt(snr);
                    v_a_plus  = sqrt(l1if_c_acq_peak_and_snr(g_stream_peaks[k + 1], max_idx, NULL));
                }
            }
        }
    }

    float vernier_th = l1if_c_acq_vernier_threshold(ms_to_process);
    if (stream_ok && best_snr > vernier_th) {
        if (have_interior_vernier) {
            best_doppler = l1if_c_acq_parabolic_doppler(best_doppler, step_hz, v_a_minus, v_a0, v_a_plus);
        } else {
            double v_step = step_hz * 0.5;
            if (v_step < 100.0) v_step = 100.0;
            if (v_step > 250.0) v_step = 250.0;
            double v_freqs[3] = { best_doppler - v_step, best_doppler, best_doppler + v_step };
            int v_ms = (ms_to_process > 5) ? 5 : ms_to_process;
            int64_t v_t0_ns = 0;
            if (stream_accum_bins_locked(&snap, v_freqs, 3, v_ms, prn_fft, &v_t0_ns)) {
                int mid_idx = 0;
                double s0 = l1if_c_acq_peak_and_snr(g_stream_peaks[1], -1, &mid_idx);
                double sm = l1if_c_acq_peak_and_snr(g_stream_peaks[0], mid_idx, NULL);
                double sp = l1if_c_acq_peak_and_snr(g_stream_peaks[2], mid_idx, NULL);
                best_doppler = l1if_c_acq_parabolic_doppler(best_doppler, v_step,
                                                            sqrt(sm), sqrt(s0), sqrt(sp));
            }
        }
    }

    hal_fft_unlock(&g_fft_dev);
    hal_snap_close(&snap);
    pthread_mutex_unlock(&g_hw_mtx);

    if (out_t0_ms) *out_t0_ms = best_t0_ns / 1000000LL;
    if (stream_ok) {
        l1if_c_acq_finalize_result_ms(prn, best_doppler, best_snr, best_idx, ms_to_process, out_res);
    }
    return stream_ok;
}

void l1if_c_acq_hw_shutdown(void) {
    pthread_mutex_lock(&g_hw_mtx);
    if (g_fft_initialized) {
        hal_fft_close(&g_fft_dev);
        g_fft_initialized = false;
    }
    pthread_mutex_unlock(&g_hw_mtx);
}
