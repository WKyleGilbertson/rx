#include "nav_search_c.h"
#include "l1if_hal.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>

#define L1IF_ACQ_PRN_CACHE_SLOTS 36

static pthread_mutex_t g_hw_mtx = PTHREAD_MUTEX_INITIALIZER;
static hal_fft_dev_t g_fft_dev = { -1, NULL, NULL, NULL, NULL };
static bool g_fft_initialized = false;

static struct ComplexSample g_scan_bb[L1IF_ACQ_MAX_MS * L1IF_ACQ_SAMPLES_PER_MS];
static struct ComplexSample g_handoff_bb[L1IF_ACQ_MAX_MS * L1IF_ACQ_SAMPLES_PER_MS];

static struct ComplexSample g_carrier[L1IF_ACQ_SAMPLES_PER_MS];
static uint32_t g_fft_in[L1IF_ACQ_FFT_SIZE];
static uint32_t g_fft_out[L1IF_ACQ_FFT_SIZE];
static int32_t  g_prod_re[L1IF_ACQ_FFT_SIZE];
static int32_t  g_prod_im[L1IF_ACQ_FFT_SIZE];
static uint64_t g_peaks[L1IF_ACQ_FFT_SIZE];

static struct ComplexSample g_prn_spec[L1IF_ACQ_PRN_CACHE_SLOTS][L1IF_ACQ_FFT_SIZE];
static bool g_prn_spec_valid[L1IF_ACQ_PRN_CACHE_SLOTS];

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

static double eval_freq_locked(double freq_hz, int fixed_idx,
                               const struct ComplexSample *baseband,
                               int ms_to_process,
                               const struct ComplexSample *prn_fft,
                               float *best_snr, double *best_doppler, int *best_idx) {
    l1if_c_acq_generate_carrier(freq_hz, g_carrier);
    memset(g_peaks, 0, sizeof(g_peaks));

    for (int ms = 0; ms < ms_to_process; ++ms) {
        const struct ComplexSample *bb_ms = &baseband[ms * L1IF_ACQ_SAMPLES_PER_MS];
        l1if_c_acq_mix_dc_block_pack(bb_ms, g_carrier, g_fft_in);
        hal_fft_execute_16k(&g_fft_dev, g_fft_in, g_fft_out);

        int shift = l1if_c_acq_freq_mul_scale_pack(g_fft_out, prn_fft, g_prod_re, g_prod_im, g_fft_in);
        hal_fft_execute_16k(&g_fft_dev, g_fft_in, g_fft_out);
        l1if_c_acq_accum_ifft_power(g_fft_out, shift, g_peaks);
    }

    int max_idx = 0;
    double snr = l1if_c_acq_peak_and_snr(g_peaks, fixed_idx, &max_idx);
    if (fixed_idx >= 0 && fixed_idx < L1IF_ACQ_SAMPLES_PER_MS) return snr;

    if ((float)snr > *best_snr) {
        *best_snr = (float)snr;
        *best_doppler = freq_hz;
        *best_idx = max_idx;
    }
    return snr;
}

bool l1if_c_acq_hw_capture(bool is_handoff, int ms_to_process,
                           const struct ComplexSample **out_bb) {
    if (!out_bb) return false;
    *out_bb = NULL;
    if (ms_to_process < 1) ms_to_process = 1;
    if (ms_to_process > L1IF_ACQ_MAX_MS) ms_to_process = L1IF_ACQ_MAX_MS;

    struct ComplexSample *buf = is_handoff ? g_handoff_bb : g_scan_bb;
    pthread_mutex_lock(&g_hw_mtx);
    bool ok = hal_snap_capture_ms(ms_to_process, buf);
    pthread_mutex_unlock(&g_hw_mtx);
    if (ok) *out_bb = buf;
    return ok;
}

void l1if_c_acq_hw_acquire(int prn, int min_bin, int max_bin,
                           const struct ComplexSample *baseband,
                           int ms_to_process,
                           l1if_c_acq_result_t *out_res) {
    if (!out_res) return;
    memset(out_res, 0, sizeof(*out_res));
    out_res->target_prn = prn;
    if (!baseband || ms_to_process < 1) return;
    if (ms_to_process > L1IF_ACQ_MAX_MS) ms_to_process = L1IF_ACQ_MAX_MS;

    pthread_mutex_lock(&g_hw_mtx);
    if (!ensure_fft_open_locked()) {
        pthread_mutex_unlock(&g_hw_mtx);
        return;
    }

    hal_fft_lock(&g_fft_dev);
    const struct ComplexSample *prn_fft = get_prn_spectrum_locked(prn);
    if (prn_fft[0].i == 0 && prn_fft[0].q == 0) {
        hal_fft_unlock(&g_fft_dev);
        pthread_mutex_unlock(&g_hw_mtx);
        return;
    }

    float best_snr = 0.0f;
    double best_doppler = 0.0;
    int best_idx = 0;

    for (int bin = min_bin; bin <= max_bin; ++bin) {
        eval_freq_locked((double)(bin * 500), -1, baseband, ms_to_process,
                         prn_fft, &best_snr, &best_doppler, &best_idx);
    }

    if (best_snr > 10.5f) {
        const double step_hz = 250.0;
        double f0 = best_doppler;
        double a0 = sqrt((double)best_snr);
        double a_minus = sqrt(eval_freq_locked(f0 - step_hz, best_idx, baseband, ms_to_process,
                                               prn_fft, &best_snr, &best_doppler, &best_idx));
        double a_plus  = sqrt(eval_freq_locked(f0 + step_hz, best_idx, baseband, ms_to_process,
                                               prn_fft, &best_snr, &best_doppler, &best_idx));
        if (a_plus > a0 && a_plus >= a_minus) {
            a_minus = a0; a0 = a_plus; f0 += step_hz;
            a_plus = sqrt(eval_freq_locked(f0 + step_hz, best_idx, baseband, ms_to_process,
                                           prn_fft, &best_snr, &best_doppler, &best_idx));
        } else if (a_minus > a0 && a_minus > a_plus) {
            a_plus = a0; a0 = a_minus; f0 -= step_hz;
            a_minus = sqrt(eval_freq_locked(f0 - step_hz, best_idx, baseband, ms_to_process,
                                            prn_fft, &best_snr, &best_doppler, &best_idx));
        }
        if ((float)(a0 * a0) > best_snr) best_snr = (float)(a0 * a0);
        best_doppler = l1if_c_acq_parabolic_doppler(f0, step_hz, a_minus, a0, a_plus);
    }

    hal_fft_unlock(&g_fft_dev);
    pthread_mutex_unlock(&g_hw_mtx);

    l1if_c_acq_finalize_result(prn, best_doppler, best_snr, best_idx, out_res);
}

void l1if_c_acq_hw_shutdown(void) {
    pthread_mutex_lock(&g_hw_mtx);
    if (g_fft_initialized) {
        hal_fft_close(&g_fft_dev);
        g_fft_initialized = false;
    }
    pthread_mutex_unlock(&g_hw_mtx);
}
