#include "AcqEng.h"
#include "g2init.h"
#include "l1ifutil.h"

#include <cmath>
#include <vector>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/file.h>
#include <cstdio>
#include <cstdlib>
#include <algorithm>

static void generate_carrier_16368(double doppler_hz, std::vector<ComplexSample> &carrier) {
    const double dtheta = 2.0 * M_PI * (L1IF_IF_HZ + doppler_hz) / L1IF_TCXO_HZ;
    for (int n = 0; n < L1IF_SAMPLES_PER_MS; ++n) {
        double theta = dtheta * n;
        carrier[n].i = (int16_t)std::lrint(-32767.0 * std::sin(theta));
        carrier[n].q = (int16_t)std::lrint( 32767.0 * std::cos(theta));
    }
}

AcquisitionEngine::AcquisitionEngine() {
    fft_dev_.uio_fd = -1;
    fft_dev_.map_base = MAP_FAILED;
    fft_dev_.ctrl_reg = nullptr;
    fft_dev_.data_in = nullptr;
    fft_dev_.data_out = nullptr;
}

bool AcquisitionEngine::ensure_fft_open() {
    if (fft_dev_.map_base != MAP_FAILED && fft_dev_.map_base != nullptr) return true;
    if (!hal_fft_open(&fft_dev_)) {
        perror("[-] AcqEng: Failed to open /dev/uio0 via C HAL");
        return false;
    }
    return true;
}

AcquisitionEngine::~AcquisitionEngine() {
    hal_fft_close(&fft_dev_);
}

std::vector<ComplexSample> AcquisitionEngine::capture_baseband(int ms_to_process) {
    std::vector<ComplexSample> baseband(L1IF_SAMPLES_PER_MS * ms_to_process);
    if (!hal_snap_capture_ms(ms_to_process, baseband.data())) {
        return {};
    }
    return baseband;
}

std::vector<ComplexSample> AcquisitionEngine::get_prn_spectrum(int prn) {
    auto it = prn_spectrum_cache_.find(prn);
    if (it != prn_spectrum_cache_.end()) {
        return it->second;
    }

    g2init_t ca_ctx;
    g2init(&ca_ctx, (uint8_t)prn);

    std::vector<uint32_t> in_packed(L1IF_FFT_SIZE, 0);
    std::vector<uint32_t> out_packed(L1IF_FFT_SIZE, 0);
    std::vector<ComplexSample> spectrum(L1IF_FFT_SIZE);

    for (int i = 0; i < L1IF_SAMPLES_PER_MS; i++) {
        int chip_idx = (int)((double)i / L1IF_SAMPLES_PER_CHIP_D);
        if (chip_idx >= L1IF_CA_CHIPS) chip_idx = L1IF_CA_CHIPS - 1;
        int16_t chip_val = (int16_t)(ca_ctx.CODE[chip_idx] * 2048);
        in_packed[i] = (uint16_t)chip_val;
    }

    hal_fft_execute_16k(&fft_dev_, in_packed.data(), out_packed.data());

    for (int i = 0; i < L1IF_FFT_SIZE; i++) {
        uint32_t out_val = out_packed[i];
        int16_t re = (int16_t)(out_val & 0xFFFF);
        int16_t im = (int16_t)((out_val >> 16) & 0xFFFF);
        spectrum[i].i = re;
        spectrum[i].q = -im; // Complex conjugate for correlation
    }

    prn_spectrum_cache_[prn] = spectrum;
    return spectrum;
}

AcquisitionResult AcquisitionEngine::acquire_target(int prn, int min_bin, int max_bin, const std::vector<ComplexSample>& baseband, int ms_to_process) {
    AcquisitionResult res = {false, prn, 0, 0, 0.0f, 0, 0.0f, 0.0};
    if (!ensure_fft_open()) return res;

    hal_fft_lock(&fft_dev_);
    std::vector<ComplexSample> prn_fft = get_prn_spectrum(prn);
    if (prn_fft[0].i == 0 && prn_fft[0].q == 0) {
        hal_fft_unlock(&fft_dev_);
        return res;
    }

    float best_snr = 0.0f;
    double best_doppler = 0.0;
    int best_idx = 0;

    std::vector<ComplexSample> fwd_bins(L1IF_FFT_SIZE);
    std::vector<ComplexSample> carrier(L1IF_SAMPLES_PER_MS);
    std::vector<uint32_t> fft_in(L1IF_FFT_SIZE, 0);
    std::vector<uint32_t> fft_out(L1IF_FFT_SIZE, 0);

    auto eval_freq = [&](double freq_hz, int fixed_idx) -> uint64_t {
        generate_carrier_16368(freq_hz, carrier);
        std::vector<uint64_t> integrated_peaks(L1IF_FFT_SIZE, 0); 

        for (int ms = 0; ms < ms_to_process; ms++) {
            int64_t sum_i = 0, sum_q = 0;
            for (int i = 0; i < L1IF_SAMPLES_PER_MS; i++) {
                int bb_idx = (ms * L1IF_SAMPLES_PER_MS) + i;
                sum_i += baseband[bb_idx].i;
                sum_q += baseband[bb_idx].q;
            }
            float mean_i = (float)sum_i / L1IF_SAMPLES_PER_MS;
            float mean_q = (float)sum_q / L1IF_SAMPLES_PER_MS;

            for (int i = 0; i < L1IF_FFT_SIZE; i++) {
                int16_t final_i = 0, final_q = 0;
                if (i < L1IF_SAMPLES_PER_MS) {
                    int bb_idx = (ms * L1IF_SAMPLES_PER_MS) + i;
                    float bb_i = baseband[bb_idx].i - mean_i;
                    float bb_q = baseband[bb_idx].q - mean_q;
                    
                    float mix_i = (bb_i * carrier[i].i) + (bb_q * carrier[i].q);
                    float mix_q = (bb_q * carrier[i].i) - (bb_i * carrier[i].q);
                    
                    final_i = (int16_t)(mix_i / 6.0f);
                    final_q = (int16_t)(mix_q / 6.0f);
                }
                fft_in[i] = ((uint32_t)(uint16_t)final_q << 16) | (uint16_t)final_i;
            }

            hal_fft_execute_16k(&fft_dev_, fft_in.data(), fft_out.data());

            for (int i = 0; i < L1IF_FFT_SIZE; i++) {
                uint32_t out_val = fft_out[i];
                fwd_bins[i].i = out_val & 0xFFFF;
                fwd_bins[i].q = (out_val >> 16) & 0xFFFF;
            }

            std::vector<int32_t> prod_re_arr(L1IF_FFT_SIZE);
            std::vector<int32_t> prod_im_arr(L1IF_FFT_SIZE);
            int32_t max_val = 0;

            for (int i = 0; i < L1IF_FFT_SIZE; i++) {
                int32_t f_re = fwd_bins[i].i, f_im = fwd_bins[i].q;
                int32_t p_re = prn_fft[i].i,  p_im = prn_fft[i].q;

                int32_t p_r = (f_re * p_re) - (f_im * p_im);
                int32_t p_i = (f_re * p_im) + (f_im * p_re);
                p_i = -p_i; 

                prod_re_arr[i] = p_r;
                prod_im_arr[i] = p_i;
                if (std::abs(p_r) > max_val) max_val = std::abs(p_r);
                if (std::abs(p_i) > max_val) max_val = std::abs(p_i);
            }

            int shift = 0;
            while (max_val > 32767) {
                max_val >>= 1;
                shift++;
            }

            for (int i = 0; i < L1IF_FFT_SIZE; i++) {
                int16_t safe_re = prod_re_arr[i] >> shift;
                int16_t safe_im = prod_im_arr[i] >> shift;
                fft_in[i] = ((uint32_t)(uint16_t)safe_im << 16) | (uint16_t)safe_re;
            }

            hal_fft_execute_16k(&fft_dev_, fft_in.data(), fft_out.data());

            double ms_scale = std::ldexp(1.0, 2 * shift);
            for (int i = 0; i < L1IF_FFT_SIZE; i++) {
                uint32_t out_val = fft_out[i];
                int16_t raw_re = out_val & 0xFFFF;
                int16_t raw_im = -((out_val >> 16) & 0xFFFF);
                double pwr = ((double)raw_re * raw_re) + ((double)raw_im * raw_im);
                integrated_peaks[i] += pwr * ms_scale;
            }
        }

        double max_mag = 0.0;
        int max_idx = 0;
        for (int i = 0; i < RxConf::SAMPLES_PER_MS; i++) {
            if (integrated_peaks[i] > max_mag) {
                max_mag = integrated_peaks[i];
                max_idx = i;
            }
        }

        int ref_idx = (fixed_idx >= 0 && fixed_idx < RxConf::SAMPLES_PER_MS) ? fixed_idx : max_idx;
        double clean_sum = 0.0;
        int clean_cnt = 0;
        for (int i = 0; i < RxConf::SAMPLES_PER_MS; i++) {
            int dist = std::abs(i - ref_idx);
            if (dist > 16 && dist < (RxConf::SAMPLES_PER_MS - 16)) {
                clean_sum += integrated_peaks[i];
                clean_cnt++;
            }
        }

        double avg_mag = (clean_cnt > 0) ? (clean_sum / (double)clean_cnt) : 1.0;
        double snr = (avg_mag > 0.0) ? (integrated_peaks[ref_idx] / avg_mag) : 0.0;

        if (fixed_idx >= 0 && fixed_idx < RxConf::SAMPLES_PER_MS) {
            return snr;
        }

        if ((float)snr > best_snr) {
            best_snr = (float)snr;
            best_doppler = freq_hz;
            best_idx = max_idx;
        }
        return snr;
    };

    // 1. Coarse 500 Hz bin search across [min_bin..max_bin]
    for (int bin = min_bin; bin <= max_bin; ++bin) {
        eval_freq((double)(bin * 500), -1);
    }

    // 2. Fine-Doppler 250 Hz Straddle + 3-Point Parabolic Peak Interpolation (scale-invariant SNR)
    if (best_snr > 10.5f) {
        const double step_hz = 250.0;
        double f0 = best_doppler;
        double a0 = std::sqrt((double)best_snr);
        double a_minus = std::sqrt(eval_freq(f0 - step_hz, best_idx));
        double a_plus  = std::sqrt(eval_freq(f0 + step_hz, best_idx));

        if (a_plus > a0 && a_plus >= a_minus) {
            a_minus = a0;
            a0      = a_plus;
            f0     += step_hz;
            a_plus  = std::sqrt(eval_freq(f0 + step_hz, best_idx));
        } else if (a_minus > a0 && a_minus > a_plus) {
            a_plus  = a0;
            a0      = a_minus;
            f0     -= step_hz;
            a_minus = std::sqrt(eval_freq(f0 - step_hz, best_idx));
        }

        if ((float)(a0 * a0) > best_snr) {
            best_snr = (float)(a0 * a0);
        }

        double denom = a_minus - (2.0 * a0) + a_plus;
        double delta = 0.0;
        if (denom < -1e-6) {
            delta = 0.5 * (a_minus - a_plus) / denom;
            delta = std::clamp(delta, -0.5, 0.5);
        }
        best_doppler = f0 + (delta * step_hz);
    }

    hal_fft_unlock(&fft_dev_);

    if (best_snr > 10.5f) {
        res.found = true;
        res.doppler_hz = best_doppler;
        res.snr = best_snr;
        res.sample_idx = best_idx % RxConf::SAMPLES_PER_MS;
        
        int rounded_chip = (int)std::round((double)res.sample_idx / RxConf::SAMPLES_PER_CHIP_D);
        res.code_nco = RxConf::CODE_FREQ_HZ + (float)(best_doppler * (1.023 / 1575.42));
        res.optimal_chip = (RxConf::CA_CHIPS - rounded_chip + 2) % RxConf::CA_CHIPS;
        if (res.optimal_chip < 0) res.optimal_chip += RxConf::CA_CHIPS;
        
        res.code_phase = (double)res.optimal_chip;
    }
    return res;
}