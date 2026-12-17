#include "AcqEng.h"
#include "acq_eng_c.h"
#include <cmath>
#include <cstdio>
#include <sys/mman.h>
#include <vector>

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
    if (!hal_snap_capture_ms(ms_to_process, baseband.data())) return {};
    return baseband;
}

std::vector<ComplexSample> AcquisitionEngine::get_prn_spectrum(int prn) {
    auto it = prn_spectrum_cache_.find(prn);
    if (it != prn_spectrum_cache_.end()) return it->second;

    std::vector<uint32_t> in_packed(L1IF_FFT_SIZE, 0);
    std::vector<uint32_t> out_packed(L1IF_FFT_SIZE, 0);
    std::vector<ComplexSample> spectrum(L1IF_FFT_SIZE);

    l1if_c_acq_pack_prn_code((uint8_t)prn, in_packed.data());
    hal_fft_execute_16k(&fft_dev_, in_packed.data(), out_packed.data());
    l1if_c_acq_unpack_prn_conj(out_packed.data(), spectrum.data());

    prn_spectrum_cache_[prn] = spectrum;
    return spectrum;
}

AcquisitionResult AcquisitionEngine::acquire_target(int prn, int min_bin, int max_bin,
                                                    const std::vector<ComplexSample>& baseband,
                                                    int ms_to_process) {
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

    std::vector<ComplexSample> carrier(L1IF_SAMPLES_PER_MS);
    std::vector<uint32_t> fft_in(L1IF_FFT_SIZE, 0);
    std::vector<uint32_t> fft_out(L1IF_FFT_SIZE, 0);
    std::vector<int32_t> prod_re(L1IF_FFT_SIZE, 0);
    std::vector<int32_t> prod_im(L1IF_FFT_SIZE, 0);

    auto eval_freq = [&](double freq_hz, int fixed_idx) -> double {
        l1if_c_acq_generate_carrier(freq_hz, carrier.data());
        std::vector<uint64_t> integrated_peaks(L1IF_FFT_SIZE, 0);

        for (int ms = 0; ms < ms_to_process; ms++) {
            const ComplexSample* bb_ms = &baseband[ms * L1IF_SAMPLES_PER_MS];
            l1if_c_acq_mix_dc_block_pack(bb_ms, carrier.data(), fft_in.data());
            hal_fft_execute_16k(&fft_dev_, fft_in.data(), fft_out.data());

            int shift = l1if_c_acq_freq_mul_scale_pack(
                fft_out.data(), prn_fft.data(), prod_re.data(), prod_im.data(), fft_in.data());
            hal_fft_execute_16k(&fft_dev_, fft_in.data(), fft_out.data());
            l1if_c_acq_accum_ifft_power(fft_out.data(), shift, integrated_peaks.data());
        }

        int max_idx = 0;
        double snr = l1if_c_acq_peak_and_snr(integrated_peaks.data(), fixed_idx, &max_idx);
        if (fixed_idx >= 0 && fixed_idx < L1IF_SAMPLES_PER_MS) return snr;

        if ((float)snr > best_snr) {
            best_snr = (float)snr;
            best_doppler = freq_hz;
            best_idx = max_idx;
        }
        return snr;
    };

    for (int bin = min_bin; bin <= max_bin; ++bin) {
        eval_freq((double)(bin * 500), -1);
    }

    if (best_snr > 10.5f) {
        const double step_hz = 250.0;
        double f0 = best_doppler;
        double a0 = std::sqrt((double)best_snr);
        double a_minus = std::sqrt(eval_freq(f0 - step_hz, best_idx));
        double a_plus  = std::sqrt(eval_freq(f0 + step_hz, best_idx));

        if (a_plus > a0 && a_plus >= a_minus) {
            a_minus = a0;
            a0 = a_plus;
            f0 += step_hz;
            a_plus = std::sqrt(eval_freq(f0 + step_hz, best_idx));
        } else if (a_minus > a0 && a_minus > a_plus) {
            a_plus = a0;
            a0 = a_minus;
            f0 -= step_hz;
            a_minus = std::sqrt(eval_freq(f0 - step_hz, best_idx));
        }

        if ((float)(a0 * a0) > best_snr) best_snr = (float)(a0 * a0);
        best_doppler = l1if_c_acq_parabolic_doppler(f0, step_hz, a_minus, a0, a_plus);
    }

    hal_fft_unlock(&fft_dev_);

    l1if_c_acq_result_t c_res{};
    l1if_c_acq_finalize_result(prn, best_doppler, best_snr, best_idx, &c_res);
    res.found        = c_res.found;
    res.target_prn   = c_res.target_prn;
    res.doppler_hz   = c_res.doppler_hz;
    res.sample_idx   = c_res.sample_idx;
    res.snr          = c_res.snr;
    res.optimal_chip = c_res.optimal_chip;
    res.code_nco     = c_res.code_nco;
    res.code_phase   = c_res.code_phase;
    return res;
}
