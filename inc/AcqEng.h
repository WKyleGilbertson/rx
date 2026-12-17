#pragma once
#include <vector>
#include <cstdint>
#include <string>
#include <unordered_map>
#include "l1ifutil.h"
#include "l1if_hal.h"

struct AcquisitionResult {
    bool found;
    int target_prn;
    double doppler_hz;
    int sample_idx;
    float snr;
    int optimal_chip;
    float code_nco;
    double code_phase;
};

class AcquisitionEngine {
public:
    AcquisitionEngine();
    ~AcquisitionEngine();

    // Pure Software/FPGA-FFT Acquisition + Fine Vernier Refinement
    AcquisitionResult acquire_target(int prn, int min_bin, int max_bin, const std::vector<ComplexSample> &baseband, int ms_to_process);
    std::vector<ComplexSample> capture_baseband(int ms_to_process);

private:
    bool ensure_fft_open();
    hal_fft_dev_t fft_dev_;

    std::unordered_map<int, std::vector<ComplexSample>> prn_spectrum_cache_;
    std::vector<ComplexSample> get_prn_spectrum(int prn);
};