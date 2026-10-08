#pragma once
#include <vector>
#include <cstdint>
#include <string>
#include "L1IFUtil.h"

struct AcquisitionResult
{
    bool found;
    int target_prn;
    int doppler_hz;
    int sample_idx;
    float snr;
    int optimal_chip;
    float code_nco;
};

class AcquisitionEngine
{
public:
    AcquisitionEngine();
    ~AcquisitionEngine();

    AcquisitionResult acquire_target(int prn, int min_bin, int max_bin, const std::vector<ComplexSample> &baseband, int ms_to_process);
    std::vector<ComplexSample> capture_baseband(int snap_fd, int ms_to_process);

private:
    int uio_fd;
    void *map_base;
    volatile uint32_t *ctrl_reg;
    volatile uint32_t *data_in;
    volatile uint32_t *data_out;

    std::vector<ComplexSample> load_prn_spectrum(int prn);
    std::vector<ComplexSample> load_carrier_bin(int bin);
};