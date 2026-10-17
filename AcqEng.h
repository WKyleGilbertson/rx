#pragma once
#include <vector>
#include <cstdint>
#include <string>
#include <functional>
#include "L1IFUtil.h"
#include "tracking_ipc.h"

struct AcquisitionResult {
    bool found;
    int target_prn;
    double doppler_hz;
    int sample_idx;
    float snr;
    int optimal_chip;
    float code_nco;
    double code_phase; // Added to smoothly pass to the hardware refiner
};

class AcquisitionEngine {
public:
    AcquisitionEngine();
    ~AcquisitionEngine();

    // Stage 1: Software FFT
    AcquisitionResult acquire_target(int prn, int min_bin, int max_bin, const std::vector<ComplexSample> &baseband, int ms_to_process);
    std::vector<ComplexSample> capture_baseband(int snap_fd, int ms_to_process);

    // Stage 2: Hardware Refinement on Channel 7
    AcquisitionResult refine_target(int prn, double coarse_doppler, double coarse_chip, 
                                SpscRingBuffer<TrackingEpochSnapshot, RING_BUFFER_SIZE>* ring_buffer,
                                std::function<void(const TrackingEpochSnapshot&)> on_epoch = nullptr);

private:
    int uio_fd;
    int spc_fd; // Added for Channel 7 hardware sweep
    void *map_base;
    volatile uint32_t *ctrl_reg;
    volatile uint32_t *data_in;
    volatile uint32_t *data_out;

    std::vector<ComplexSample> load_prn_spectrum(int prn);
    std::vector<ComplexSample> load_carrier_bin(int bin);
};