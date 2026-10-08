#pragma once
#include <cstdint>
#include <cmath>
#include "spc.h" // BeagleV hardware tracking structs
#include "L1IFUtil.h"   // ReceiverConfig parameters

class ChannelTracker {
public:
    ChannelTracker(float initial_doppler_hz);

    float get_doppler() const { return _doppler_hz; }
    bool is_fll() const { return _use_fll; }
    float get_fll_err() const { return _lastFllError; }
    float get_pll_err() const { return _lastPllError; }
    bool enable_carrier;
    bool enable_code;
    float get_cn0_dbhz() const { return _current_cn0_dbhz; }

    // Processes a 1ms hardware epoch and returns updated NCO frequencies
    channel_nco_update_t process_epoch(const spc_channel_data &ch, uint8_t channel_idx);

private:
    void update_state_machine();
    void calculate_loop_coeffs(float carr_Bn, float code_Bn);
    void adapt_bandwidth(float error_magnitude);

    float _filtered_error = 0.0f;
    float _mean_fll_error = 0.0f;
    int _pll_epochs = 0;
    float _filtered_pli = 0.0f;
    uint64_t _tracked_ms;
    bool _use_fll;

    float _initialDopplerHz, _carrFreqBasis, _codeFreqBasis;
    float _oldCarrNco, _oldCarrError;
    float _oldCodeNco, _oldCodeError;
    float _currentCommandedFreq, _doppler_hz;
    float _fll_integrator;
    float _lastFllError, _lastPllError;
    float _current_cn0_dbhz;
    int32_t _prevPi, _prevPq;

    float _carr_tau1, _carr_tau2;
    float _code_tau1, _code_tau2;
    uint32_t _base_carr_nco;
    uint32_t _base_code_nco;
};