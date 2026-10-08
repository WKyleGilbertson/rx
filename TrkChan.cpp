#include "TrkChan.h"
#include <cmath>
#include <algorithm>

#define TWO_POW_32_DOUBLE 4294967296.0

static uint32_t hz_to_nco(double freq_hz)
{
    // FORCE the true TCXO clock, bypassing any errant header macros
    double val = (freq_hz / 16368000.0) * 4294967296.0;
    return (uint32_t)((int64_t)val);
}

ChannelTracker::ChannelTracker(float initial_doppler_hz)
{
    _filtered_pli = 0.0f;
    _pll_epochs = 0;
    _filtered_error = 0.0f;
    _mean_fll_error = 0.0f;
    _initialDopplerHz = initial_doppler_hz;
    _carrFreqBasis = ReceiverConfig::L1_IF_HZ;
    _codeFreqBasis = ReceiverConfig::CODE_FREQ_HZ;

    _oldCarrNco = _initialDopplerHz;
    _oldCarrError = 0.0f;
    _oldCodeNco = 0.0f;
    _oldCodeError = 0.0f;
    _fll_integrator = _initialDopplerHz;

    _prevPi = 0;
    _prevPq = 0;
    _tracked_ms = 0;

    // Both tracking loops re-enabled!
    _use_fll = true;
    enable_carrier = true;
    enable_code = true;

    _currentCommandedFreq = _carrFreqBasis + _initialDopplerHz;
    _doppler_hz = _initialDopplerHz;
    _lastFllError = 0.0f;
    _lastPllError = 0.0f;

    _base_carr_nco = hz_to_nco((double)ReceiverConfig::L1_IF_HZ);
    _base_code_nco = hz_to_nco((double)ReceiverConfig::CODE_FREQ_HZ);
}

channel_nco_update_t ChannelTracker::process_epoch(const spc_channel_data &ch, uint8_t channel_idx)
{
    _tracked_ms++;
    update_state_machine();
    // Assuming 'ch' is of type struct spc_channel_data for your active channel:
    float signal_power = (float)(ch.ip * ch.ip + ch.qp * ch.qp);
    float noise_power = (float)(ch.in * ch.in + ch.qn * ch.qn);

    if (noise_power < 1.0f)
        noise_power = 1.0f; // Guard against division by zero

    // C/N0 calculation for 1ms coherent integration (10 * log10(signal/noise) + 30)
    _current_cn0_dbhz = 10.0f * log10f(signal_power / noise_power) + 30.0f;

    // 1. TRUE PIPELINE WARMUP
    if (_tracked_ms <= 3)
    {
        channel_nco_update_t upd = {0}; // CRITICAL FIX: Zero-Initialize
        upd.channel_idx = channel_idx;
        upd.carr_freq = hz_to_nco((double)_carrFreqBasis + (double)_oldCarrNco);
        upd.code_freq = hz_to_nco((double)_codeFreqBasis + (double)_oldCodeNco + ((double)_doppler_hz / 1540.0));
        return upd;
    }

    // 2. FLL DISCRIMINATOR
    float dot = (float)(ch.ip * _prevPi + ch.qp * _prevPq);
    float cross = (float)(ch.qp * _prevPi - ch.ip * _prevPq);
    float fllErrorRad = std::atan2(cross, dot);

    if (fllErrorRad > (float)(M_PI / 2.0f))
        fllErrorRad -= (float)M_PI;
    else if (fllErrorRad < (float)(-M_PI / 2.0f))
        fllErrorRad += (float)M_PI;

    float fllErrorHz = fllErrorRad * 159.1549f;

    // 3. PLL COSTAS DISCRIMINATOR
    float raw = std::atan2((float)ch.qp, (float)ch.ip);

    if (raw > (float)(M_PI / 2.0f))
        raw -= (float)M_PI;
    else if (raw < (float)(-M_PI / 2.0f))
        raw += (float)M_PI;

    float carrErrorCycles = raw / (2.0f * (float)M_PI);

    // 4. CODE DISCRIMINATOR (0.5 Chip Spacing)
    float ie = (float)ch.ie;
    float qe_f = (float)ch.qe;
    float il = (float)ch.il;
    float ql_f = (float)ch.ql;
    float E2 = ie * ie + qe_f * qe_f;
    float L2 = il * il + ql_f * ql_f;
    float codeError = ((E2 + L2) > 1e-6f) ? (0.5f * (E2 - L2) / (E2 + L2)) : 0.0f;

    float ip_f = (float)ch.ip;
    float qp_f = (float)ch.qp;
    float current_pli = (ip_f * ip_f - qp_f * qp_f) / (ip_f * ip_f + qp_f * qp_f + 1.0f);
    _filtered_pli = 0.99f * _filtered_pli + 0.01f * current_pli;

    // 5. LOOP UPDATES
    float carrNcoUpdate = _oldCarrNco;
    float codeNcoUpdate = _oldCodeNco;

    if (enable_carrier)
    {
        if (_use_fll)
        {
            // Fast FLL with Proportional Assist
            _fll_integrator += 0.02f * fllErrorHz; // Integral path

            if (_fll_integrator > 20000.0f)
                _fll_integrator = 20000.0f;
            if (_fll_integrator < -20000.0f)
                _fll_integrator = -20000.0f;

            _oldCarrNco = _fll_integrator; // Sync carrier integrator state

            // Add proportional gain (e.g., 0.5) for a snappy <200ms pull-in
            carrNcoUpdate = _oldCarrNco + (0.5f * fllErrorHz);
            _lastFllError = fllErrorHz;
        }
        else
        {
            // Robust Position Form PLL
            _oldCarrNco += (_carr_tau1 * carrErrorCycles);                // Pure Integrator
            carrNcoUpdate = _oldCarrNco + (_carr_tau2 * carrErrorCycles); // + Proportional Command

            _lastPllError = carrErrorCycles;
            _fll_integrator = _oldCarrNco; // Keep FLL synced in case of loss of lock
        }
    }

    if (enable_code)
    {
        // Robust Position Form DLL (Eliminates the derivative noise amplification)
        _oldCodeNco += (_code_tau1 * codeError);                // Pure Integrator
        codeNcoUpdate = _oldCodeNco + (_code_tau2 * codeError); // + Proportional Command
    }

    // 6. SAVE STATE
    // CRITICAL FIX: Never overwrite _oldCarrNco or _oldCodeNco with the final proportional updates!
    _oldCarrError = carrErrorCycles;
    _oldCodeError = codeError;

    _doppler_hz = carrNcoUpdate;
    _currentCommandedFreq = _carrFreqBasis + carrNcoUpdate;

    _prevPi = ch.ip;
    _prevPq = ch.qp;

    // 7. OUTPUT COMMANDS
    uint32_t doppler_carr_word = hz_to_nco((double)carrNcoUpdate);
    double total_code_offset = (double)codeNcoUpdate + ((double)_doppler_hz / 1540.0);
    uint32_t doppler_code_word = hz_to_nco(total_code_offset);

    channel_nco_update_t upd = {0}; // CRITICAL FIX: Zero-Initialize
    upd.channel_idx = channel_idx;
    upd.carr_freq = _base_carr_nco + doppler_carr_word;
    upd.code_freq = _base_code_nco + doppler_code_word;
    // upd.code_freq = doppler_code_word; // Use the raw code word without base offset

    return upd;
}

void ChannelTracker::update_state_machine()
{
    if (_use_fll)
    {
        calculate_loop_coeffs(40.0f, 2.0f);

        if (_tracked_ms > 250)
        {
            _use_fll = false;
            printf("[TRACKER] Lock detected! Transitioning to dynamic PLL.\n");
        }
    }
    else
    {
        if (_filtered_pli > 0.65f)
            calculate_loop_coeffs(8.0f, 2.0f);
        else if (_filtered_pli > 0.25f)
            calculate_loop_coeffs(12.0f, 5.0f);
        else
            calculate_loop_coeffs(15.0f, 10.0f);
    }
}

void ChannelTracker::adapt_bandwidth(float error_magnitude)
{
    _filtered_error = 0.95f * _filtered_error + 0.05f * error_magnitude;

    float max_bn = _use_fll ? 40.0f : 20.0f;
    float min_bn = _use_fll ? 10.0f : 2.0f;

    float normalized_error = std::min(_filtered_error / 20.0f, 1.0f);
    float adaptive_bn = min_bn + (max_bn - min_bn) * normalized_error;

    calculate_loop_coeffs(adaptive_bn, adaptive_bn * 0.5f);
}

void ChannelTracker::calculate_loop_coeffs(float carr_Bn, float code_Bn)
{
    float zeta = 0.707f;
    float T = 0.001f;

    float carr_omega = (carr_Bn * 8.0f * zeta) / (4.0f * zeta * zeta + 1.0f);
    _carr_tau1 = carr_omega * carr_omega * T;
    _carr_tau2 = 1.414f * carr_omega;

    float code_omega = (code_Bn * 8.0f * zeta) / (4.0f * zeta * zeta + 1.0f);
    _code_tau1 = code_omega * code_omega * T;
    _code_tau2 = 1.414f * code_omega;
}