#define _GNU_SOURCE
#include <math.h>
#include <string.h>
#include "trkchan.h"
#include "l1if_hal.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static inline uint32_t hz_to_nco(double freq_hz)
{
    return l1if_hz_to_nco(freq_hz);
}

static void calculate_loop_coeffs(channel_tracker_t *trk, float carr_Bn, float code_Bn)
{
    float zeta = 0.707f;
    float T = 0.001f;
    float carr_omega = (carr_Bn * 8.0f * zeta) / (4.0f * zeta * zeta + 1.0f);
    trk->carr_tau1 = carr_omega * carr_omega * T;
    trk->carr_tau2 = 1.414f * carr_omega;
    float code_omega = (code_Bn * 8.0f * zeta) / (4.0f * zeta * zeta + 1.0f);
    trk->code_tau1 = code_omega * code_omega * T;
    trk->code_tau2 = 1.414f * code_omega;
}

void trk_chan_init(channel_tracker_t *trk, float initial_doppler_hz)
{
    memset(trk, 0, sizeof(channel_tracker_t));

    trk->initial_doppler_hz = initial_doppler_hz;
    trk->carr_freq_basis = (float)L1IF_IF_HZ;
    trk->code_freq_basis = (float)L1IF_CODE_HZ;

    trk->old_carr_nco = initial_doppler_hz;
    trk->old_code_nco = 0.0f;
    trk->fll_integrator = initial_doppler_hz;

    trk->use_fll = true;
    trk->enable_carrier = true;
    trk->enable_code = true;

    trk->current_commanded_freq = trk->carr_freq_basis + initial_doppler_hz;
    trk->doppler_hz = initial_doppler_hz;

    trk->base_carr_nco = hz_to_nco((double)trk->carr_freq_basis);
    trk->base_code_nco = hz_to_nco((double)trk->code_freq_basis);

    calculate_loop_coeffs(trk, 40.0f, 2.0f);
}

static void update_state_machine(channel_tracker_t *trk)
{
    if (trk->use_fll)
    {
        calculate_loop_coeffs(trk, 40.0f, 2.0f);
        if (trk->tracked_ms > 250)
        {
            trk->use_fll = false;
        }
    }
    else
    {
        if (trk->filtered_pli > 0.65f)
            calculate_loop_coeffs(trk, 8.0f, 2.0f);
        else if (trk->filtered_pli > 0.25f)
            calculate_loop_coeffs(trk, 12.0f, 5.0f);
        else
            calculate_loop_coeffs(trk, 15.0f, 10.0f);
    }
}

channel_nco_update_t trk_chan_process_epoch(channel_tracker_t *trk, const struct spc_channel_data *ch, uint8_t channel_idx)
{
    trk->tracked_ms++;
    update_state_machine(trk);

    // Double precision to avoid overflow during power calculation
    double ip_d = (double)ch->ip;
    double qp_d = (double)ch->qp;
    double in_d = (double)ch->in;
    double qn_d = (double)ch->qn;
    
    float signal_power = (float)(ip_d * ip_d + qp_d * qp_d);
    float noise_power  = (float)(in_d * in_d + qn_d * qn_d);
    if (noise_power < 1.0f) noise_power = 1.0f;

    float inst_cn0 = 10.0f * log10f(signal_power / noise_power) + 30.0f;
    if (trk->current_cn0_dbhz == 0.0f) trk->current_cn0_dbhz = inst_cn0;
    else trk->current_cn0_dbhz = 0.99f * trk->current_cn0_dbhz + 0.01f * inst_cn0;

    // PIPELINE WARMUP
    if (trk->tracked_ms <= 3)
    {
        trk->prev_pi = ch->ip;
        trk->prev_pq = ch->qp;
        channel_nco_update_t upd = {0};
        upd.channel_idx = channel_idx;
        upd.carr_freq = hz_to_nco((double)trk->carr_freq_basis + (double)trk->old_carr_nco);
        upd.code_freq = hz_to_nco((double)trk->code_freq_basis + (double)trk->old_code_nco - ((double)trk->doppler_hz / 1540.0));
        return upd;
    }

    double prev_pi_d = (double)trk->prev_pi;
    double prev_pq_d = (double)trk->prev_pq;
    
    float dot = (float)(ip_d * prev_pi_d + qp_d * prev_pq_d);
    float cross = (float)(qp_d * prev_pi_d - ip_d * prev_pq_d);
    float fllErrorRad = atan2f(cross, dot);

    if (fllErrorRad > (float)(M_PI / 2.0f)) fllErrorRad -= (float)M_PI;
    else if (fllErrorRad < (float)(-M_PI / 2.0f)) fllErrorRad += (float)M_PI;
    float fllErrorHz = fllErrorRad * 159.1549f;

    float raw = atan2f((float)ch->qp, (float)ch->ip);
    if (raw > (float)(M_PI / 2.0f)) raw -= (float)M_PI;
    else if (raw < (float)(-M_PI / 2.0f)) raw += (float)M_PI;
    float carrErrorCycles = raw / (2.0f * (float)M_PI);

    float ie = (float)ch->ie, qe_f = (float)ch->qe;
    float il = (float)ch->il, ql_f = (float)ch->ql;
    float E2 = ie * ie + qe_f * qe_f;
    float L2 = il * il + ql_f * ql_f;
    float codeError = ((E2 + L2) > 1e-6f) ? (0.5f * (E2 - L2) / (E2 + L2)) : 0.0f;

    float current_pli = (float)((ip_d * ip_d - qp_d * qp_d) / (ip_d * ip_d + qp_d * qp_d + 1.0));
    trk->filtered_pli = 0.99f * trk->filtered_pli + 0.01f * current_pli;

    float carrNcoUpdate = trk->old_carr_nco;
    float codeNcoUpdate = trk->old_code_nco;

    if (trk->enable_carrier) {
        if (trk->use_fll) {
            trk->fll_integrator += 0.02f * fllErrorHz;
            if (trk->fll_integrator > 20000.0f) trk->fll_integrator = 20000.0f;
            if (trk->fll_integrator < -20000.0f) trk->fll_integrator = -20000.0f;

            trk->old_carr_nco = trk->fll_integrator;
            carrNcoUpdate = trk->old_carr_nco + (0.5f * fllErrorHz);
            trk->last_fll_error = fllErrorHz;
        } else {
            // FLL-assisted PLL pull-in: if Costas PLI is not yet locked (< 0.50),
            // blend a gentle FLL frequency discriminator term so residual >15 Hz offsets pull in fast
            if (trk->filtered_pli < 0.50f && trk->tracked_ms < 10000) {
                trk->old_carr_nco += 0.008f * fllErrorHz;
            }
            trk->old_carr_nco += (trk->carr_tau1 * carrErrorCycles);
            carrNcoUpdate = trk->old_carr_nco + (trk->carr_tau2 * carrErrorCycles);
            trk->last_pll_error = carrErrorCycles;
            trk->fll_integrator = trk->old_carr_nco;
        }
    }

    if (trk->enable_code) {
        trk->old_code_nco += (trk->code_tau1 * codeError);
        codeNcoUpdate = trk->old_code_nco + (trk->code_tau2 * codeError);
    }

    trk->old_carr_error = carrErrorCycles;
    trk->old_code_error = codeError;

    trk->doppler_hz = carrNcoUpdate;
    trk->current_commanded_freq = trk->carr_freq_basis + carrNcoUpdate;

    trk->prev_pi = ch->ip;
    trk->prev_pq = ch->qp;

    uint32_t doppler_carr_word = hz_to_nco((double)carrNcoUpdate);
    // Positive Doppler (approaching SV) increases code chip rate by +doppler_hz / 1540.0 Hz
    double total_code_offset = (double)codeNcoUpdate + ((double)trk->doppler_hz / 1540.0);
    uint32_t doppler_code_word = hz_to_nco(total_code_offset);;

    channel_nco_update_t upd = {0};
    upd.channel_idx = channel_idx;
    upd.carr_freq = trk->base_carr_nco + doppler_carr_word;
    upd.code_freq = trk->base_code_nco + doppler_code_word;

    return upd;
}
float trk_chan_get_doppler(const channel_tracker_t *trk) { return trk->doppler_hz; }
bool trk_chan_is_fll(const channel_tracker_t *trk) { return trk->use_fll; }
float trk_chan_get_fll_err(const channel_tracker_t *trk) { return trk->last_fll_error; }
float trk_chan_get_pll_err(const channel_tracker_t *trk) { return trk->last_pll_error; }
float trk_chan_get_cn0_dbhz(const channel_tracker_t *trk) { return trk->current_cn0_dbhz; }
float trk_chan_get_pli(const channel_tracker_t *trk) { return trk->filtered_pli; }
uint32_t trk_chan_get_tracked_ms(const channel_tracker_t *trk) {
    return (trk->tracked_ms > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : (uint32_t)trk->tracked_ms;
}