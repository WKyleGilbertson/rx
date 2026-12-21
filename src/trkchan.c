#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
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
    float T = (float)spc_nms_to_ms(trk->nms) * 0.001f;
    float carr_omega = (carr_Bn * 8.0f * zeta) / (4.0f * zeta * zeta + 1.0f);
    trk->carr_tau1 = carr_omega * carr_omega * T;
    trk->carr_tau2 = 1.414f * carr_omega;
    float code_omega = (code_Bn * 8.0f * zeta) / (4.0f * zeta * zeta + 1.0f);
    trk->code_tau1 = code_omega * code_omega * T;
    trk->code_tau2 = 1.414f * code_omega;
}

void trk_chan_init_cfg(channel_tracker_t *trk,
                       float initial_doppler_hz,
                       uint8_t prn,
                       uint8_t target_spacing,
                       uint8_t max_nms)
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

    /* Always start acquisition & pull-in at wide spacing (8 clocks) and 1 ms PDI (nms = 0) */
    trk->prn = prn;
    trk->is_sbas = (prn >= 120U);
    trk->spacing = (uint8_t)SPC_SPACING_DEFAULT;
    trk->nms = (uint8_t)SPC_NMS_1MS;
    trk->target_spacing = spc_clamp_spacing(target_spacing);
    trk->max_nms = spc_clamp_nms_for_prn(prn, max_nms);
    trk->edge_period = trk->is_sbas ? 2U : 20U;

    trk->last_upd.carr_freq = trk->base_carr_nco + hz_to_nco((double)initial_doppler_hz);
    trk->last_upd.code_freq = trk->base_code_nco + hz_to_nco((double)initial_doppler_hz / 1540.0);

    calculate_loop_coeffs(trk, 40.0f, 2.0f);
}

void trk_chan_init(channel_tracker_t *trk, float initial_doppler_hz)
{
    trk_chan_init_cfg(trk, initial_doppler_hz, 0U,
                      (uint8_t)SPC_SPACING_DEFAULT, (uint8_t)SPC_NMS_1MS);
}

static void update_state_machine(channel_tracker_t *trk)
{
    if (trk->use_fll) {
        calculate_loop_coeffs(trk, 40.0f, 2.0f);
        if (trk->tracked_ms > 250ULL) {
            trk->use_fll = false;
        }
        return;
    }

    if (trk->filtered_pli > 0.65f) {
        float carr_bn = (trk->nms >= SPC_NMS_10MS) ? 5.0f :
                        (trk->nms >= SPC_NMS_5MS)  ? 6.0f : 8.0f;
        float code_bn = (trk->spacing < SPC_SPACING_DEFAULT) ? 1.5f : 2.0f;
        calculate_loop_coeffs(trk, carr_bn, code_bn);
    } else if (trk->filtered_pli > 0.25f) {
        calculate_loop_coeffs(trk, 12.0f, 5.0f);
    } else {
        calculate_loop_coeffs(trk, 15.0f, 10.0f);
    }
}

static void update_cn0_pdi(channel_tracker_t *trk, double signal_power_d,
                           double noise_power_d, uint8_t pdi_ms, float alpha)
{
    /*
     * Unbiased PDI-invariant C/N0 from software-summed Prompt (IP,QP) and 1 ms Noise (IN,QN):
     *   E[sum(IP)^2 + sum(QP)^2] = N_ms^2 * S_1ms + N_ms * N_1ms
     *   E[sum(IN^2 + QN^2)]      = N_ms * N_1ms  (winsorized at 8x EMA after 20-epoch warmup)
     */
    double pdi_d = (double)pdi_ms;
    double norm_noise = noise_power_d / pdi_d;
    if (norm_noise < 1.0) norm_noise = 1.0;
    if (trk->cn0_samples >= 20U && norm_noise > 8.0 * trk->ema_noise_pwr) {
        norm_noise = 8.0 * trk->ema_noise_pwr;
    }
    double sig_excess = signal_power_d - (norm_noise * pdi_d);
    if (sig_excess < 0.0) sig_excess = 0.0;
    double norm_sig = sig_excess / (pdi_d * pdi_d);
    double a_d = (double)alpha;

    if (!trk->cn0_initialized) {
        trk->ema_sig_pwr = norm_sig;
        trk->ema_noise_pwr = norm_noise;
        trk->cn0_samples = 1U;
        trk->cn0_initialized = true;
    } else {
        trk->ema_sig_pwr = (1.0 - a_d) * trk->ema_sig_pwr + a_d * norm_sig;
        trk->ema_noise_pwr = (1.0 - a_d) * trk->ema_noise_pwr + a_d * norm_noise;
        if (trk->cn0_samples < 65535U) trk->cn0_samples++;
    }

    double denom = (trk->ema_noise_pwr > 1.0) ? trk->ema_noise_pwr : 1.0;
    double snr_1ms = trk->ema_sig_pwr / denom;
    if (snr_1ms < 1e-3) snr_1ms = 1e-3;
    trk->current_cn0_dbhz = (float)(10.0 * log10(snr_1ms) + 30.0);
}

channel_nco_update_t trk_chan_process_epoch(channel_tracker_t *trk,
                                            const struct spc_channel_data *ch,
                                            uint8_t channel_idx)
{
    trk->tracked_ms++;
    trk->pdi_updated = false;
    int ca_epochs = trk_pdi_advance_epoch_phase(trk, ch->epoch_idx);

    /* Pipeline warmup (always at nms = 0, 1 ms hardware dumps) */
    if (trk->tracked_ms <= 3ULL) {
        trk_pdi_reset_accum(trk);
        trk->prev_pi = (int64_t)ch->ip;
        trk->prev_pq = (int64_t)ch->qp;
        trk->prev_1ms_ip = ch->ip;
        channel_nco_update_t upd;
        memset(&upd, 0, sizeof(upd));
        upd.channel_idx = channel_idx;
        upd.carr_freq = hz_to_nco((double)trk->carr_freq_basis + (double)trk->old_carr_nco);
        upd.code_freq = hz_to_nco((double)trk->code_freq_basis + (double)trk->old_code_nco +
                                  ((double)trk->doppler_hz / 1540.0));
        trk->last_upd = upd;
        trk->pdi_updated = true;
        return upd;
    }

    /* Observe 1 ms GPS bit / SBAS symbol flips while at 1 ms PDI */
    trk_pdi_observe_edge_1ms(trk, ch->ip, trk->prev_1ms_ip, ca_epochs);
    trk->prev_1ms_ip = ch->ip;

    /* Software coherent I/Q accumulation over active_pdi_ms 1 ms hardware dumps */
    uint8_t pdi_ms = spc_nms_to_ms(trk->nms);
    if (trk_pdi_handle_rollover_or_wait(trk, pdi_ms, ca_epochs)) {
        trk->last_upd.channel_idx = channel_idx;
        return trk->last_upd;
    }

    double in1_d = (double)ch->in, qn1_d = (double)ch->qn;
    double n1_pwr = in1_d * in1_d + qn1_d * qn1_d;
    if (trk->cn0_samples >= 20U && n1_pwr > 8.0 * trk->ema_noise_pwr) {
        n1_pwr = 8.0 * trk->ema_noise_pwr;
    }
    trk->acc_ip += (int64_t)ch->ip; trk->acc_qp += (int64_t)ch->qp;
    trk->acc_ie += (int64_t)ch->ie; trk->acc_qe += (int64_t)ch->qe;
    trk->acc_il += (int64_t)ch->il; trk->acc_ql += (int64_t)ch->ql;
    trk->acc_in += (int64_t)ch->in; trk->acc_qn += (int64_t)ch->qn;
    trk->acc_noise_pwr += n1_pwr;
    trk->acc_count++;

    if (trk->acc_count < pdi_ms) {
        /* Sub-epoch: hold NCO commands constant until coherent window completes */
        trk_pdi_step_subepoch(trk, ca_epochs);
        trk->last_upd.channel_idx = channel_idx;
        return trk->last_upd;
    }

    /* Coherent window complete: snapshot sums and reset accumulators */
    int64_t sum_ip = trk->acc_ip;
    int64_t sum_qp = trk->acc_qp;
    double ip_d = (double)sum_ip, qp_d = (double)sum_qp;
    double ie_d = (double)trk->acc_ie, qe_d = (double)trk->acc_qe;
    double il_d = (double)trk->acc_il, ql_d = (double)trk->acc_ql;
    double signal_power_d = ip_d * ip_d + qp_d * qp_d;
    double noise_power_d  = trk->acc_noise_pwr;
    trk_pdi_reset_accum(trk);

    trk->pdi_updated = true;
    update_state_machine(trk);

    float T_sec = (float)pdi_ms * 0.001f;
    float ema_alpha = 1.0f - expf(-T_sec / 0.100f);
    update_cn0_pdi(trk, signal_power_d, noise_power_d, pdi_ms, ema_alpha);

    float fllErrorHz = 0.0f;
    if (trk->pdi_guard > 0U) {
        trk->pdi_guard--;
    } else {
        double prev_pi_d = (double)trk->prev_pi;
        double prev_pq_d = (double)trk->prev_pq;
        float dot = (float)(ip_d * prev_pi_d + qp_d * prev_pq_d);
        float cross = (float)(qp_d * prev_pi_d - ip_d * prev_pq_d);
        float fllErrorRad = atan2f(cross, dot);
        if (fllErrorRad > (float)(M_PI / 2.0)) fllErrorRad -= (float)M_PI;
        else if (fllErrorRad < (float)(-M_PI / 2.0)) fllErrorRad += (float)M_PI;
        fllErrorHz = fllErrorRad / (2.0f * (float)M_PI * T_sec);
    }

    float raw = atan2f((float)qp_d, (float)ip_d);
    if (raw > (float)(M_PI / 2.0)) raw -= (float)M_PI;
    else if (raw < (float)(-M_PI / 2.0)) raw += (float)M_PI;
    float carrErrorCycles = raw / (2.0f * (float)M_PI);

    /* Spacing-compensated normalized EMLP DLL discriminator (unit slope = 1.0 chip/chip) */
    double E2 = ie_d * ie_d + qe_d * qe_d;
    double L2 = il_d * il_d + ql_d * ql_d;
    float half_sp_chips = (float)spc_clamp_spacing(trk->spacing) / (float)SPC_CLOCKS_PER_CHIP;
    float dll_scale = 0.5f * (1.0f - half_sp_chips);
    float codeError = ((E2 + L2) > 1e-6) ? (dll_scale * (float)((E2 - L2) / (E2 + L2))) : 0.0f;

    float current_pli = (float)((ip_d * ip_d - qp_d * qp_d) / (signal_power_d + 1.0));
    trk->filtered_pli = (1.0f - ema_alpha) * trk->filtered_pli + ema_alpha * current_pli;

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
            if (trk->filtered_pli < 0.50f && trk->tracked_ms < 10000ULL && trk->nms == SPC_NMS_1MS) {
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
    trk->prev_pi = sum_ip;
    trk->prev_pq = sum_qp;

    uint32_t doppler_carr_word = hz_to_nco((double)carrNcoUpdate);
    double total_code_offset = (double)codeNcoUpdate + ((double)trk->doppler_hz / 1540.0);
    uint32_t doppler_code_word = hz_to_nco(total_code_offset);

    channel_nco_update_t upd;
    memset(&upd, 0, sizeof(upd));
    upd.channel_idx = channel_idx;
    upd.carr_freq = trk->base_carr_nco + doppler_carr_word;
    upd.code_freq = trk->base_code_nco + doppler_code_word;
    trk->last_upd = upd;

    trk_pdi_eval_transitions(trk, current_pli, carrErrorCycles, codeError, ca_epochs);
    return upd;
}

float trk_chan_get_doppler(const channel_tracker_t *trk) { return trk->doppler_hz; }
bool trk_chan_is_fll(const channel_tracker_t *trk) { return trk->use_fll; }
float trk_chan_get_fll_err(const channel_tracker_t *trk) { return trk->last_fll_error; }
float trk_chan_get_pll_err(const channel_tracker_t *trk) { return trk->last_pll_error; }
float trk_chan_get_cn0_dbhz(const channel_tracker_t *trk) { return trk->current_cn0_dbhz; }
float trk_chan_get_pli(const channel_tracker_t *trk) { return trk->filtered_pli; }
uint8_t trk_chan_get_spacing(const channel_tracker_t *trk) { return trk->spacing; }
uint8_t trk_chan_get_nms(const channel_tracker_t *trk) { return trk->nms; }
uint8_t trk_chan_get_pdi_ms(const channel_tracker_t *trk) { return spc_nms_to_ms(trk->nms); }
bool trk_chan_is_edge_locked(const channel_tracker_t *trk) { return trk->edge_locked; }
bool trk_chan_pdi_updated(const channel_tracker_t *trk) { return trk->pdi_updated; }
uint32_t trk_chan_get_tracked_ms(const channel_tracker_t *trk) {
    return (trk->tracked_ms > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : (uint32_t)trk->tracked_ms;
}
