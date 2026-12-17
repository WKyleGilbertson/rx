#include "channel_obs_c.h"
#include "l1ifutil.h"
#include <math.h>
#include <string.h>

double l1if_c_chan_unwrap_hatch_sub_ms(uint16_t epoch_idx, int hatch_count, double hatch_sub_ms) {
    double raw_sub_ms = (double)epoch_idx / L1IF_SAMPLES_PER_MS_D;
    double sub_ms = (hatch_count > 0) ? hatch_sub_ms : raw_sub_ms;
    if (sub_ms - raw_sub_ms > 0.5) sub_ms -= 1.0;
    else if (sub_ms - raw_sub_ms < -0.5) sub_ms += 1.0;
    return sub_ms;
}

double l1if_c_chan_compute_median(const double *vals, size_t n) {
    if (!vals || n == 0) return 0.0;
    double tmp[32];
    size_t m = (n <= 32U) ? n : 32U;
    for (size_t i = 0; i < m; ++i) tmp[i] = vals[i];
    for (size_t i = 1; i < m; ++i) {
        double key = tmp[i];
        size_t j = i;
        while (j > 0 && tmp[j - 1] > key) {
            tmp[j] = tmp[j - 1];
            --j;
        }
        tmp[j] = key;
    }
    return tmp[m / 2U];
}

bool l1if_c_chan_ref_gps_candidate(const l1if_c_chan_state_t *st, uint8_t prn, uint8_t state,
                                   uint16_t epoch_idx, bool decoder_synced, double bit_tx_sec,
                                   double *out_full_tx) {
    if (!st || !out_full_tx || state != L1IF_CHAN_STATE_NARROW || prn > 32U) return false;
    if (st->chan_pli < 0.85f || st->ema_cn0 < 38.0f || !decoder_synced || bit_tx_sec <= 1000.0) {
        return false;
    }
    double sub_ms = l1if_c_chan_unwrap_hatch_sub_ms(epoch_idx, st->hatch_count, st->hatch_sub_ms);
    int eff_ms = st->ms_in_current_bit - 1;
    *out_full_tx = bit_tx_sec + ((double)eff_ms - sub_ms) * 0.001;
    return true;
}

static bool pass_mqm_gate_c(const l1if_c_chan_state_t *st, bool is_sbas) {
    float min_cn0 = is_sbas ? 34.0f : 33.0f;
    float min_pli = is_sbas ? 0.65f : 0.60f;
    int min_hatch_ms = is_sbas ? 10000 : 3000;
    return (st->chan_pli >= min_pli && st->ema_cn0 >= min_cn0 && st->hatch_count >= min_hatch_ms);
}

bool l1if_c_chan_build_sbas_obs(l1if_c_chan_state_t *st, uint8_t prn, uint8_t state,
                                uint16_t epoch_idx, double ref_gps_tow, uint32_t waas_toa,
                                l1if_c_chan_obs_t *out_obs) {
    if (!st || !out_obs || state != L1IF_CHAN_STATE_NARROW || prn < 120U) return false;
    if (!pass_mqm_gate_c(st, true) || ref_gps_tow <= 1000.0) return false;

    double tod = fmod(ref_gps_tow, 86400.0);
    double dt_waas = tod - (double)waas_toa;
    if (dt_waas > 43200.0) dt_waas -= 86400.0;
    if (dt_waas < -43200.0) dt_waas += 86400.0;
    if (fabs(dt_waas) > 360.0) return false;

    double sub_ms = l1if_c_chan_unwrap_hatch_sub_ms(epoch_idx, st->hatch_count, st->hatch_sub_ms);
    double approx_geo_tx = ref_gps_tow - 0.055;
    double n_ms = round((approx_geo_tx + sub_ms * 0.001) * 1000.0);
    double tx_sec = (n_ms - sub_ms) * 0.001;

    memset(out_obs, 0, sizeof(*out_obs));
    out_obs->prn = prn;
    out_obs->tx_time_sec = tx_sec;
    out_obs->sub_ms = sub_ms;
    out_obs->doppler_hz = st->ema_doppler;
    out_obs->cn0_dbhz = st->ema_cn0;
    out_obs->carrier_phase_cycles = st->adr_cycles;
    out_obs->lock_time_ms = st->adr_lock_ms;
    out_obs->adr_valid = st->adr_valid;
    out_obs->cycle_slip = st->adr_cycle_slip;
    st->adr_cycle_slip = false;
    out_obs->is_sbas = true;
    return true;
}

bool l1if_c_chan_build_gps_obs(l1if_c_chan_state_t *st, uint8_t prn, uint8_t state,
                               uint16_t epoch_idx, double bit_tx_sec, uint32_t eph_toe,
                               l1if_c_chan_obs_t *out_obs,
                               bool *out_need_soft_resync, bool *out_eph_expired) {
    if (out_need_soft_resync) *out_need_soft_resync = false;
    if (out_eph_expired) *out_eph_expired = false;
    if (!st || !out_obs || state != L1IF_CHAN_STATE_NARROW || prn >= 120U) return false;
    if (!pass_mqm_gate_c(st, false)) return false;

    if (fabs(bit_tx_sec - st->last_seen_bit_tx) < 1e-4) {
        st->stale_decoder_count++;
        if (st->stale_decoder_count > 2) {
            l1if_c_chan_soft_resync(st);
            if (out_need_soft_resync) *out_need_soft_resync = true;
            return false;
        }
    } else {
        st->stale_decoder_count = 0;
        st->last_seen_bit_tx = bit_tx_sec;
    }

    double sub_ms = l1if_c_chan_unwrap_hatch_sub_ms(epoch_idx, st->hatch_count, st->hatch_sub_ms);
    int eff_ms = st->ms_in_current_bit - 1;
    double tx_sec = bit_tx_sec + ((double)eff_ms - sub_ms) * 0.001;
    if (tx_sec >= 604800.0) tx_sec -= 604800.0;
    if (tx_sec < 0.0)       tx_sec += 604800.0;

    double dt_toe = tx_sec - (double)eph_toe;
    if (dt_toe > 302400.0) dt_toe -= 604800.0;
    if (dt_toe < -302400.0) dt_toe += 604800.0;
    if (fabs(dt_toe) > 10800.0) {
        st->eph_logged = false;
        if (out_eph_expired) *out_eph_expired = true;
        return false;
    }

    memset(out_obs, 0, sizeof(*out_obs));
    out_obs->prn = prn;
    out_obs->tx_time_sec = tx_sec;
    out_obs->sub_ms = sub_ms;
    out_obs->doppler_hz = st->ema_doppler;
    out_obs->cn0_dbhz = st->ema_cn0;
    out_obs->carrier_phase_cycles = st->adr_cycles;
    out_obs->lock_time_ms = st->adr_lock_ms;
    out_obs->adr_valid = st->adr_valid;
    out_obs->cycle_slip = st->adr_cycle_slip;
    st->adr_cycle_slip = false;
    out_obs->is_sbas = false;
    return true;
}

void l1if_c_chan_filter_obs_outliers(double *tx_sec, const bool *is_sbas, size_t n,
                                     bool *out_keep, bool *out_resync_prn, double *out_median_tx) {
    if (!tx_sec || !is_sbas || !out_keep || !out_resync_prn) return;
    if (out_median_tx) *out_median_tx = 0.0;
    for (size_t i = 0; i < n; ++i) {
        out_keep[i] = true;
        out_resync_prn[i] = false;
    }
    if (n < 4U) return;

    double gps_txs[32];
    size_t n_gps = 0;
    for (size_t i = 0; i < n && n_gps < 32U; ++i) {
        if (!is_sbas[i]) gps_txs[n_gps++] = tx_sec[i];
    }
    double median_tx = (n_gps > 0U) ? l1if_c_chan_compute_median(gps_txs, n_gps)
                                    : l1if_c_chan_compute_median(tx_sec, n);
    if (out_median_tx) *out_median_tx = median_tx;

    for (size_t i = 0; i < n; ++i) {
        if (is_sbas[i]) continue;
        double diff = fabs(tx_sec[i] - median_tx);
        double sf_diff = fabs(diff - 6.0);
        if (diff < 0.022) continue;
        if (sf_diff < 0.022) {
            tx_sec[i] = (tx_sec[i] > median_tx) ? (tx_sec[i] - 6.0) : (tx_sec[i] + 6.0);
        } else {
            out_keep[i] = false;
            out_resync_prn[i] = (diff > 0.050);
        }
    }
}
