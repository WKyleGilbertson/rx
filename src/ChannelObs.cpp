#include "ChannelManager.hpp"
#include "WaasCorrections.hpp"
#include "channel_obs_c.h"

namespace {

SatObservation from_c_obs(const l1if_c_chan_obs_t &c) {
    SatObservation so;
    so.prn = c.prn;
    so.tx_time_sec = c.tx_time_sec;
    so.sub_ms = c.sub_ms;
    so.doppler_hz = c.doppler_hz;
    so.cn0_dbhz = c.cn0_dbhz;
    so.carrier_phase_cycles = c.carrier_phase_cycles;
    so.lock_time_ms = c.lock_time_ms;
    so.adr_valid = c.adr_valid;
    so.cycle_slip = c.cycle_slip;
    so.is_sbas = c.is_sbas;
    return so;
}

} // namespace

std::vector<SatObservation> ChannelManager::collect_pvt_observations(
    const TrackingEpochSnapshot &snap,
    std::function<void(const std::string &)> debug_log_cb)
{
    std::lock_guard<std::mutex> lk(mtx_);
    std::vector<SatObservation> pvt_obs;

    double ref_candidates[NUM_CHANNELS];
    size_t n_ref = 0;
    for (int c = 0; c < NUM_CHANNELS; c++) {
        const auto &ch = snap.channels[c];
        bool dec_synced = (decoders_[c] != nullptr && decoders_[c]->is_synced());
        double bit_tx = dec_synced ? decoders_[c]->get_current_bit_tx_time_sec() : 0.0;
        double full_tx = 0.0;
        if (l1if_c_chan_ref_gps_candidate(&ch_[c], ch.prn, static_cast<uint8_t>(ch.state),
                                          ch.epoch_idx, dec_synced, bit_tx, &full_tx)) {
            ref_candidates[n_ref++] = full_tx;
        }
    }

    double ref_gps_tow = 0.0;
    if (n_ref > 0U) {
        ref_gps_tow = l1if_c_chan_compute_median(ref_candidates, n_ref);
        if (ref_gps_tow > 0.0) WaasCorrections::instance().set_reference_tow(ref_gps_tow);
    }

    for (int c = 0; c < NUM_CHANNELS; c++) {
        const auto &ch = snap.channels[c];
        uint8_t st_code = static_cast<uint8_t>(ch.state);
        if (ch.prn >= 120U) {
            if (waas_decoders_[c] && waas_decoders_[c]->has_ephemeris()) {
                const WaasEphemeris &weph = waas_decoders_[c]->get_ephemeris();
                l1if_c_chan_obs_t c_obs{};
                if (l1if_c_chan_build_sbas_obs(&ch_[c], ch.prn, st_code, ch.epoch_idx,
                                               ref_gps_tow, weph.toa, &c_obs)) {
                    SatObservation so = from_c_obs(c_obs);
                    so.waas_eph = weph;
                    pvt_obs.push_back(so);
                }
            }
        } else if (decoders_[c] && decoders_[c]->is_synced() && decoders_[c]->has_ephemeris()) {
            const Ephemeris &eph = decoders_[c]->get_ephemeris();
            double bit_tx = decoders_[c]->get_current_bit_tx_time_sec();
            l1if_c_chan_obs_t c_obs{};
            bool need_resync = false, eph_expired = false;
            if (l1if_c_chan_build_gps_obs(&ch_[c], ch.prn, st_code, ch.epoch_idx,
                                          bit_tx, eph.toe, &c_obs, &need_resync, &eph_expired)) {
                SatObservation so = from_c_obs(c_obs);
                so.eph = eph;
                pvt_obs.push_back(so);
            } else if (need_resync) {
                if (decoders_[c]) decoders_[c]->reset_sync();
                if (waas_decoders_[c]) waas_decoders_[c]->reset_sync();
            } else if (eph_expired) {
                Ephemeris expired_eph = {};
                expired_eph.isValid = false;
                ConstellationManager::getInstance().commitEphemeris(ch.prn, expired_eph);
                if (decoders_[c]) decoders_[c]->clear_ephemeris();
            }
        }
    }

    if (pvt_obs.size() >= 4U) {
        size_t n = pvt_obs.size();
        double txs[NUM_CHANNELS];
        bool is_sbas[NUM_CHANNELS];
        bool keep[NUM_CHANNELS];
        bool resync[NUM_CHANNELS];
        for (size_t i = 0; i < n; ++i) {
            txs[i] = pvt_obs[i].tx_time_sec;
            is_sbas[i] = pvt_obs[i].is_sbas;
        }
        double median_tx = 0.0;
        l1if_c_chan_filter_obs_outliers(txs, is_sbas, n, keep, resync, &median_tx);

        std::vector<SatObservation> filtered;
        filtered.reserve(n);
        for (size_t i = 0; i < n; ++i) {
            if (keep[i]) {
                pvt_obs[i].tx_time_sec = txs[i];
                filtered.push_back(pvt_obs[i]);
            } else {
                if (debug_log_cb) {
                    debug_log_cb("[!] Outlier satellite dropped: PRN " +
                                 std::to_string(pvt_obs[i].prn) + " (tx=" +
                                 std::to_string(pvt_obs[i].tx_time_sec) +
                                 " vs med=" + std::to_string(median_tx) + ")");
                }
                if (resync[i]) {
                    for (int c = 0; c < NUM_CHANNELS; c++) {
                        if (snap.channels[c].prn == pvt_obs[i].prn) soft_resync_channel_locked(c);
                    }
                }
            }
        }
        pvt_obs = std::move(filtered);
    }
    return pvt_obs;
}
