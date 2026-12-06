#include "ChannelManager.hpp"
#include "WaasCorrections.hpp"
#include "l1ifutil.h"

namespace {
double unwrap_hatch_sub_ms(uint16_t epoch_idx, int hatch_count, double hatch_sub_ms)
{
    double raw_sub_ms = (double)epoch_idx / L1IF_SAMPLES_PER_MS_D;
    double sub_ms = (hatch_count > 0) ? hatch_sub_ms : raw_sub_ms;
    if (sub_ms - raw_sub_ms > 0.5)
        sub_ms -= 1.0;
    else if (sub_ms - raw_sub_ms < -0.5)
        sub_ms += 1.0;
    return sub_ms;
}
} // namespace

std::vector<SatObservation> ChannelManager::collect_pvt_observations(
    const TrackingEpochSnapshot &snap,
    std::function<void(const std::string &)> debug_log_cb)
{
    std::lock_guard<std::mutex> lk(mtx_);
    std::vector<SatObservation> pvt_obs;

    std::vector<double> ref_candidates;
    for (int c = 0; c < NUM_CHANNELS; c++) {
        if (snap.channels[c].state == TrackingState::NARROW_TRACKING && snap.channels[c].prn <= 32) {
            if (chan_pli_[c] >= 0.85f && ema_cn0_[c] >= 38.0f &&
                decoders_[c] && decoders_[c]->is_synced()) {
                double t = decoders_[c]->get_current_bit_tx_time_sec();
                if (t > 1000.0) {
                    double sub_ms = unwrap_hatch_sub_ms(snap.channels[c].epoch_idx, hatch_count_[c], hatch_sub_ms_[c]);
                    int eff_ms = ms_in_current_bit_[c] - 1;
                    double full_tx = t + ((double)eff_ms - sub_ms) * 0.001;
                    ref_candidates.push_back(full_tx);
                }
            }
        }
    }

    double ref_gps_tow = 0.0;
    if (!ref_candidates.empty()) {
        std::sort(ref_candidates.begin(), ref_candidates.end());
        ref_gps_tow = ref_candidates[ref_candidates.size() / 2];
        if (ref_gps_tow > 0.0) WaasCorrections::instance().set_reference_tow(ref_gps_tow);
    }

    for (int c = 0; c < NUM_CHANNELS; c++) {
        const auto &ch = snap.channels[c];
        bool is_sbas = (ch.prn >= 120);

        if (ch.state != TrackingState::NARROW_TRACKING) continue;

        // DO-229E §2.1.4.1.2: Measurement Quality Monitoring
        float min_cn0 = is_sbas ? 34.0f : 33.0f;
        float min_pli = is_sbas ? 0.65f : 0.60f;
        int min_hatch_ms = is_sbas ? 10000 : 3000;

        if (chan_pli_[c] < min_pli || ema_cn0_[c] < min_cn0 || hatch_count_[c] < min_hatch_ms) {
            continue;
        }

        double sub_ms = unwrap_hatch_sub_ms(ch.epoch_idx, hatch_count_[c], hatch_sub_ms_[c]);

        if (is_sbas) {
            if (waas_decoders_[c] && waas_decoders_[c]->has_ephemeris() && ref_gps_tow > 1000.0) {
                const WaasEphemeris &weph = waas_decoders_[c]->get_ephemeris();
                double tod = std::fmod(ref_gps_tow, 86400.0);
                double dt_waas = tod - (double)weph.toa;
                if (dt_waas > 43200.0) dt_waas -= 86400.0;
                if (dt_waas < -43200.0) dt_waas += 86400.0;
                if (std::fabs(dt_waas) > 360.0) continue;

                double approx_geo_tx = ref_gps_tow - 0.055;
                double n_ms = std::round((approx_geo_tx + sub_ms * 0.001) * 1000.0);
                double tx_sec = (n_ms - sub_ms) * 0.001;

                SatObservation so;
                so.prn = ch.prn;
                so.tx_time_sec = tx_sec;
                so.sub_ms = sub_ms;
                so.doppler_hz = ema_doppler_[c];
                so.cn0_dbhz = ema_cn0_[c];
                so.carrier_phase_cycles = adr_cycles_[c];
                so.lock_time_ms = adr_lock_ms_[c];
                so.adr_valid = adr_valid_[c];
                so.cycle_slip = adr_cycle_slip_[c];
                adr_cycle_slip_[c] = false;
                so.is_sbas = true;
                so.waas_eph = weph;
                pvt_obs.push_back(so);
            }
        } else if (decoders_[c] && decoders_[c]->is_synced() && decoders_[c]->has_ephemeris()) {
            double bit_tx = decoders_[c]->get_current_bit_tx_time_sec();

            if (std::fabs(bit_tx - last_seen_bit_tx_[c]) < 1e-4) {
                stale_decoder_count_[c]++;
                if (stale_decoder_count_[c] > 2) {
                    soft_resync_channel_locked(c);
                    continue;
                }
            } else {
                stale_decoder_count_[c] = 0;
                last_seen_bit_tx_[c] = bit_tx;
            }

            int eff_ms = ms_in_current_bit_[c] - 1;
            double tx_sec = bit_tx + ((double)eff_ms - sub_ms) * 0.001;
            if (tx_sec >= 604800.0) tx_sec -= 604800.0;
            if (tx_sec < 0.0)       tx_sec += 604800.0;
            const Ephemeris &eph = decoders_[c]->get_ephemeris();

            double dt_toe = tx_sec - (double)eph.toe;
            if (dt_toe > 302400.0) dt_toe -= 604800.0;
            if (dt_toe < -302400.0) dt_toe += 604800.0;
            if (std::fabs(dt_toe) > 10800.0) {
                Ephemeris expired_eph = {};
                expired_eph.isValid = false;
                ConstellationManager::getInstance().commitEphemeris(ch.prn, expired_eph);
                if (decoders_[c]) decoders_[c]->clear_ephemeris();
                eph_logged_[c] = false;
                continue;
            }

            SatObservation so;
            so.prn = ch.prn;
            so.tx_time_sec = tx_sec;
            so.sub_ms = sub_ms;
            so.doppler_hz = ema_doppler_[c];
            so.cn0_dbhz = ema_cn0_[c];
            so.carrier_phase_cycles = adr_cycles_[c];
            so.lock_time_ms = adr_lock_ms_[c];
            so.adr_valid = adr_valid_[c];
            so.cycle_slip = adr_cycle_slip_[c];
            adr_cycle_slip_[c] = false;
            so.is_sbas = false;
            so.eph = eph;
            pvt_obs.push_back(so);
        }
    }

    if (pvt_obs.size() >= 4) {
        std::vector<double> gps_txs;
        for (const auto &o : pvt_obs) {
            if (!o.is_sbas) gps_txs.push_back(o.tx_time_sec);
        }

        double median_tx = 0.0;
        if (!gps_txs.empty()) {
            std::sort(gps_txs.begin(), gps_txs.end());
            median_tx = gps_txs[gps_txs.size() / 2];
        } else {
            std::vector<double> all_txs;
            for (const auto &o : pvt_obs) all_txs.push_back(o.tx_time_sec);
            std::sort(all_txs.begin(), all_txs.end());
            median_tx = all_txs[all_txs.size() / 2];
        }

        std::vector<SatObservation> filtered;
        for (auto o : pvt_obs) {
            double diff = std::fabs(o.tx_time_sec - median_tx);
            double sf_diff = std::fabs(diff - 6.0);

            if (!o.is_sbas && diff < 0.022) {
                filtered.push_back(o);
            } else if (o.is_sbas) {
                filtered.push_back(o);
            } else if (sf_diff < 0.022 && !o.is_sbas) {
                if (o.tx_time_sec > median_tx)
                    o.tx_time_sec -= 6.0;
                else
                    o.tx_time_sec += 6.0;
                filtered.push_back(o);
            } else {
                debug_log_cb("[!] Outlier satellite dropped: PRN " +
                             std::to_string(o.prn) + " (tx=" + std::to_string(o.tx_time_sec) +
                             " vs med=" + std::to_string(median_tx) + ")");
                if (!o.is_sbas) {
                    for (int c = 0; c < NUM_CHANNELS; c++) {
                        if (snap.channels[c].prn == o.prn && diff > 0.050) {
                            soft_resync_channel_locked(c);
                        }
                    }
                }
            }
        }
        pvt_obs = std::move(filtered);
    }
    return pvt_obs;
}
