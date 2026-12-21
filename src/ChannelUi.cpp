#include "ChannelManager.hpp"

namespace {

l1if_c_chan_epoch_in_t to_c_ui_in(const ChannelObservables &ch) {
    l1if_c_chan_epoch_in_t in{};
    in.prn = ch.prn;
    in.state = static_cast<uint8_t>(ch.state);
    in.spacing = ch.spacing;
    in.nms = ch.nms;
    in.data_ready = ch.data_ready;
    in.assign_seq = ch.assign_seq;
    in.tracked_ms = ch.tracked_ms;
    in.epoch_idx = ch.epoch_idx;
    in.pli = ch.pli;
    in.c_n0_db_hz = ch.c_n0_db_hz;
    in.doppler_hz = ch.doppler_hz;
    in.i_prompt = ch.i_prompt;
    in.q_prompt = ch.q_prompt;
    return in;
}

} // namespace

std::array<ChannelUiSnapshot, NUM_CHANNELS> ChannelManager::update_and_get_ui(
    const TrackingEpochSnapshot &snap,
    const std::set<uint8_t> &masked_prns,
    std::map<uint8_t, std::chrono::steady_clock::time_point> &prn_cooldowns,
    ipc_queue_t *cmd_queue,
    int &active_count,
    int &free_channel,
    uint32_t &latest_gps_week,
    std::function<void(const std::string &)> ui_log_cb,
    std::function<void(const std::string &)> debug_log_cb)
{
    std::lock_guard<std::mutex> lk(mtx_);
    std::array<ChannelUiSnapshot, NUM_CHANNELS> out;
    active_count = 0;
    free_channel = -1;

    for (int c = 0; c < NUM_CHANNELS; c++) {
        const auto &ch = snap.channels[c];
        auto &u = out[c];
        u.ch_idx = c;
        u.prn = ch.prn;

        l1if_c_chan_epoch_in_t in = to_c_ui_in(ch);
        bool need_dec_reset = false;
        bool active_chan = l1if_c_chan_handle_ui_lifecycle(&ch_[c], &in, &need_dec_reset);
        if (need_dec_reset) delete_decoders_locked(c);

        if (ch.state == TrackingState::IDLE) {
            if (free_channel == -1) free_channel = c;
            continue;
        }
        if (!active_chan) {
            u.state_str = "EVICT ";
            continue;
        }

        bool is_sbas = (ch.prn >= 120U);
        bool has_locked_nav = false;
        u.state_str = "IDLE  ";

        if (ch.state == TrackingState::PULL_IN) {
            u.state_str = "WARMUP";
        } else if (ch.state == TrackingState::WIDE_TRACKING) {
            u.state_str = "FLL   ";
        } else if (ch.state == TrackingState::NARROW_TRACKING) {
            if (is_sbas) {
                u.state_str = ch_[c].bit_sync_done ? "WAASLK" : "PLL-LK";
                u.bit_synced = ch_[c].bit_sync_done;
                if (waas_decoders_[c]) {
                    if (waas_decoders_[c]->is_synced() || waas_decoders_[c]->get_crc_pass_count() > 0)
                        u.state_str = "SUBFRM";
                    if (waas_decoders_[c]->has_ephemeris()) {
                        u.state_str = "EPH-LK";
                        u.eph_locked = true;
                    }
                    u.parity_pass = waas_decoders_[c]->get_crc_pass_count();
                    u.parity_fail = waas_decoders_[c]->get_crc_fail_count();
                    has_locked_nav = waas_decoders_[c]->is_synced() ||
                                     waas_decoders_[c]->has_ephemeris() ||
                                     waas_decoders_[c]->get_crc_pass_count() > 0;
                }
                u.sf_str = ch_[c].bit_sync_done ? "GEO" : "---";
            } else {
                u.state_str = ch_[c].bit_sync_done ? "BITSYN" : "PLL-LK";
                u.bit_synced = ch_[c].bit_sync_done;
                if (decoders_[c]) {
                    if (decoders_[c]->is_synced()) u.state_str = "SUBFRM";
                    if (decoders_[c]->has_ephemeris()) {
                        u.state_str = "EPH-LK";
                        u.eph_locked = true;
                        const auto &eph = decoders_[c]->get_ephemeris();
                        if (eph.weekNumber > 0 &&
                            (latest_gps_week == 0 || ((eph.weekNumber - latest_gps_week) & 0x3FFU) < 512U))
                            latest_gps_week = eph.weekNumber;
                        ConstellationManager::getInstance().commitEphemeris(ch.prn, eph);
                        if (!ch_[c].eph_logged) {
                            ui_log_cb("[+] EPHEMERIS LOCKED FOR PRN " + std::to_string(ch.prn) + "!");
                            debug_log_cb("EPHEMERIS LOCKED FOR PRN " + std::to_string(ch.prn));
                            ConstellationManager::getInstance().printEphemerisSanityCheck(ch.prn);
                            ch_[c].eph_logged = true;
                        }
                    }
                    has_locked_nav = decoders_[c]->is_synced() || decoders_[c]->has_ephemeris();
                }
            }
        }

        l1if_c_chan_evict_result_t evict{};
        l1if_c_chan_eval_eviction(&ch_[c], &in, masked_prns.count(ch.prn) > 0, has_locked_nav, &evict);
        if (evict.should_evict) {
            prn_cooldowns[ch.prn] = std::chrono::steady_clock::now();
            ChannelControlCommand cmd = {
                .channel_idx = (uint8_t)c,
                .target_prn = 0,
                .enable = false,
                .seed_doppler_hz = 0.0,
                .seed_code_phase_chips = 0.0,
                .force_reacquire = false,
                .correlator_spacing = 0,
                .max_pdi_nms = 0,
                .cmd_flags = 0,
                .reserved = 0};
            ipc_queue_send(cmd_queue, &cmd, 100);
            debug_log_cb("EVICTED PRN " + std::to_string(ch.prn) +
                         (evict.failed_to_sync ? " (No Subframe Sync)" : " (Lost Lock)"));
            ui_log_cb("[-] EVICTED PRN " + std::to_string(ch.prn));
            delete_decoders_locked(c);
            u.state_str = "EVICT ";
            continue;
        }

        active_count++;
        l1if_c_chan_update_ui_emas(&ch_[c], &in);
        u.cn0 = ch_[c].ema_cn0;
        u.pli = ch_[c].chan_pli;
        u.doppler = ch_[c].ema_doppler;
        u.code_phase = ch_[c].smooth_code_phase;
        u.i_prompt = ch.i_prompt;
        u.q_prompt = ch.q_prompt;
        u.smooth_mag = ch_[c].display_mag;
        u.smooth_angle_deg = ch_[c].display_angle;

        if (decoders_[c] && !is_sbas) {
            char sf[4] = "---";
            sf[0] = decoders_[c]->has_sf1() ? '1' : '-';
            sf[1] = decoders_[c]->has_sf2() ? '2' : '-';
            sf[2] = decoders_[c]->has_sf3() ? '3' : '-';
            u.sf_str = sf;
            u.parity_pass = decoders_[c]->get_parity_pass_count();
            u.parity_fail = decoders_[c]->get_parity_fail_count();
        }
    }
    return out;
}
