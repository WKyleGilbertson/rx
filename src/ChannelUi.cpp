#include "ChannelManager.hpp"
#include "l1ifutil.h"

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

        if (ch.state == TrackingState::IDLE) {
            eviction_pending_[c] = false;
            first_seen_tracked_ms_[c] = 0;
            reset_channel_locked(c, ch.prn);
            if (free_channel == -1) free_channel = c;
            continue;
        }

        if (ch.prn != last_prn_[c] || ch.assign_seq != last_assign_seq_[c]) {
            eviction_pending_[c] = false;
            reset_channel_locked(c, last_prn_[c]);
            last_prn_[c] = ch.prn;
            last_assign_seq_[c] = ch.assign_seq;
            // Anchor sync timeout to when l1ifnavd first observes this channel
            // so restarts adopt live l1iftrkd channels instead of evicting them.
            first_seen_tracked_ms_[c] = (ch.tracked_ms > 250U) ? (uint64_t)ch.tracked_ms : 250ULL;
        }

        if (eviction_pending_[c]) {
            u.state_str = "EVICT ";
            continue;
        }

        bool is_sbas = (ch.prn >= 120);

        if (ema_cn0_[c] == 0.0f)
            ema_cn0_[c] = ch.c_n0_db_hz;
        else
            ema_cn0_[c] = 0.95f * ema_cn0_[c] + 0.05f * ch.c_n0_db_hz;

        u.state_str = "IDLE  ";
        if (ch.state == TrackingState::PULL_IN) {
            u.state_str = "WARMUP";
            chan_pli_[c] = 1.0f;
            chan_fault_count_[c] = 0;
        } else if (ch.state == TrackingState::WIDE_TRACKING) {
            u.state_str = "FLL   ";
            chan_pli_[c] = 1.0f;
            chan_fault_count_[c] = 0;
        } else if (ch.state == TrackingState::NARROW_TRACKING) {
            if (is_sbas) {
                u.state_str = bit_sync_done_[c] ? "WAASLK" : "PLL-LK";
                u.bit_synced = bit_sync_done_[c];
                if (waas_decoders_[c]) {
                    if (waas_decoders_[c]->is_synced() || waas_decoders_[c]->get_crc_pass_count() > 0)
                        u.state_str = "SUBFRM";
                    if (waas_decoders_[c]->has_ephemeris()) {
                        u.state_str = "EPH-LK";
                        u.eph_locked = true;
                    }
                    u.parity_pass = waas_decoders_[c]->get_crc_pass_count();
                    u.parity_fail = waas_decoders_[c]->get_crc_fail_count();
                }
                u.sf_str = bit_sync_done_[c] ? "GEO" : "---";
            } else {
                u.state_str = bit_sync_done_[c] ? "BITSYN" : "PLL-LK";
                u.bit_synced = bit_sync_done_[c];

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
                        if (!eph_logged_[c]) {
                            ui_log_cb("[+] EPHEMERIS LOCKED FOR PRN " + std::to_string(ch.prn) + "!");
                            debug_log_cb("EPHEMERIS LOCKED FOR PRN " + std::to_string(ch.prn));
                            ConstellationManager::getInstance().printEphemerisSanityCheck(ch.prn);
                            eph_logged_[c] = true;
                        }
                    }
                }
            }

            int64_t elapsed_ms = ((uint64_t)ch.tracked_ms > first_seen_tracked_ms_[c])
                                     ? (int64_t)((uint64_t)ch.tracked_ms - first_seen_tracked_ms_[c])
                                     : 0;

            bool is_masked = masked_prns.count(ch.prn) > 0;
            bool has_locked_nav = is_sbas
                                      ? (waas_decoders_[c] && (waas_decoders_[c]->is_synced() || waas_decoders_[c]->has_ephemeris() || waas_decoders_[c]->get_crc_pass_count() > 0))
                                      : (decoders_[c] && (decoders_[c]->is_synced() || decoders_[c]->has_ephemeris()));

            int timeout = is_sbas ? 120000 : 45000;
            bool failed_to_sync = (!has_locked_nav && elapsed_ms > timeout);

            bool bad_signal = (!has_locked_nav && elapsed_ms > 15000 && (chan_pli_[c] < 0.12f || ema_cn0_[c] < 28.0f)) ||
                              (has_locked_nav && (chan_pli_[c] < 0.15f || ema_cn0_[c] < 27.5f));

            if (std::isnan(ch.c_n0_db_hz) || bad_signal) {
                chan_fault_count_[c] += 2;
            } else if (chan_fault_count_[c] > 0) {
                chan_fault_count_[c]--;
            }

            if (is_masked || failed_to_sync || chan_fault_count_[c] > 250) {
                eviction_pending_[c] = true;
                prn_cooldowns[ch.prn] = std::chrono::steady_clock::now();

                ChannelControlCommand cmd = {
                    .channel_idx = (uint8_t)c,
                    .target_prn = 0,
                    .enable = false,
                    .seed_doppler_hz = 0.0,
                    .seed_code_phase_chips = 0.0,
                    .force_reacquire = false};
                ipc_queue_send(cmd_queue, &cmd, 100);

                debug_log_cb("EVICTED PRN " + std::to_string(ch.prn) + (failed_to_sync ? " (No Subframe Sync)" : " (Lost Lock)"));
                ui_log_cb("[-] EVICTED PRN " + std::to_string(ch.prn));

                reset_channel_locked(c, ch.prn);
                u.state_str = "EVICT ";
                continue;
            }
        }

        active_count++;

        if (ema_doppler_[c] == 0.0f)
            ema_doppler_[c] = ch.doppler_hz;
        else
            ema_doppler_[c] = 0.92f * ema_doppler_[c] + 0.08f * ch.doppler_hz;

        double inst_code_phase = (double)ch.epoch_idx / L1IF_SAMPLES_PER_CHIP_D;
        if (smooth_code_phase_[c] == 0.0)
            smooth_code_phase_[c] = inst_code_phase;
        else
            smooth_code_phase_[c] = 0.90f * smooth_code_phase_[c] + 0.10f * inst_code_phase;

        const float alpha = 0.02f;
        if (ema_i_[c] == 0.0f && ema_q_[c] == 0.0f) {
            ema_i_[c] = (float)ch.i_prompt;
            ema_q_[c] = (float)ch.q_prompt;
        } else {
            ema_i_[c] = (alpha * (float)ch.i_prompt) + ((1.0f - alpha) * ema_i_[c]);
            ema_q_[c] = (alpha * (float)ch.q_prompt) + ((1.0f - alpha) * ema_q_[c]);
        }
        u.cn0 = ema_cn0_[c];
        u.pli = chan_pli_[c];
        u.doppler = ema_doppler_[c];
        u.code_phase = smooth_code_phase_[c];
        u.i_prompt = ch.i_prompt;
        u.q_prompt = ch.q_prompt;

        ui_update_counter_[c]++;
        if (ui_update_counter_[c] >= 15 || display_mag_[c] == 0.0f) {
            ui_update_counter_[c] = 0;

            float raw_mag = std::sqrt(ema_i_[c] * ema_i_[c] + ema_q_[c] * ema_q_[c]);
            float raw_angle = std::atan2(std::abs(ema_q_[c]), std::abs(ema_i_[c])) * (180.0f / (float)M_PI);

            display_mag_[c] = std::max(100.0f, std::round(raw_mag / 100.0f) * 100.0f);
            display_angle_[c] = 0.9f * display_angle_[c] + 0.1f * raw_angle;
        }

        u.smooth_mag = display_mag_[c];
        u.smooth_angle_deg = display_angle_[c];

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
