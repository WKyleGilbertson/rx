#include "ChannelManager.hpp"
#include "l1ifutil.h"

void ChannelManager::process_1ms_epoch(const TrackingEpochSnapshot &s,
                                       std::function<void(const std::string &)> debug_log_cb)
{
    std::lock_guard<std::mutex> lk(mtx_);
    if (prev_sys_epoch_ms_ > 0 && s.epoch_counter_ms > prev_sys_epoch_ms_ + 1) {
        uint64_t dropped_ms = s.epoch_counter_ms - prev_sys_epoch_ms_ - 1;
        if (debug_log_cb) {
            debug_log_cb("[!] TELEMETRY GAP: dropped " + std::to_string(dropped_ms) +
                         " ms (epoch " + std::to_string(prev_sys_epoch_ms_) + " -> " +
                         std::to_string(s.epoch_counter_ms) + ") - resyncing channels & Hatch");
        }
        for (int c = 0; c < NUM_CHANNELS; c++) {
            if (s.channels[c].state != TrackingState::IDLE) {
                soft_resync_channel_locked(c);
                has_prev_epoch_[c] = false;
            }
        }
    }
    prev_sys_epoch_ms_ = s.epoch_counter_ms;

    for (int c = 0; c < NUM_CHANNELS; c++) {
        const auto &ch = s.channels[c];
        if (ch.state == TrackingState::IDLE) {
            eviction_pending_[c] = false;
            first_seen_tracked_ms_[c] = 0;
            if (last_prn_[c] != 0) {
                reset_channel_locked(c, last_prn_[c]);
                last_prn_[c] = 0;
            }
            continue;
        }

        if (ch.prn != last_prn_[c] || ch.assign_seq != last_assign_seq_[c]) {
            eviction_pending_[c] = false;
            reset_channel_locked(c, last_prn_[c]);
            last_prn_[c] = ch.prn;
            last_assign_seq_[c] = ch.assign_seq;
            first_seen_tracked_ms_[c] = (ch.tracked_ms > 250U) ? (uint64_t)ch.tracked_ms : 250ULL;
        }

        if (ch.state != TrackingState::NARROW_TRACKING) continue;

        bool is_sbas = (ch.prn >= 120);

        int ca_epochs_this_irq = 1;
        if (has_prev_epoch_[c]) {
            int32_t ep_diff = (int32_t)ch.epoch_idx - (int32_t)prev_epoch_idx_[c];
            if (ep_diff > 8184) {
                ca_epochs_this_irq = 2; // Positive Doppler: 2 C/A code rollovers in 1 ms
            } else if (ep_diff < -8184) {
                ca_epochs_this_irq = 0; // Negative Doppler: 0 C/A code rollovers in 1 ms
            }
        }
        prev_epoch_idx_[c] = ch.epoch_idx;
        has_prev_epoch_[c] = true;

        // 1. Authoritative Costas Phase Lock Indicator (PLI) from pure-C trkchan
        chan_pli_[c] = ch.pli;

        // 2. DO-229E §2.1.4.1.2 & §3.6.1: 100s Carrier-Smoothed Code (Hatch Filter)
        double raw_sub_ms = (double)ch.epoch_idx / L1IF_SAMPLES_PER_MS_D;
        float cn0_check = (ema_cn0_[c] > 0.0f) ? ema_cn0_[c] : ch.c_n0_db_hz;
        bool phase_lock_valid = (chan_pli_[c] >= 0.55f && cn0_check >= 31.0f);

        if (phase_lock_valid) {
            if (!adr_valid_[c]) {
                adr_cycles_[c] = 0.0;
                adr_lock_ms_[c] = 1;
                adr_valid_[c] = true;
            } else {
                adr_cycles_[c] += (double)ch.doppler_hz * 0.001;
                adr_lock_ms_[c]++;
            }
        } else {
            if (adr_valid_[c]) adr_cycle_slip_[c] = true;
            adr_valid_[c] = false;
            adr_lock_ms_[c] = 0;
        }

        if (!phase_lock_valid || hatch_count_[c] == 0) {
            hatch_sub_ms_[c] = raw_sub_ms;
            hatch_count_[c] = phase_lock_valid ? 1 : 0;
        } else {
            double irq_ms = (double)L1IF_HW_EPOCH_TICKS / L1IF_SAMPLES_PER_MS_D;
            double pred_sub_ms = hatch_sub_ms_[c] - (irq_ms - 1.0) - ((double)ch.doppler_hz / 1575420000.0);
            double diff = raw_sub_ms - pred_sub_ms;
            if (diff > 0.5)
                pred_sub_ms += 1.0;
            else if (diff < -0.5)
                pred_sub_ms -= 1.0;

            if (hatch_count_[c] < 100000) hatch_count_[c]++;
            double alpha_h = 1.0 / (double)hatch_count_[c];

            if (std::fabs(raw_sub_ms - pred_sub_ms) > 0.05) {
                hatch_sub_ms_[c] = raw_sub_ms;
                hatch_count_[c] = 1;
            } else {
                hatch_sub_ms_[c] = (1.0 - alpha_h) * pred_sub_ms + alpha_h * raw_sub_ms;
            }
        }

        int32_t ip = ch.i_prompt;

        for (int e_iter = 0; e_iter < ca_epochs_this_irq; ++e_iter) {
            if (is_sbas) {
                if (!bit_sync_done_[c]) {
                    if (chan_pli_[c] > 0.30f && ch.c_n0_db_hz > 31.0f) {
                        int current_sign = (ip > 0) ? 1 : -1;
                        int prev_sign = (prev_ip_[c] > 0) ? 1 : -1;
                        if (current_sign != prev_sign)
                            bit_sync_hist_[c][bit_sync_idx_[c] % 2]++;

                        bit_sync_idx_[c] = (bit_sync_idx_[c] + 1) % 2;
                        bit_epochs_[c]++;

                        if (bit_epochs_[c] >= 400) {
                            int b0 = bit_sync_hist_[c][0];
                            int b1 = bit_sync_hist_[c][1];
                            int max_flips = std::max(b0, b1);
                            int min_flips = std::min(b0, b1);
                            if (max_flips >= 40 && max_flips > min_flips * 3) {
                                bit_boundary_offset_[c] = (b0 > b1) ? 0 : 1;
                                bit_sync_done_[c] = true;
                                sbas_sym_count_[c] = 0;
                                if (!waas_decoders_[c]) {
                                    waas_decoders_[c] = new WaasDecoder(ch.prn);
                                    if (raw_nav_cb_) waas_decoders_[c]->set_raw_frame_callback(raw_nav_cb_);
                                }
                                debug_log_cb("WAAS 500-SPS SYMBOL SYNC LOCKED PRN " + std::to_string(ch.prn) +
                                             " | Bin: " + std::to_string(bit_boundary_offset_[c]) +
                                             " | Flips: " + std::to_string(max_flips) + "/" + std::to_string(min_flips));
                            } else {
                                bit_epochs_[c] = 0;
                                bit_sync_hist_[c][0] = 0;
                                bit_sync_hist_[c][1] = 0;
                            }
                        }
                    }
                } else {
                    if ((bit_sync_idx_[c] % 2) == bit_boundary_offset_[c]) {
                        sbas_sym_count_[c]++;
                        if (waas_decoders_[c]) {
                            waas_decoders_[c]->process_soft_symbol(bit_accumulator_[c]);
                        }
                        bit_accumulator_[c] = 0;
                    }
                    bit_accumulator_[c] += ip;
                    bit_sync_idx_[c] = (bit_sync_idx_[c] + 1) % 2;
                }
            } else if (!bit_sync_done_[c]) {
                if (chan_pli_[c] > 0.18f && ch.c_n0_db_hz > 28.5f) {
                    int current_sign = (ip > 0) ? 1 : -1;
                    int prev_sign = (prev_ip_[c] > 0) ? 1 : -1;
                    if (current_sign != prev_sign)
                        bit_sync_hist_[c][bit_sync_idx_[c]]++;

                    bit_sync_idx_[c] = (bit_sync_idx_[c] + 1) % 20;
                    bit_epochs_[c]++;

                    if (bit_epochs_[c] >= 1000) {
                        int max_flips = 0;
                        int total_flips = 0;
                        for (int idx = 0; idx < 20; idx++) {
                            total_flips += bit_sync_hist_[c][idx];
                            if (bit_sync_hist_[c][idx] > max_flips) {
                                max_flips = bit_sync_hist_[c][idx];
                                bit_boundary_offset_[c] = idx;
                            }
                        }
                        int other_flips = total_flips - max_flips;
                        if (max_flips >= 12 && max_flips <= 40 && max_flips > other_flips) {
                            bit_sync_done_[c] = true;
                            bit_accumulator_[c] = 0;
                            ms_in_current_bit_[c] = (bit_sync_idx_[c] + 20 - bit_boundary_offset_[c]) % 20;
                            pending_rollover_[c] = 0;
                            if (!decoders_[c]) {
                                decoders_[c] = new NavDecoder(ch.prn);
                                if (raw_nav_cb_) decoders_[c]->set_raw_frame_callback(raw_nav_cb_);
                            }
                            if (ConstellationManager::getInstance().hasValidEphemeris(ch.prn)) {
                                decoders_[c]->inject_ephemeris(ConstellationManager::getInstance().getEphemeris(ch.prn));
                                debug_log_cb("HOT START: Injected stored ephemeris for PRN " + std::to_string(ch.prn));
                            }
                            debug_log_cb("BIT SYNC LOCKED PRN " + std::to_string(ch.prn) +
                                         " | Bin: " + std::to_string(bit_boundary_offset_[c]) +
                                         " | Flips: " + std::to_string(max_flips));
                        } else {
                            bit_epochs_[c] = 0;
                            std::fill(std::begin(bit_sync_hist_[c]), std::end(bit_sync_hist_[c]), 0);
                        }
                    }
                }
            } else {
                if (ms_in_current_bit_[c] >= 20) {
                    int8_t nav_bit = (bit_accumulator_[c] > 0) ? 1 : -1;
                    if (decoders_[c]) {
                        decoders_[c]->process_bit(nav_bit);
                    }
                    bit_accumulator_[c] = 0;
                    ms_in_current_bit_[c] -= 20;
                }

                bit_accumulator_[c] += ip;
                ms_in_current_bit_[c]++;
                bit_sync_idx_[c] = (bit_sync_idx_[c] + 1) % 20;
            }
            prev_ip_[c] = ip;
        }
    }
}
