#include "ChannelManager.hpp"

ChannelManager::ChannelManager() {
    auto now = std::chrono::steady_clock::now();
    for (int c = 0; c < NUM_CHANNELS; c++) {
        narrow_start_time_[c] = now;
        prev_state_[c] = TrackingState::IDLE;
        decoders_[c] = nullptr;
        waas_decoders_[c] = nullptr;
        eviction_pending_[c] = false;
    }
}

ChannelManager::~ChannelManager() {
    std::lock_guard<std::mutex> lk(mtx_);
    for (int c = 0; c < NUM_CHANNELS; c++) {
        if (decoders_[c]) delete decoders_[c];
        if (waas_decoders_[c]) delete waas_decoders_[c];
    }
}

void ChannelManager::sync_on_startup(SpscRingBuffer<TrackingEpochSnapshot, RING_BUFFER_SIZE> *rb,
                                     TrackingEpochSnapshot &latest_snap)
{
    int drained = 0;
    while (rb->pop(latest_snap)) {
        drained++;
    }
    auto now = std::chrono::steady_clock::now();
    for (int c = 0; c < NUM_CHANNELS; c++) {
        narrow_start_time_[c] = now;
        chan_pli_[c] = 1.0f;
        eviction_pending_[c] = false;
    }
}

void ChannelManager::process_1ms_epoch(const TrackingEpochSnapshot &s,
                                       std::function<void(const std::string &)> debug_log_cb)
{
    std::lock_guard<std::mutex> lk(mtx_);
    for (int c = 0; c < NUM_CHANNELS; c++) {
        const auto &ch = s.channels[c];
        if (ch.state == TrackingState::NARROW_TRACKING) {
            bool is_sbas = (ch.prn >= 120);

            /* patch 2A */
            if (has_prev_epoch_[c] && bit_sync_done_[c]) {
                int32_t ep_diff = (int32_t)ch.epoch_idx - (int32_t)prev_epoch_idx_[c];
                if (ep_diff > 8184) {
                    pending_rollover_[c] += is_sbas ? 1 : 19;
                } else if (ep_diff < -8184) {
                    pending_rollover_[c] += 1;
                }
            }
            prev_epoch_idx_[c] = ch.epoch_idx;
            has_prev_epoch_[c] = true;

            // --- 1 kHz Carrier-Smoothed Code (Hatch Filter) ---
            double raw_sub_ms = (double)ch.epoch_idx / 16368.0;
            if (hatch_count_[c] == 0) {
                hatch_sub_ms_[c] = raw_sub_ms;
                hatch_count_[c] = 1;
            } else {
                // Propagate sub_ms over 1 ms using L1 carrier Doppler (1575.42 MHz)
                double pred_sub_ms = hatch_sub_ms_[c] - ((double)ch.doppler_hz / 1575420000.0);

                // Unwrap 1.0 ms C/A epoch rollover seamlessly
                double diff = raw_sub_ms - pred_sub_ms;
                if (diff > 0.5)       pred_sub_ms += 1.0;
                else if (diff < -0.5) pred_sub_ms -= 1.0;

                // Progressive smoothing constant up to 20,000 ms (20 sec time constant)
                if (hatch_count_[c] < 20000) hatch_count_[c]++;
                double alpha_h = 1.0 / (double)hatch_count_[c];

                // If DLL experiences a large step (> 0.05 ms ~ 15 km), re-seed immediately
                if (std::fabs(raw_sub_ms - pred_sub_ms) > 0.05) {
                    hatch_sub_ms_[c] = raw_sub_ms;
                    hatch_count_[c] = 1;
                } else {
                    hatch_sub_ms_[c] = (1.0 - alpha_h) * pred_sub_ms + alpha_h * raw_sub_ms;
                }
            }

            /**/
            float i = (float)ch.i_prompt;
            float q = (float)ch.q_prompt;
            float inst_pli = (i * i - q * q) / (i * i + q * q + 1.0f);
            chan_pli_[c] = 0.99f * chan_pli_[c] + 0.01f * inst_pli;

            int32_t ip = ch.i_prompt;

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
                                if (!waas_decoders_[c])
                                    waas_decoders_[c] = new WaasDecoder(ch.prn);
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

                        if (pending_rollover_[c] != 0) {
                            bit_boundary_offset_[c] = (bit_boundary_offset_[c] + pending_rollover_[c]) % 2;
                            pending_rollover_[c] = 0;
                        }
                    }
                    bit_accumulator_[c] += ip;
                    bit_sync_idx_[c] = (bit_sync_idx_[c] + 1) % 2;
                }
            } else if (!bit_sync_done_[c]) {
                // Allow bit-sync histogram collection on weaker/mid-elevation SVs (>= 28.5 dB-Hz)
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
                            ms_in_current_bit_[c] = 0;
                            pending_rollover_[c] = 0;
                            if (!decoders_[c])
                                decoders_[c] = new NavDecoder(ch.prn);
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
                if (bit_sync_idx_[c] == bit_boundary_offset_[c]) {
                    int8_t nav_bit = (bit_accumulator_[c] > 0) ? 1 : -1;
                    if (decoders_[c]) {
                        if (decoders_[c]->is_synced() || (chan_pli_[c] > 0.20f && ch.c_n0_db_hz > 28.5f)) {
                            decoders_[c]->process_bit(nav_bit);
                        }
                    }
                    bit_accumulator_[c] = 0;
                }

                ms_in_current_bit_[c] = (bit_sync_idx_[c] >= bit_boundary_offset_[c])
                                            ? (bit_sync_idx_[c] - bit_boundary_offset_[c])
                                            : (20 + bit_sync_idx_[c] - bit_boundary_offset_[c]);

                if (pending_rollover_[c] != 0 && ms_in_current_bit_[c] >= 5 && ms_in_current_bit_[c] <= 15) {
                    bit_boundary_offset_[c] = (bit_boundary_offset_[c] + pending_rollover_[c]) % 20;
                    pending_rollover_[c] = 0;
                    ms_in_current_bit_[c] = (bit_sync_idx_[c] >= bit_boundary_offset_[c])
                                                ? (bit_sync_idx_[c] - bit_boundary_offset_[c])
                                                : (20 + bit_sync_idx_[c] - bit_boundary_offset_[c]);
                }

                bit_accumulator_[c] += ip;
                bit_sync_idx_[c] = (bit_sync_idx_[c] + 1) % 20;
            }
            prev_ip_[c] = ip;
        }
    }
}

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
            reset_channel_locked(c, ch.prn);

            if (free_channel == -1) {
                free_channel = c;
            }
            continue;
        }

        if (eviction_pending_[c]) {
            u.state_str = "EVICT ";
            continue;
        }

        if (ch.prn != last_prn_[c]) {
            reset_channel_locked(c, last_prn_[c]);
        }
        last_prn_[c] = ch.prn;

        bool is_sbas = (ch.prn >= 120);

        // --- Smooth C/N0 early so eviction logic uses filtered C/N0 ---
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
                    if (waas_decoders_[c]->is_synced())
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
                    if (decoders_[c]->is_synced())
                        u.state_str = "SUBFRM";
                    if (decoders_[c]->has_ephemeris()) {
                        u.state_str = "EPH-LK";
                        u.eph_locked = true;
                        const auto &eph = decoders_[c]->get_ephemeris();
                        if (eph.weekNumber > 0)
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

            if (prev_state_[c] != TrackingState::NARROW_TRACKING) {
                chan_pli_[c] = 1.0f;
                narrow_start_time_[c] = std::chrono::steady_clock::now();
            }

            auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::steady_clock::now() - narrow_start_time_[c])
                                  .count();

            bool is_masked = masked_prns.count(ch.prn) > 0;
            bool has_locked_nav = is_sbas
                                      ? (waas_decoders_[c] && (waas_decoders_[c]->is_synced() || waas_decoders_[c]->has_ephemeris()))
                                      : (decoders_[c] && (decoders_[c]->is_synced() || decoders_[c]->has_ephemeris()));

            int timeout = is_sbas ? 120000 : 45000;
            bool failed_to_sync = (!has_locked_nav && elapsed_ms > timeout);

            // Use smoothed ema_cn0_[c] and allow 15s pull-in before faulting un-synced channels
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

        // Increment active_count ONCE for healthy active channels
        active_count++;

        // --- Smooth Doppler ---
        if (ema_doppler_[c] == 0.0f)
            ema_doppler_[c] = ch.doppler_hz;
        else
            ema_doppler_[c] = 0.92f * ema_doppler_[c] + 0.08f * ch.doppler_hz;

        // --- Smooth Code Phase ---
        double inst_code_phase = (double)ch.epoch_idx / 16.0;
        if (smooth_code_phase_[c] == 0.0)
            smooth_code_phase_[c] = inst_code_phase;
        else
            smooth_code_phase_[c] = 0.90f * smooth_code_phase_[c] + 0.10f * inst_code_phase;

        // --- Heavy EMA for I and Q ---
        const float alpha = 0.02f;
        if (prev_state_[c] == TrackingState::IDLE) {
            ema_i_[c] = (float)ch.i_prompt;
            ema_q_[c] = (float)ch.q_prompt;
        } else {
            ema_i_[c] = (alpha * (float)ch.i_prompt) + ((1.0f - alpha) * ema_i_[c]);
            ema_q_[c] = (alpha * (float)ch.q_prompt) + ((1.0f - alpha) * ema_q_[c]);
        }

        prev_state_[c] = ch.state;
        u.cn0 = ema_cn0_[c];
        u.pli = chan_pli_[c];
        u.doppler = ema_doppler_[c];
        u.code_phase = smooth_code_phase_[c];
        u.i_prompt = ch.i_prompt;
        u.q_prompt = ch.q_prompt;

        // --- Gated & Quantized Magnitude & Angle ---
        ui_update_counter_[c]++;
        if (ui_update_counter_[c] >= 15 || display_mag_[c] == 0.0f) {
            ui_update_counter_[c] = 0;

            float raw_mag = std::sqrt(ema_i_[c] * ema_i_[c] + ema_q_[c] * ema_q_[c]);
            float raw_angle = std::atan2(std::abs(ema_q_[c]), std::abs(ema_i_[c]))
                              * (180.0f / (float)M_PI);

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

std::vector<SatObservation> ChannelManager::collect_pvt_observations(
    const TrackingEpochSnapshot &snap,
    std::function<void(const std::string &)> debug_log_cb)
{
    std::lock_guard<std::mutex> lk(mtx_);
    std::vector<SatObservation> pvt_obs;

    // 1. Collect reference time candidates only from high-integrity GPS channels
    std::vector<double> ref_candidates;
    for (int c = 0; c < NUM_CHANNELS; c++) {
        if (snap.channels[c].state == TrackingState::NARROW_TRACKING && snap.channels[c].prn <= 32) {
            if (chan_pli_[c] >= 0.85f && ema_cn0_[c] >= 38.0f &&
                decoders_[c] && decoders_[c]->is_synced()) {
                double t = decoders_[c]->get_current_bit_tx_time_sec();
                if (t > 1000.0) {
                    double sub_ms = (hatch_count_[c] > 0) ? hatch_sub_ms_[c] : ((double)snap.channels[c].epoch_idx / 16368.0);
                    double full_tx = t + ((double)ms_in_current_bit_[c] - sub_ms) * 0.001;
                    ref_candidates.push_back(full_tx);
                }
            }
        }
    }

    double ref_gps_tow = 0.0;
    if (!ref_candidates.empty()) {
        std::sort(ref_candidates.begin(), ref_candidates.end());
        ref_gps_tow = ref_candidates[ref_candidates.size() / 2];
    }

    // 2. Harvest observations gated by DO-229E §2.1.4.1.2 Measurement Quality Monitoring
    for (int c = 0; c < NUM_CHANNELS; c++) {
        const auto &ch = snap.channels[c];
        bool is_sbas = (ch.prn >= 120);

        if (ch.state == TrackingState::NARROW_TRACKING) {
            // DO-229E §2.1.4.1.2: Gate out fading SVs (like setting PRN 27) & un-smoothed channels
            float min_cn0 = is_sbas ? 36.0f : 38.5f;
            float min_pli = 0.85f;
            int   min_hatch_ms = is_sbas ? 15000 : 3000; // Require 15s smoothing for GEO, 3s for GPS

            if (chan_pli_[c] < min_pli || ema_cn0_[c] < min_cn0 || ch.c_n0_db_hz < (min_cn0 - 1.5f) ||
                hatch_count_[c] < min_hatch_ms) {
                continue;
            }

            if (is_sbas) {
                if (waas_decoders_[c] && waas_decoders_[c]->has_ephemeris() && ref_gps_tow > 1000.0) {
                    double sub_ms = hatch_sub_ms_[c];
                    double approx_geo_tx = ref_gps_tow - 0.055;
                    double n_ms = std::round((approx_geo_tx + sub_ms * 0.001) * 1000.0);
                    double tx_sec = (n_ms - sub_ms) * 0.001;

                    SatObservation so;
                    so.prn = ch.prn;
                    so.tx_time_sec = tx_sec;
                    so.sub_ms = sub_ms;
                    so.doppler_hz = ema_doppler_[c];
                    so.cn0_dbhz = ema_cn0_[c];
                    so.is_sbas = true;
                    so.waas_eph = waas_decoders_[c]->get_ephemeris();
                    pvt_obs.push_back(so);
                }
            } else {
                if (decoders_[c] && decoders_[c]->is_synced() && decoders_[c]->has_ephemeris()) {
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

                    double sub_ms = hatch_sub_ms_[c];
                    double tx_sec = bit_tx + ((double)ms_in_current_bit_[c] - sub_ms) * 0.001;

                    SatObservation so;
                    so.prn = ch.prn;
                    so.tx_time_sec = tx_sec;
                    so.sub_ms = sub_ms;
                    so.doppler_hz = ema_doppler_[c];
                    so.cn0_dbhz = ema_cn0_[c];
                    so.is_sbas = false;
                    so.eph = decoders_[c]->get_ephemeris();
                    pvt_obs.push_back(so);
                }
            }
        }
    }

    if (pvt_obs.size() >= 4) {
        std::vector<double> gps_txs;
        for (const auto &o : pvt_obs) {
            if (!o.is_sbas)
                gps_txs.push_back(o.tx_time_sec);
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

            if (!o.is_sbas && diff < 0.018) {
                filtered.push_back(o);
            } else if (o.is_sbas) {
                filtered.push_back(o);
            } else if (sf_diff < 0.018 && !o.is_sbas) {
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
                        if (snap.channels[c].prn == o.prn && (diff > 1.0 || (decoders_[c] && decoders_[c]->get_parity_fail_count() > 0))) {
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
/*
std::vector<SatObservation> ChannelManager::collect_pvt_observations(
    const TrackingEpochSnapshot &snap,
    std::function<void(const std::string &)> debug_log_cb)
{
    std::lock_guard<std::mutex> lk(mtx_);
    std::vector<SatObservation> pvt_obs;

    std::vector<double> ref_candidates;
    for (int c = 0; c < NUM_CHANNELS; c++) {
        if (snap.channels[c].state == TrackingState::NARROW_TRACKING && snap.channels[c].prn <= 32) {
            if (decoders_[c] && decoders_[c]->is_synced()) {
                double t = decoders_[c]->get_current_bit_tx_time_sec();
                if (t > 1000.0) {
                    double sub_ms = (hatch_count_[c] > 0) ? hatch_sub_ms_[c] : ((double)snap.channels[c].epoch_idx / 16368.0);
                    double full_tx = t + ((double)ms_in_current_bit_[c] - sub_ms) * 0.001;
                    ref_candidates.push_back(full_tx);
                }
            }
        }
    }

    double ref_gps_tow = 0.0;
    if (!ref_candidates.empty()) {
        std::sort(ref_candidates.begin(), ref_candidates.end());
        ref_gps_tow = ref_candidates[ref_candidates.size() / 2];
    }

    for (int c = 0; c < NUM_CHANNELS; c++) {
        const auto &ch = snap.channels[c];
        bool is_sbas = (ch.prn >= 120);

        if (ch.state == TrackingState::NARROW_TRACKING) {
            if (chan_pli_[c] < 0.35f || ema_cn0_[c] < 29.0f) {
                continue;
            }

            if (is_sbas) {
                if (waas_decoders_[c] && waas_decoders_[c]->has_ephemeris() && ref_gps_tow > 1000.0) {
                    double sub_ms = (hatch_count_[c] > 0) ? hatch_sub_ms_[c] : ((double)ch.epoch_idx / 16368.0);
                    double approx_geo_tx = ref_gps_tow - 0.055;
                    double n_ms = std::round((approx_geo_tx + sub_ms * 0.001) * 1000.0);
                    double tx_sec = (n_ms - sub_ms) * 0.001;

                    SatObservation so;
                    so.prn = ch.prn;
                    so.tx_time_sec = tx_sec;
                    so.sub_ms = sub_ms;
                    so.doppler_hz = ema_doppler_[c];
                    so.cn0_dbhz = ch.c_n0_db_hz;
                    so.is_sbas = true;
                    so.waas_eph = waas_decoders_[c]->get_ephemeris();
                    pvt_obs.push_back(so);
                }
            } else {
                if (decoders_[c] && decoders_[c]->is_synced() && decoders_[c]->has_ephemeris()) {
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

                    double sub_ms = (hatch_count_[c] > 0) ? hatch_sub_ms_[c] : ((double)ch.epoch_idx / 16368.0);
                    double tx_sec = bit_tx + ((double)ms_in_current_bit_[c] - sub_ms) * 0.001;

                    SatObservation so;
                    so.prn = ch.prn;
                    so.tx_time_sec = tx_sec;
                    so.sub_ms = sub_ms;
                    so.doppler_hz = ema_doppler_[c];
                    so.cn0_dbhz = ch.c_n0_db_hz;
                    so.is_sbas = false;
                    so.eph = decoders_[c]->get_ephemeris();
                    pvt_obs.push_back(so);
                }
            }
        }
    }

    if (pvt_obs.size() >= 4) {
        std::vector<double> gps_txs;
        for (const auto &o : pvt_obs) {
            if (!o.is_sbas)
                gps_txs.push_back(o.tx_time_sec);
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

            if (!o.is_sbas && diff < 0.018) {
                filtered.push_back(o);
            } else if (o.is_sbas) {
                filtered.push_back(o);
            } else if (sf_diff < 0.018 && !o.is_sbas) {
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
                        if (snap.channels[c].prn == o.prn && (diff > 1.0 || (decoders_[c] && decoders_[c]->get_parity_fail_count() > 0))) {
                            soft_resync_channel_locked(c);
                        }
                    }
                }
            }
        }
        pvt_obs = std::move(filtered);
    }
    return pvt_obs;
} */

void ChannelManager::soft_resync_all() {
    std::lock_guard<std::mutex> lk(mtx_);
    for (int c = 0; c < NUM_CHANNELS; c++) {
        if (waas_decoders_[c] && waas_decoders_[c]->has_ephemeris() && chan_pli_[c] > 0.70f)
            continue;
        soft_resync_channel_locked(c);
    }
}

void ChannelManager::soft_resync_channel_locked(int c) {
    if (decoders_[c]) decoders_[c]->reset_sync();
    if (waas_decoders_[c]) waas_decoders_[c]->reset_sync();
    bit_sync_done_[c] = false;
    bit_epochs_[c] = 0;
    ms_in_current_bit_[c] = 0;
    pending_rollover_[c] = 0;
    bit_accumulator_[c] = 0;
    has_prev_epoch_[c] = false;
    sbas_sym_count_[c] = 0;
    std::fill(std::begin(bit_sync_hist_[c]), std::end(bit_sync_hist_[c]), 0);
}

void ChannelManager::reset_channel_locked(int c, uint8_t old_prn) {
    (void)old_prn;
    ema_doppler_[c] = 0.0f;
    ema_cn0_[c] = 0.0f;
    smooth_code_phase_[c] = 0.0;
    hatch_sub_ms_[c] = 0.0;
    hatch_count_[c] = 0;
    ema_i_[c] = 0.0f;
    ema_q_[c] = 0.0f;
    ui_update_counter_[c] = 0;
    display_mag_[c] = 0.0f;
    display_angle_[c] = 0.0f;
    chan_pli_[c] = 0.0f;
    chan_fault_count_[c] = 0;
    last_seen_bit_tx_[c] = 0.0;
    stale_decoder_count_[c] = 0;
    bit_sync_done_[c] = false;
    bit_epochs_[c] = 0;
    ms_in_current_bit_[c] = 0;
    pending_rollover_[c] = 0;
    eph_logged_[c] = false;
    has_prev_epoch_[c] = false;
    sbas_sym_count_[c] = 0;
    std::fill(std::begin(bit_sync_hist_[c]), std::end(bit_sync_hist_[c]), 0);

    if (decoders_[c]) {
        delete decoders_[c];
        decoders_[c] = nullptr;
    }
    if (waas_decoders_[c]) {
        delete waas_decoders_[c];
        waas_decoders_[c] = nullptr;
    }
}