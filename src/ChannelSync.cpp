#include "ChannelManager.hpp"

namespace {

l1if_c_chan_epoch_in_t to_c_epoch_in(const ChannelObservables &ch) {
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

void ChannelManager::process_1ms_epoch(const TrackingEpochSnapshot &s,
                                       std::function<void(const std::string &)> debug_log_cb)
{
    std::lock_guard<std::mutex> lk(mtx_);
    uint64_t prev_epoch = prev_sys_epoch_ms_;
    uint64_t dropped_ms = 0ULL;
    if (l1if_c_chan_check_telemetry_gap(&prev_sys_epoch_ms_, s.epoch_counter_ms, &dropped_ms)) {
        if (debug_log_cb) {
            debug_log_cb("[!] TELEMETRY GAP: dropped " + std::to_string(dropped_ms) +
                         " ms (epoch " + std::to_string(prev_epoch) + " -> " +
                         std::to_string(s.epoch_counter_ms) + ") - resyncing channels & Hatch");
        }
        for (int c = 0; c < NUM_CHANNELS; c++) {
            if (s.channels[c].state != TrackingState::IDLE) {
                soft_resync_channel_locked(c);
            }
        }
    }

    for (int c = 0; c < NUM_CHANNELS; c++) {
        const auto &ch = s.channels[c];
        l1if_c_chan_epoch_in_t in = to_c_epoch_in(ch);
        l1if_c_chan_sync_events_t ev{};
        l1if_c_chan_step_1ms(&ch_[c], &in, &ev);

        if (ev.need_decoder_reset) {
            delete_decoders_locked(c);
        }

        if (ev.need_waas_decoder_create) {
            if (!waas_decoders_[c]) {
                waas_decoders_[c] = new WaasDecoder(ch.prn);
                if (raw_nav_cb_) waas_decoders_[c]->set_raw_frame_callback(raw_nav_cb_);
            }
            if (debug_log_cb) {
                debug_log_cb("WAAS 500-SPS SYMBOL SYNC LOCKED PRN " + std::to_string(ch.prn) +
                             " | Bin: " + std::to_string(ev.lock_bin) +
                             " | Flips: " + std::to_string(ev.lock_max_flips) + "/" +
                             std::to_string(ev.lock_min_flips));
            }
        }

        if (ev.need_gps_decoder_create) {
            if (!decoders_[c]) {
                decoders_[c] = new NavDecoder(ch.prn);
                if (raw_nav_cb_) decoders_[c]->set_raw_frame_callback(raw_nav_cb_);
            }
            if (ConstellationManager::getInstance().hasValidEphemeris(ch.prn)) {
                decoders_[c]->inject_ephemeris(ConstellationManager::getInstance().getEphemeris(ch.prn));
                if (debug_log_cb) {
                    debug_log_cb("HOT START: Injected stored ephemeris for PRN " + std::to_string(ch.prn));
                }
            }
            if (debug_log_cb) {
                debug_log_cb("BIT SYNC LOCKED PRN " + std::to_string(ch.prn) +
                             " | Bin: " + std::to_string(ev.lock_bin) +
                             " | Flips: " + std::to_string(ev.lock_max_flips));
            }
        }

        for (int i = 0; i < ev.num_waas_syms; ++i) {
            if (waas_decoders_[c]) waas_decoders_[c]->process_soft_symbol(ev.waas_syms[i]);
        }
        for (int i = 0; i < ev.num_gps_bits; ++i) {
            if (decoders_[c]) decoders_[c]->process_bit(ev.gps_bits[i]);
        }
    }
}
