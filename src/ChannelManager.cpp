#include "ChannelManager.hpp"

ChannelManager::ChannelManager()
{
    for (int c = 0; c < NUM_CHANNELS; c++) {
        decoders_[c] = nullptr;
        waas_decoders_[c] = nullptr;
        eviction_pending_[c] = false;
    }
}

ChannelManager::~ChannelManager()
{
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
    (void)drained;
    for (int c = 0; c < NUM_CHANNELS; c++) {
        chan_pli_[c] = 1.0f;
        eviction_pending_[c] = false;
    }
}

void ChannelManager::soft_resync_all()
{
    std::lock_guard<std::mutex> lk(mtx_);
    for (int c = 0; c < NUM_CHANNELS; c++) {
        if (waas_decoders_[c] && waas_decoders_[c]->has_ephemeris() && chan_pli_[c] > 0.70f)
            continue;
        soft_resync_channel_locked(c);
    }
}

void ChannelManager::soft_resync_channel_locked(int c)
{
    if (decoders_[c]) decoders_[c]->reset_sync();
    last_seen_bit_tx_[c] = 0.0;
    stale_decoder_count_[c] = 0;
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

void ChannelManager::reset_channel_locked(int c, uint8_t old_prn)
{
    (void)old_prn;
    ema_doppler_[c] = 0.0f;
    ema_cn0_[c] = 0.0f;
    smooth_code_phase_[c] = 0.0;
    hatch_sub_ms_[c] = 0.0;
    hatch_count_[c] = 0;
    adr_cycles_[c] = 0.0;
    adr_lock_ms_[c] = 0;
    adr_valid_[c] = false;
    adr_cycle_slip_[c] = false;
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
