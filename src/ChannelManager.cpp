#include "ChannelManager.hpp"

ChannelManager::ChannelManager()
{
    for (int c = 0; c < NUM_CHANNELS; c++) {
        l1if_c_chan_init(&ch_[c]);
        decoders_[c] = nullptr;
        waas_decoders_[c] = nullptr;
    }
}

ChannelManager::~ChannelManager()
{
    std::lock_guard<std::mutex> lk(mtx_);
    for (int c = 0; c < NUM_CHANNELS; c++) {
        delete_decoders_locked(c);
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
        l1if_c_chan_sync_on_startup(&ch_[c]);
    }
}

void ChannelManager::soft_resync_all()
{
    std::lock_guard<std::mutex> lk(mtx_);
    for (int c = 0; c < NUM_CHANNELS; c++) {
        if (waas_decoders_[c] && waas_decoders_[c]->has_ephemeris() && ch_[c].chan_pli > 0.70f)
            continue;
        soft_resync_channel_locked(c);
    }
}

void ChannelManager::delete_decoders_locked(int c)
{
    if (decoders_[c]) {
        delete decoders_[c];
        decoders_[c] = nullptr;
    }
    if (waas_decoders_[c]) {
        delete waas_decoders_[c];
        waas_decoders_[c] = nullptr;
    }
}

void ChannelManager::soft_resync_channel_locked(int c)
{
    if (decoders_[c]) decoders_[c]->reset_sync();
    if (waas_decoders_[c]) waas_decoders_[c]->reset_sync();
    l1if_c_chan_soft_resync(&ch_[c]);
}

void ChannelManager::reset_channel_locked(int c, uint8_t old_prn)
{
    (void)old_prn;
    l1if_c_chan_reset(&ch_[c]);
    delete_decoders_locked(c);
}
