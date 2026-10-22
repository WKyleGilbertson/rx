#include "TrackingManager.h"
#include "g2init.h"
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sched.h>
#include <iostream>

TrackingManager::TrackingManager(const char* spc_device) {
    spc_fd_ = open(spc_device, O_RDWR);
    if (spc_fd_ < 0) {
        perror("[-] Failed to open /dev/spc");
    }
}

TrackingManager::~TrackingManager() {
    stop();
    if (spc_fd_ >= 0) close(spc_fd_);
}

void TrackingManager::assign_channel(uint8_t ch, uint8_t prn, double est_doppler, uint16_t chip_phase) {
    if (ch >= SPC_NUM_CHANNELS) return;

    if (channels_[ch].tracker) {
        delete channels_[ch].tracker;
        channels_[ch].tracker = nullptr;
    }

    G2INIT ca_engine(prn, 0);

    // Compute NCO seed words
    double real_if = 4092000.0;
    double real_code = 1023000.0;
    double tcxo_hz = 16368000.0;

    uint32_t seed_carr = (uint32_t)(((real_if + est_doppler) / tcxo_hz) * 4294967296.0);
    uint32_t seed_code = (uint32_t)(((real_code + (est_doppler / 1540.0f)) / tcxo_hz) * 4294967296.0);

    channel_config_t cfg = {0};
    cfg.channel_idx = ch;
    cfg.ctrl_strobe = SPC_STROBE_ARM_ALL;
    cfg.spacing = 8; // 0.5 chip
    cfg.nms = 0;     // 1 ms
    cfg.carr_freq = seed_carr;
    cfg.code_freq = seed_code;
    cfg.g1_seed = ca_engine.G1a[chip_phase];
    cfg.g2_seed = ca_engine.G2a[chip_phase];
    cfg.code_phase = chip_phase;

    ioctl(spc_fd_, SPC_IOC_CONFIG_CH, &cfg);

    channels_[ch].prn = prn;
    channels_[ch].tracker = new ChannelTracker(est_doppler);
    channels_[ch].pipeline_flush_count = 3; // Flush 2ms hardware pipeline
    channels_[ch].mode = ChannelMode::INITIALIZING;
}

void TrackingManager::release_channel(uint8_t ch) {
    if (ch >= SPC_NUM_CHANNELS) return;
    channels_[ch].mode = ChannelMode::DISABLED;
    if (channels_[ch].tracker) {
        delete channels_[ch].tracker;
        channels_[ch].tracker = nullptr;
    }
}

bool TrackingManager::pop_snapshot(TrackingEpochSnapshot &out) {
    return ring_buffer_.pop(out);
}

bool TrackingManager::start() {
    if (spc_fd_ < 0) return false;
    running_ = true;
    worker_ = std::thread(&TrackingManager::daemon_loop, this);

    // Elevate priority to real-time FIFO
    sched_param sch_params;
    sch_params.sched_priority = 80;
    pthread_setschedparam(worker_.native_handle(), SCHED_FIFO, &sch_params);

    return true;
}

void TrackingManager::stop() {
    if (running_) {
        running_ = false;
        if (worker_.joinable()) worker_.join();
    }
}

void TrackingManager::daemon_loop() {
    spc_epoch_data raw_epoch;

    while (running_) {
        // Blocks on kernel kfifo wake-up (1 kHz cadence)
        ssize_t bytes = read(spc_fd_, &raw_epoch, sizeof(raw_epoch));
        if (bytes != sizeof(raw_epoch)) continue;

        TrackingEpochSnapshot snap;
        snap.epoch_counter_ms = raw_epoch.system_epoch;

        for (uint8_t c = 0; c < SPC_NUM_CHANNELS; c++) {
            auto &cfg = channels_[c];
            auto &obs = snap.channels[c];
            obs.prn = cfg.prn;

            if (cfg.mode == ChannelMode::DISABLED || !cfg.tracker) {
                obs.state = TrackingState::IDLE;
                continue;
            }

            const auto &hw = raw_epoch.ch[c];
            obs.i_prompt = hw.ip;
            obs.q_prompt = hw.qp;
            obs.i_early  = hw.ie;
            obs.q_early  = hw.qe;
            obs.i_late   = hw.il;
            obs.q_late   = hw.ql;
            obs.carrier_phase_rad = (double)hw.carrier_phase * (2.0 * M_PI / 4294967296.0);
            obs.code_phase_chips = (double)(hw.epoch_idx) / 16.0f;

            // Pipeline flush handling
            if (cfg.mode == ChannelMode::INITIALIZING) {
                obs.state = TrackingState::PULL_IN;
                if (--cfg.pipeline_flush_count <= 0) {
                    cfg.mode = ChannelMode::TRACKING;
                }
                continue;
            }

            // Normal tracking execution
            channel_nco_update_t upd = cfg.tracker->process_epoch(hw, c);
            ioctl(spc_fd_, SPC_IOC_UPDATE_NCO, &upd);

            obs.c_n0_db_hz  = cfg.tracker->get_cn0_dbhz();
            obs.doppler_hz   = cfg.tracker->get_doppler();
            obs.state        = cfg.tracker->is_fll() ? TrackingState::WIDE_TRACKING 
                                                     : TrackingState::NARROW_TRACKING;
            obs.carr_dphase  = upd.carr_freq;
            obs.code_dphase  = upd.code_freq;
        }

        ring_buffer_.push(snap);
    }
}