#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "spc.h"
#include "tracking_ipc.h"
#include "trkchan.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t default_spacing;
    uint8_t default_max_nms;
    bool    diag_verbose;
} trkd_runtime_cfg_t;

typedef struct {
    bool              enabled;
    uint8_t           prn;
    uint32_t          assign_seq;
    channel_tracker_t tracker;
    int               pipeline_flush_count;
    FILE             *debug_log;
    int               log_count;
    uint32_t          diag_epochs;
    bool              prev_is_fll;
    uint32_t          last_warn_epoch;
    int32_t           prev_ip;
    int32_t           prev_qp;
    uint16_t          prev_epoch_idx;
    uint16_t          zombie_count;
} trkd_active_channel_t;

void trkd_log(const char *fmt, ...);

void trkd_handle_cmd(int spc_fd,
                     trkd_active_channel_t channels[NUM_CHANNELS],
                     const struct ChannelControlCommand *cmd,
                     const trkd_runtime_cfg_t *rt_cfg);

void trkd_start_debug_logs(trkd_active_channel_t channels[NUM_CHANNELS]);

void trkd_close_debug_logs(trkd_active_channel_t channels[NUM_CHANNELS]);

void trkd_process_channel_epoch(int spc_fd,
                                uint8_t ch_idx,
                                trkd_active_channel_t *ch,
                                const struct spc_channel_data *hw,
                                struct ChannelObservables *obs,
                                uint64_t epoch_counter_ms,
                                const trkd_runtime_cfg_t *rt_cfg);

#ifdef __cplusplus
}
#endif
