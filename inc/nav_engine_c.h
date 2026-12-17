#ifndef L1IF_NAV_ENGINE_C_H
#define L1IF_NAV_ENGINE_C_H

#include <pthread.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "binary_logger_c.h"
#include "l1if_hal.h"
#include "l1if_proto.h"
#include "nav_channel_c.h"
#include "nav_lpv_hysteresis_c.h"
#include "nav_pvt_c.h"
#include "nav_search_c.h"
#include "network_interface_c.h"
#include "tracking_ipc.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    L1IF_START_COLD = 1,
    L1IF_START_MILD = 2,
    L1IF_START_WARM = 3,
    L1IF_START_HOT  = 4
} l1if_c_start_mode_t;

typedef void (*l1if_c_bool_fn)(bool enabled, void *ctx);

typedef struct {
    uint64_t records_total;
    uint64_t trk_snap_pkts;
    uint64_t sync_obs_pkts;
    uint64_t raw_nav_pkts;
    uint64_t nav_pvt_pkts;
    uint64_t status_pkts;
    uint64_t other_pkts;
    uint64_t pvt_epochs;
    uint64_t pvt_fixes;
    uint32_t last_gps_week;
    l1if_c_pvt_sol_t last_pvt;
    char error_msg[256];
} l1if_c_replay_stats_t;

typedef struct {
    int spc_fd;
    int shm_fd;
    l1if_shm_block_t *shm_block;
    c_spsc_ring_buffer_t *ring_buffer;
    ipc_queue_t *cmd_queue;

    l1if_c_search_mgr_t search_mgr;
    l1if_c_chan_mgr_t chan_mgr;
    l1if_c_net_if_t net_if;
    l1if_c_binary_logger_t bin_log;
    pthread_mutex_t dbg_mtx;

    uint32_t ui_bcast_div;
    uint64_t last_status_sec;

    struct TrackingEpochSnapshot snap;
    l1if_ui_chan_t ui_chans[NUM_CHANNELS];
    l1if_c_start_mode_t start_mode;
    uint32_t latest_gps_week;
    l1if_c_pvt_sol_t last_pvt;
    uint64_t target_epoch_mod200;
    uint64_t pvt_fix_counter;
    int consecutive_pvt_rejections;
    l1if_c_lpv_hysteresis_t lpv_hyst;
    hal_pps_discipliner_t pps_disc;

    int64_t last_low_log_sec;
    int64_t last_rej_log_sec;

    bool bin_log_enabled;
    bool replay_mode;
    bool initialized;

    l1if_c_log_fn raw_ui_log_cb;
    l1if_c_log_fn debug_log_cb;
    void *log_ctx;
    l1if_c_bool_fn dbg_log_toggle_cb;
    void *dbg_toggle_ctx;
} l1if_c_nav_engine_t;

void l1if_c_nav_engine_construct(l1if_c_nav_engine_t *eng);
void l1if_c_nav_engine_set_bin_log(l1if_c_nav_engine_t *eng, bool enabled);
void l1if_c_nav_engine_set_dbg_toggle_cb(l1if_c_nav_engine_t *eng, l1if_c_bool_fn cb, void *ctx);

bool l1if_c_nav_engine_init(l1if_c_nav_engine_t *eng,
                            l1if_c_log_fn ui_log_cb,
                            l1if_c_log_fn debug_log_cb,
                            void *log_ctx);

bool l1if_c_nav_engine_init_replay(l1if_c_nav_engine_t *eng,
                                   l1if_c_log_fn ui_log_cb,
                                   l1if_c_log_fn debug_log_cb,
                                   void *log_ctx);

int  l1if_c_nav_engine_replay_file(l1if_c_nav_engine_t *eng,
                                   const char *path,
                                   l1if_c_replay_stats_t *out_stats);

bool l1if_c_nav_engine_step(l1if_c_nav_engine_t *eng);
void l1if_c_nav_engine_shutdown(l1if_c_nav_engine_t *eng);

/* Internal executive helpers shared across nav_engine_*_c.c */
void l1if_c_nav_engine_ui_log(const char *msg, void *ctx);
void l1if_c_nav_engine_dbg_log(const char *msg, void *ctx);
void l1if_c_nav_engine_emit_debug_msg(l1if_c_nav_engine_t *eng, uint8_t level,
                                      uint8_t subsys, const char *msg);
void l1if_c_nav_engine_process_5hz_pvt(l1if_c_nav_engine_t *eng,
                                       const l1if_c_sat_obs_t *pvt_obs,
                                       size_t n_obs,
                                       uint64_t latched_epoch_ms,
                                       int active_channels);
size_t l1if_c_nav_engine_format_stack_revs(const l1if_c_nav_engine_t *eng,
                                           char *out, size_t cap);
size_t l1if_c_nav_engine_handle_c2(l1if_c_nav_engine_t *eng,
                                   const char *cmd, char *reply, size_t reply_cap);
void l1if_c_nav_engine_publish_sensor_status(l1if_c_nav_engine_t *eng, int active_channels);
void l1if_c_nav_engine_broadcast_sky_map(l1if_c_nav_engine_t *eng);
void l1if_c_nav_engine_purge_level(l1if_c_nav_engine_t *eng, int level);
void l1if_c_nav_engine_run_startup(l1if_c_nav_engine_t *eng);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_NAV_ENGINE_C_H */
