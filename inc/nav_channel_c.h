#ifndef L1IF_NAV_CHANNEL_C_H
#define L1IF_NAV_CHANNEL_C_H

#include <pthread.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "channel_obs_c.h"
#include "channel_sync_c.h"
#include "l1if_proto.h"
#include "nav_decoder_c.h"
#include "nav_pvt_c.h"
#include "tracking_ipc.h"
#include "waas_decoder_c.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*l1if_c_log_fn)(const char *msg, void *ctx);
typedef void (*l1if_c_raw_nav_fn)(uint8_t prn, uint8_t len, double rx_tow_sec,
                                  const uint8_t *data, void *ctx);

typedef struct {
    pthread_mutex_t mtx;
    uint64_t prev_sys_epoch_ms;
    l1if_c_chan_state_t ch[NUM_CHANNELS];
    l1if_c_nav_decoder_t gps_dec[NUM_CHANNELS];
    bool gps_dec_active[NUM_CHANNELS];
    l1if_c_waas_decoder_t waas_dec[NUM_CHANNELS];
    bool waas_dec_active[NUM_CHANNELS];
    l1if_c_raw_nav_fn raw_nav_cb;
    void *raw_nav_ctx;
} l1if_c_chan_mgr_t;

void l1if_c_nav_decode_almanac_iono_utc(const l1if_c_nav_decoder_t *dec);
void l1if_c_nav_log_ephem_event(const l1if_c_nav_decoder_t *dec, l1if_c_eph_event_t ev);
void l1if_c_nav_dispatch_gps_bit(l1if_c_nav_decoder_t *dec, int8_t bit,
                                 l1if_c_raw_nav_fn raw_cb, void *raw_ctx);
void l1if_c_nav_dispatch_waas_event(l1if_c_waas_decoder_t *dec,
                                    const l1if_c_waas_frame_event_t *ev,
                                    bool quiet, l1if_c_raw_nav_fn raw_cb, void *raw_ctx);

void l1if_c_chan_mgr_init(l1if_c_chan_mgr_t *cm);
void l1if_c_chan_mgr_destroy(l1if_c_chan_mgr_t *cm);
void l1if_c_chan_mgr_set_raw_nav_cb(l1if_c_chan_mgr_t *cm, l1if_c_raw_nav_fn cb, void *ctx);

void l1if_c_chan_mgr_sync_on_startup(l1if_c_chan_mgr_t *cm,
                                     c_spsc_ring_buffer_t *rb,
                                     struct TrackingEpochSnapshot *latest_snap);

void l1if_c_chan_mgr_soft_resync_all(l1if_c_chan_mgr_t *cm);

void l1if_c_chan_mgr_process_1ms(l1if_c_chan_mgr_t *cm,
                                 const struct TrackingEpochSnapshot *snap,
                                 l1if_c_log_fn debug_log_cb, void *log_ctx);

size_t l1if_c_chan_mgr_collect_pvt_obs(l1if_c_chan_mgr_t *cm,
                                       const struct TrackingEpochSnapshot *snap,
                                       l1if_c_sat_obs_t out_obs[NUM_CHANNELS],
                                       l1if_c_log_fn debug_log_cb, void *log_ctx);

void l1if_c_chan_mgr_update_ui(l1if_c_chan_mgr_t *cm,
                               const struct TrackingEpochSnapshot *snap,
                               const bool masked_prns[256],
                               int64_t prn_cooldown_ms[256],
                               int64_t now_mono_ms,
                               ipc_queue_t *cmd_queue,
                               l1if_ui_chan_t out_ui[NUM_CHANNELS],
                               int *out_active_count,
                               int *out_free_channel,
                               uint32_t *latest_gps_week,
                               l1if_c_log_fn ui_log_cb,
                               l1if_c_log_fn debug_log_cb,
                               void *log_ctx);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_NAV_CHANNEL_C_H */
