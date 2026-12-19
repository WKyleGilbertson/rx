#define _GNU_SOURCE
#include "nav_engine_c.h"
#include "constellation_c.h"
#include "eeprom_storage_c.h"
#include "waas_store_c.h"
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

static bool spsc_pop_snap(c_spsc_ring_buffer_t *rb, struct TrackingEpochSnapshot *item) {
    size_t tail = atomic_load_explicit(&rb->tail, memory_order_relaxed);
    size_t head = atomic_load_explicit(&rb->head, memory_order_acquire);
    if (tail == head) return false;
    *item = rb->buffer[tail & (RING_BUFFER_SIZE - 1U)];
    atomic_store_explicit(&rb->tail, tail + 1U, memory_order_release);
    return true;
}

void l1if_c_nav_engine_ui_log(const char *msg, void *ctx) {
    l1if_c_nav_engine_t *eng = (l1if_c_nav_engine_t *)ctx;
    if (!eng || !msg) return;
    if (eng->raw_ui_log_cb) eng->raw_ui_log_cb(msg, eng->log_ctx);
    if (eng->replay_mode) return;
    uint8_t lvl = L1IF_DBG_LEVEL_INFO;
    if (strncmp(msg, "[-]", 3U) == 0)      lvl = L1IF_DBG_LEVEL_ERROR;
    else if (strncmp(msg, "[!]", 3U) == 0) lvl = L1IF_DBG_LEVEL_WARN;
    else if (msg[0] == '[')                lvl = L1IF_DBG_LEVEL_EVENT;
    l1if_c_nav_engine_emit_debug_msg(eng, lvl, 0U, msg);
}

void l1if_c_nav_engine_dbg_log(const char *msg, void *ctx) {
    l1if_c_nav_engine_t *eng = (l1if_c_nav_engine_t *)ctx;
    if (eng && msg && eng->debug_log_cb) eng->debug_log_cb(msg, eng->log_ctx);
}

static void on_raw_nav_frame(uint8_t prn, uint8_t len, double rx_tow_sec,
                             const uint8_t *data, void *ctx) {
    l1if_c_nav_engine_t *eng = (l1if_c_nav_engine_t *)ctx;
    if (!eng) return;
    l1if_raw_nav_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.prn = prn;
    frame.frame_len = (len <= L1IF_RAW_NAV_MAX_BYTES) ? len : (uint8_t)L1IF_RAW_NAV_MAX_BYTES;
    frame.rx_tow_sec = rx_tow_sec;
    if (data && frame.frame_len > 0U) memcpy(frame.data, data, frame.frame_len);
    l1if_c_net_broadcast_raw_nav_frame(&eng->net_if, &frame, eng->snap.epoch_counter_ms);
    l1if_c_binlog_write_record(&eng->bin_log, PKT_TYPE_RAW_NAV_FRAME,
                               eng->snap.epoch_counter_ms, &frame, (uint16_t)sizeof(frame));
}

static void on_c2_ch_ctrl(const struct ChannelControlCommand *cmd, void *ctx) {
    l1if_c_nav_engine_t *eng = (l1if_c_nav_engine_t *)ctx;
    if (eng && eng->cmd_queue && cmd) ipc_queue_send(eng->cmd_queue, cmd, 100);
}

static size_t on_c2_ascii(const char *cmd, char *reply, size_t cap, void *ctx) {
    l1if_c_nav_engine_t *eng = (l1if_c_nav_engine_t *)ctx;
    return eng ? l1if_c_nav_engine_handle_c2(eng, cmd, reply, cap) : 0U;
}

void l1if_c_nav_engine_construct(l1if_c_nav_engine_t *eng) {
    if (!eng) return;
    memset(eng, 0, sizeof(*eng));
    eng->spc_fd = -1;
    eng->shm_fd = -1;
    eng->start_mode = L1IF_START_COLD;
    eng->last_low_log_sec = l1if_c_mono_sec() - 10;
    eng->last_rej_log_sec = l1if_c_mono_sec() - 10;
    pthread_mutex_init(&eng->dbg_mtx, NULL);
    l1if_c_search_mgr_init(&eng->search_mgr);
    l1if_c_chan_mgr_init(&eng->chan_mgr);
    l1if_c_net_init(&eng->net_if);
    l1if_c_binlog_init(&eng->bin_log);
    l1if_c_lpv_hysteresis_reset(&eng->lpv_hyst);
    eng->initialized = true;
}

void l1if_c_nav_engine_set_dbg_toggle_cb(l1if_c_nav_engine_t *eng, l1if_c_bool_fn cb, void *ctx) {
    if (!eng) return;
    eng->dbg_log_toggle_cb = cb;
    eng->dbg_toggle_ctx = ctx;
}

bool l1if_c_nav_engine_init(l1if_c_nav_engine_t *eng, l1if_c_log_fn ui_log_cb,
                            l1if_c_log_fn debug_log_cb, void *log_ctx) {
    if (!eng) return false;
    eng->replay_mode = false;
    l1if_c_eeprom_set_writes_enabled(true);
    eng->raw_ui_log_cb = ui_log_cb;
    eng->debug_log_cb = debug_log_cb;
    eng->log_ctx = log_ctx;

    eng->spc_fd = hal_spc_open();
    eng->shm_fd = shm_open("/l1if_telemetry", O_RDWR, 0666);
    if (eng->shm_fd < 0) {
        fprintf(stderr, "[-] Failed to open /dev/shm/l1if_telemetry. Is l1iftrkd running?\n");
        return false;
    }
    void *mapped = mmap(0, sizeof(l1if_shm_block_t), PROT_READ | PROT_WRITE, MAP_SHARED, eng->shm_fd, 0);
    if (mapped == MAP_FAILED) {
        fprintf(stderr, "[-] Failed to mmap /dev/shm/l1if_telemetry\n");
        close(eng->shm_fd); eng->shm_fd = -1;
        return false;
    }
    eng->shm_block = (l1if_shm_block_t *)mapped;
    eng->ring_buffer = &eng->shm_block->telemetry;
    eng->cmd_queue = &eng->shm_block->cmd_ring;

    l1if_c_chan_mgr_sync_on_startup(&eng->chan_mgr, eng->ring_buffer, &eng->snap);
    l1if_c_chan_mgr_set_raw_nav_cb(&eng->chan_mgr, on_raw_nav_frame, eng);

    bool udp_ok = l1if_c_net_init_udp_broadcast(&eng->net_if, L1IF_PORT_PVT_NI);
    bool c2_ok = l1if_c_net_init_c2_listener(&eng->net_if, L1IF_PORT_C2_CMD);
    if (eng->bin_log_enabled && l1if_c_binlog_open_session(&eng->bin_log, eng->net_if.dev_tag, "nav")) {
        char msg[300];
        snprintf(msg, sizeof(msg), "[+] Binary log active: %s", l1if_c_binlog_path(&eng->bin_log));
        l1if_c_nav_engine_ui_log(msg, eng);
    } else if (!eng->bin_log_enabled) {
        l1if_c_nav_engine_ui_log("[*] Binary log disabled at startup (use BINLOG ON to enable)", eng);
    }

    char revs[192];
    l1if_c_nav_engine_format_stack_revs(eng, revs, sizeof(revs));
    l1if_c_nav_engine_ui_log(revs, eng);

    if (udp_ok) l1if_c_nav_engine_ui_log("[+] UDP Broadcaster initialized (Nav:16368 | Accum:16369 | Obs:16370)", eng);
    else l1if_c_nav_engine_ui_log("[-] UDP Broadcaster failed to initialize", eng);
    if (c2_ok) l1if_c_nav_engine_ui_log("[+] Command Listener active on TCP/UDP port 16367", eng);

    l1if_c_nav_engine_run_startup(eng);
    hal_pps_init(&eng->pps_disc);
    l1if_c_search_mgr_set_rx_state(&eng->search_mgr, &eng->last_pvt, NULL);
    return true;
}

bool l1if_c_nav_engine_init_replay(l1if_c_nav_engine_t *eng, l1if_c_log_fn ui_log_cb,
                                   l1if_c_log_fn debug_log_cb, void *log_ctx) {
    if (!eng) return false;
    eng->replay_mode = true;
    l1if_c_eeprom_set_writes_enabled(false);
    eng->raw_ui_log_cb = ui_log_cb;
    eng->debug_log_cb = debug_log_cb;
    eng->log_ctx = log_ctx;

    memset(&eng->snap, 0, sizeof(eng->snap));
    memset(eng->ui_chans, 0, sizeof(eng->ui_chans));
    eng->start_mode = L1IF_START_COLD;
    eng->latest_gps_week = 0U;
    memset(&eng->last_pvt, 0, sizeof(eng->last_pvt));
    eng->target_epoch_mod200 = 0ULL;
    eng->pvt_fix_counter = 0ULL;
    eng->consecutive_pvt_rejections = 0;
    eng->last_status_sec = 0ULL;

    l1if_c_lpv_hysteresis_reset(&eng->lpv_hyst);
    l1if_c_pvt_reset_ekf();
    l1if_c_waas_store_reset();
    l1if_c_constellation_reset();
    l1if_c_obs_set_waas_mode(L1IF_WAAS_MODE_BETA0);
    l1if_c_search_mgr_set_waas_mode(&eng->search_mgr, L1IF_WAAS_MODE_BETA0);
    l1if_c_search_mgr_reset_pcs_cache(&eng->search_mgr);
    l1if_c_chan_mgr_soft_resync_all(&eng->chan_mgr);
    hal_pps_init(&eng->pps_disc);

    if (eng->bin_log_enabled && !l1if_c_binlog_is_open(&eng->bin_log)) {
        if (l1if_c_binlog_open_session(&eng->bin_log, eng->net_if.dev_tag, "nav_replay")) {
            char msg[300];
            snprintf(msg, sizeof(msg), "[+] Replay binary log active: %s", l1if_c_binlog_path(&eng->bin_log));
            l1if_c_nav_engine_ui_log(msg, eng);
        }
    } else if (!eng->bin_log_enabled) {
        l1if_c_binlog_close(&eng->bin_log);
    }
    return true;
}

void l1if_c_nav_engine_shutdown(l1if_c_nav_engine_t *eng) {
    if (!eng || !eng->initialized) return;
    l1if_c_binlog_destroy(&eng->bin_log);
    l1if_c_net_destroy(&eng->net_if);
    l1if_c_acq_hw_shutdown();
    if (eng->replay_mode) {
        l1if_c_eeprom_set_writes_enabled(true);
        eng->replay_mode = false;
    }
    if (eng->shm_block) {
        munmap(eng->shm_block, sizeof(l1if_shm_block_t));
        eng->shm_block = NULL; eng->ring_buffer = NULL; eng->cmd_queue = NULL;
    }
    if (eng->shm_fd >= 0) { close(eng->shm_fd); eng->shm_fd = -1; }
    if (eng->spc_fd >= 0) { hal_spc_close(eng->spc_fd); eng->spc_fd = -1; }
    l1if_c_chan_mgr_destroy(&eng->chan_mgr);
    l1if_c_search_mgr_destroy(&eng->search_mgr);
    pthread_mutex_destroy(&eng->dbg_mtx);
    eng->initialized = false;
}

bool l1if_c_nav_engine_step(l1if_c_nav_engine_t *eng) {
    if (!eng || !eng->ring_buffer) return false;
    bool tracked[256] = {false};
    for (int c = 0; c < NUM_CHANNELS; ++c) {
        if (eng->snap.channels[c].state != TRACKING_STATE_IDLE && eng->snap.channels[c].prn > 0U) {
            tracked[eng->snap.channels[c].prn] = true;
        }
    }
    l1if_c_search_mgr_set_rx_state(&eng->search_mgr, &eng->last_pvt, tracked);
    bool has_stable_fix = eng->last_pvt.valid && (eng->last_pvt.num_sats >= 5);
    l1if_c_search_mgr_update_paradigm(&eng->search_mgr, has_stable_fix,
                                      l1if_c_nav_engine_ui_log, l1if_c_nav_engine_dbg_log, eng);

    l1if_c_net_poll_c2(&eng->net_if, eng->spc_fd, on_c2_ch_ctrl, on_c2_ascii, l1if_c_nav_engine_ui_log, eng);

    bool got_data = false, trigger_5hz = false;
    uint64_t latched_epoch_ms = 0ULL;
    l1if_c_sat_obs_t pvt_obs[NUM_CHANNELS];
    size_t n_pvt_obs = 0U;

    while (spsc_pop_snap(eng->ring_buffer, &eng->snap)) {
        got_data = true;
        l1if_c_net_broadcast_raw_snapshot(&eng->net_if, &eng->snap, (uint16_t)sizeof(eng->snap),
                                          eng->snap.epoch_counter_ms);
        l1if_c_chan_mgr_process_1ms(&eng->chan_mgr, &eng->snap, l1if_c_nav_engine_dbg_log, eng);
        if ((eng->snap.epoch_counter_ms % 200ULL) == eng->target_epoch_mod200) {
            n_pvt_obs = l1if_c_chan_mgr_collect_pvt_obs(&eng->chan_mgr, &eng->snap, pvt_obs,
                                                        l1if_c_nav_engine_dbg_log, eng);
            latched_epoch_ms = eng->snap.epoch_counter_ms;
            trigger_5hz = true;
        }
    }
    if (!got_data) return false;

    int active_channels = 0, free_channel = -1;
    pthread_mutex_lock(&eng->search_mgr.cooldown_mtx);
    l1if_c_chan_mgr_update_ui(&eng->chan_mgr, &eng->snap,
                              eng->search_mgr.masked_prns, eng->search_mgr.prn_cooldown_ms,
                              l1if_c_mono_ms(), eng->cmd_queue, eng->ui_chans,
                              &active_channels, &free_channel, &eng->latest_gps_week,
                              l1if_c_nav_engine_ui_log, l1if_c_nav_engine_dbg_log, eng);
    pthread_mutex_unlock(&eng->search_mgr.cooldown_mtx);

    if (trigger_5hz) l1if_c_nav_engine_process_5hz_pvt(eng, pvt_obs, n_pvt_obs, latched_epoch_ms, active_channels);

    if (++eng->ui_bcast_div >= 10U) {
        eng->ui_bcast_div = 0U;
        l1if_ui_channels_t ui_pkt;
        memset(&ui_pkt, 0, sizeof(ui_pkt));
        ui_pkt.epoch_counter_ms = eng->snap.epoch_counter_ms;
        ui_pkt.gps_week = eng->latest_gps_week;
        ui_pkt.num_channels = NUM_CHANNELS;
        memcpy(ui_pkt.channels, eng->ui_chans, sizeof(ui_pkt.channels));
        l1if_c_net_broadcast_ui_channels(&eng->net_if, &ui_pkt, eng->snap.epoch_counter_ms);
    }

    l1if_c_nav_engine_publish_sensor_status(eng, active_channels);
    l1if_c_search_mgr_manage_handoffs(&eng->search_mgr, &eng->snap, active_channels, free_channel,
                                      eng->cmd_queue, l1if_c_nav_engine_ui_log, eng);
    return true;
}
