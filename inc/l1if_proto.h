#ifndef L1IF_PROTO_H
#define L1IF_PROTO_H

#include <stddef.h>
#include <stdint.h>
#include "l1ifutil.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =============================================================================
 * L1IFCape Unified Binary Wire & Disk Log ICD (Little-Endian, Packed)
 *
 * Transport Wrappers:
 *   UDP  : [RFE_Header_t (35 B) | Payload]
 *   .bin : [RFE_Header_t (35 B) | Payload | CRC-32Q (4 B)]
 * ============================================================================= */

/* Network Port Map */
#define L1IF_PORT_C2_CMD        16367U /* Command Port: Inbound C2 / Binary Control */
#define L1IF_PORT_PVT_NI        16368U /* Nav Port: 5 Hz PVT_JSON (0x11), NAV_PVT_BIN (0x12), 1 Hz SENSOR_STATUS (0x13), RTK_PVT (0x19) */
#define L1IF_PORT_RAW_SNAP      16369U /* Accumulators Port: 1 kHz TRK_SNAP (0x10) on-demand */
#define L1IF_PORT_MI_OBS        16370U /* Obs/Maint Port: SYNC_OBS (0x14), UI_CHANNELS (0x15), RAW_NAV_FRAME (0x16), SKY_MAP (0x17), DEBUG_MSG (0x18) */
#define L1IF_PORT_RTK_TCP       16371U /* RTK TCP Stream Port: Framed 0x19 RTK_PVT + CRC-32Q */

/* Packet Type IDs (guarded against existing l1ifutil.h definitions) */
#ifndef PKT_TYPE_TRK_SNAP
#define PKT_TYPE_TRK_SNAP       0x10U
#endif
#ifndef PKT_TYPE_PVT_JSON
#define PKT_TYPE_PVT_JSON       0x11U
#endif
#define PKT_TYPE_NAV_PVT_BIN    0x12U
#define PKT_TYPE_SENSOR_STATUS  0x13U
#define PKT_TYPE_SYNC_OBS       0x14U
#define PKT_TYPE_UI_CHANNELS    0x15U
#define PKT_TYPE_RAW_NAV_FRAME  0x16U
#define PKT_TYPE_SKY_MAP        0x17U
#define PKT_TYPE_DEBUG_MSG      0x18U
#define PKT_TYPE_RTK_PVT        0x19U

#ifndef PKT_TYPE_CMD_CH_CTRL
#define PKT_TYPE_CMD_CH_CTRL    0x20U
#endif
#ifndef PKT_TYPE_CMD_NCO_UPD
#define PKT_TYPE_CMD_NCO_UPD    0x21U
#endif
#ifndef PKT_TYPE_CMD_ASCII
#define PKT_TYPE_CMD_ASCII      0x22U
#endif
#define PKT_TYPE_REQ_QUERY      0x23U

/* NAV_PVT_BIN (0x12) Discrete Navigation States */
#define L1IF_NAV_STATE_NO_FIX   0U
#define L1IF_NAV_STATE_DR       1U
#define L1IF_NAV_STATE_2D       2U
#define L1IF_NAV_STATE_3D_NOINT 3U
#define L1IF_NAV_STATE_RAIM     4U
#define L1IF_NAV_STATE_SBAS     5U
#define L1IF_NAV_STATE_SVERROR  6U

/* NAV_PVT_BIN (0x12) 16-bit Validity Bitmask */
#define L1IF_PVT_VALID_TOF      (1U << 0)
#define L1IF_PVT_VALID_LLA      (1U << 1)
#define L1IF_PVT_VALID_ALT      (1U << 2)
#define L1IF_PVT_VALID_HVEL     (1U << 3)
#define L1IF_PVT_VALID_VVEL     (1U << 4)
#define L1IF_PVT_VALID_UTC      (1U << 5)
#define L1IF_PVT_VALID_HPL_FD   (1U << 6)
#define L1IF_PVT_VALID_HPL_SBAS (1U << 7)
#define L1IF_PVT_VALID_VPL_SBAS (1U << 8)

/* SENSOR_STATUS (0x13) Fault Bitmask */
#define L1IF_FAULT_NO_WAAS      (1U << 0)
#define L1IF_FAULT_LOW_SVS      (1U << 1)
#define L1IF_FAULT_LOSS_POS     (1U << 2)
#define L1IF_FAULT_OSC_DRIFT    (1U << 3)
#define L1IF_FAULT_RTC_I2C      (1U << 4)
#define L1IF_FAULT_ALM_INCOMP   (1U << 5)

/* SYNC_OBS (0x14) Per-SV Flags */
#define L1IF_OBS_FLAG_ADR_VALID (1U << 0)
#define L1IF_OBS_FLAG_CYC_SLIP  (1U << 1)
#define L1IF_OBS_FLAG_HALF_CYC  (1U << 2)
#define L1IF_OBS_FLAG_IS_SBAS   (1U << 3)
#define L1IF_OBS_FLAG_USED_IN_PVT (1U << 4)

/* SKY_MAP (0x17) Per-SV Flags */
#define L1IF_SKY_FLAG_HAS_ALM   (1U << 0)
#define L1IF_SKY_FLAG_HAS_EPH   (1U << 1)
#define L1IF_SKY_FLAG_IS_SBAS   (1U << 2)
#define L1IF_SKY_FLAG_TRACKED   (1U << 3)
#define L1IF_SKY_FLAG_HAS_PCS   (1U << 4)

/* RTK_PVT (0x19) Discrete RTK States */
#define L1IF_RTK_STATE_NONE     0U
#define L1IF_RTK_STATE_FLOAT    1U
#define L1IF_RTK_STATE_FIXED    2U

/* DEBUG_MSG (0x18) Severity Levels */
#define L1IF_DBG_LEVEL_INFO     0U
#define L1IF_DBG_LEVEL_WARN     1U
#define L1IF_DBG_LEVEL_ERROR    2U
#define L1IF_DBG_LEVEL_EVENT    3U

#define L1IF_PROTO_MAX_CH       8U
#define L1IF_RAW_NAV_MAX_BYTES  40U
#define L1IF_SKY_MAX_SVS        36U
#define L1IF_DBG_MAX_TEXT       160U

#pragma pack(push, 1)

/* 0x12: NAV_PVT_BIN (5 Hz Navigation & Integrity Solution) */
typedef struct {
    uint8_t  nav_state;
    uint8_t  phase_of_flight;
    uint16_t valid_mask;
    uint32_t gps_week;
    double   rx_tow_sec;
    double   x_ecef;
    double   y_ecef;
    double   z_ecef;
    double   lat_deg;
    double   lon_deg;
    double   alt_m;
    float    v_east_mps;
    float    v_north_mps;
    float    v_up_mps;
    float    speed_mps;
    float    heading_deg;
    double   clock_bias_m;
    float    clock_drift_ppb;
    float    hdop;
    float    vdop;
    float    pdop;
    float    wsse;
    float    hpl_m;
    float    vpl_m;
    uint8_t  num_sats;
    uint8_t  num_waas;
    uint8_t  reserved[2];
} l1if_nav_pvt_bin_t;

/* 0x13: SENSOR_STATUS (1-5 Hz Health, Faults & Provenance) */
typedef struct {
    uint64_t epoch_counter_ms;
    uint32_t fault_mask;
    uint8_t  start_mode;
    uint8_t  search_paradigm;
    uint8_t  is_scanning;
    uint8_t  search_ms;
    uint8_t  active_channels;
    uint8_t  almanac_count;
    uint8_t  pps_jammed;
    uint8_t  waas_mode;      /* 0=OFF, 1=BETA0, 2=BETA1, 3=BETA2, 4=BETA3 */
    uint32_t rtcm_frames_ok;
    uint16_t last_rtcm_type;
    uint8_t  waas_applied;   /* GPS SVs receiving WAAS differential corrections */
    uint8_t  pad;
    char     sw_git_ci[12];
    char     drv_git_ci[12];
    char     gw_git_ci[16];
} l1if_sensor_status_t;

/* 0x14: SYNC_OBS (1-5 Hz Synchronized Pseudorange & Unwrapped L1 Carrier Phase) */
typedef struct {
    uint8_t  prn;
    uint8_t  flags;
    uint16_t reserved;
    float    el_deg;
    float    az_deg;
    float    cn0_dbhz;
    uint32_t lock_time_ms;
    double   pseudorange_m;
    double   carrier_phase_cycles;
    float    doppler_hz;
} l1if_sync_obs_sv_t;

typedef struct {
    uint32_t           gps_week;
    double             rx_tow_sec;
    double             clock_bias_m;
    uint8_t            num_svs;
    uint8_t            reserved[3];
    l1if_sync_obs_sv_t svs[L1IF_PROTO_MAX_CH];
} l1if_sync_obs_t;

/* 0x15: UI_CHANNELS (5-10 Hz Remote rxsh Channel Dashboard) */
typedef struct {
    uint8_t  ch_idx;
    uint8_t  prn;
    uint8_t  eph_locked;
    uint8_t  bit_synced;
    char     state_str[8];
    char     sf_str[4];
    float    cn0;
    float    pli;
    float    doppler;
    double   code_phase;
    int32_t  i_prompt;
    int32_t  q_prompt;
    float    smooth_mag;
    float    smooth_angle_deg;
    uint16_t parity_pass;
    uint16_t parity_fail;
} l1if_ui_chan_t;

typedef struct {
    uint64_t       epoch_counter_ms;
    uint32_t       gps_week;
    uint8_t        num_channels;
    uint8_t        reserved[3];
    l1if_ui_chan_t channels[L1IF_PROTO_MAX_CH];
} l1if_ui_channels_t;

/* 0x16: RAW_NAV_FRAME (Event-Driven GPS Subframe / WAAS Frame) */
typedef struct {
    uint8_t  prn;
    uint8_t  frame_len;
    uint16_t reserved;
    double   rx_tow_sec;
    uint8_t  data[L1IF_RAW_NAV_MAX_BYTES];
} l1if_raw_nav_frame_t;

/* 0x17: SKY_MAP (On-Demand Obs/Maint Response, sorted descending by el_deg) */
typedef struct {
    uint8_t  prn;
    uint8_t  flags;
    uint8_t  pcs_scope, reserved; /* Valid when HAS_PCS set: 0=S0, 1=S1, 2=S2 */
    float    el_deg;
    float    az_deg;
    float    pcs_doppler_hz, pcs_snr; /* Cached untracked PCS Doppler (Hz) & linear SNR */
} l1if_sky_sv_t;

typedef struct {
    uint32_t      gps_week;
    double        rx_tow_sec;
    uint8_t       num_svs;
    uint8_t       reserved[3];
    l1if_sky_sv_t svs[L1IF_SKY_MAX_SVS];
} l1if_sky_map_t;

/* 0x18: DEBUG_MSG (Framed Event/Debug Text) */
typedef struct {
    uint8_t  level;
    uint8_t  subsys;
    uint16_t text_len;
    char     text[L1IF_DBG_MAX_TEXT];
} l1if_debug_msg_t;

/* 0x19: RTK_PVT (1 Hz Isolated Phase 4 RTK Sidecar Solution) */
typedef struct {
    uint8_t  rtk_state, num_common_sv, ref_prn, reserved; /* 0=NONE, 1=FLOAT, 2=FIXED */
    uint16_t base_stid, base_age_ms;                      /* RTCM station ID, |rover-base| ms */
    double   tow_sec;        /* GPS Time-of-Week (s) */
    double   lat_deg;        /* WGS-84 latitude (deg) */
    double   lon_deg;        /* WGS-84 longitude (deg) */
    double   alt_m;          /* WGS-84 ellipsoidal height (m) */
    float    enu_e_m;        /* Baseline East vs base ARP (m) */
    float    enu_n_m;        /* Baseline North vs base ARP (m) */
    float    enu_u_m;        /* Baseline Up vs base ARP (m) */
    float    ratio;          /* LAMBDA ratio d2 / d1 */
    float    sigma_3d_m;     /* Fixed or float 3D sigma (m) */
} l1if_rtk_pvt_t;

/* 0x23: REQ_QUERY (Inbound Binary Query Request) */
typedef struct {
    uint8_t  req_pkt_type;
    uint8_t  sub_id;
    uint16_t flags;
} l1if_req_query_t;

#pragma pack(pop)

#ifdef __cplusplus
static_assert(sizeof(l1if_rtk_pvt_t) == 60U, "l1if_rtk_pvt_t wire size must be 60 B");
#else
_Static_assert(sizeof(l1if_rtk_pvt_t) == 60U, "l1if_rtk_pvt_t wire size must be 60 B");
#endif

/* CRC-32Q (Polynomial 0x814141AB, MSB-first, init 0x00000000) */
static inline uint32_t l1if_crc32q(const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0U;
    for (size_t i = 0; i < len; ++i) {
        crc ^= ((uint32_t)p[i]) << 24;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x80000000U) ? ((crc << 1) ^ 0x814141ABU) : (crc << 1);
        }
    }
    return crc;
}

#ifdef __cplusplus
}
#endif

#endif /* L1IF_PROTO_H */
