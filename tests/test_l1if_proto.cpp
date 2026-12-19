#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "l1if_proto.h"

int main() {
    // 1. Verify packed header & payload sizes are deterministic and fit single UDP MTU (<1472 B)
    static_assert(L1IF_PORT_RTK_TCP == 16371U, "L1IF_PORT_RTK_TCP port mismatch");
    static_assert(sizeof(l1if_rtk_pvt_t) == 60U, "l1if_rtk_pvt_t size mismatch");
    static_assert(sizeof(l1if_sky_sv_t) == 20U, "l1if_sky_sv_t size mismatch");
    static_assert(sizeof(l1if_sky_map_t) == 736U, "l1if_sky_map_t size mismatch");
    assert(sizeof(RFE_Header_t) == 35);
    assert(sizeof(RFE_Header_t) + sizeof(l1if_nav_pvt_bin_t) < 1472);
    assert(sizeof(RFE_Header_t) + sizeof(l1if_sensor_status_t) < 1472);
    assert(sizeof(RFE_Header_t) + sizeof(l1if_sync_obs_t) < 1472);
    assert(sizeof(RFE_Header_t) + sizeof(l1if_ui_channels_t) < 1472);
    assert(sizeof(RFE_Header_t) + sizeof(l1if_raw_nav_frame_t) < 1472);
    assert(sizeof(RFE_Header_t) + sizeof(l1if_sky_map_t) < 1472);
    assert(sizeof(RFE_Header_t) + sizeof(l1if_debug_msg_t) < 1472);
    assert(sizeof(RFE_Header_t) + sizeof(l1if_rtk_pvt_t) < 1472);
    assert(sizeof(RFE_Header_t) + sizeof(l1if_req_query_t) < 1472);

    // 2. Verify CRC-32Q standard check vector ("123456789" -> 0x3010BF7F)
    const char* check_str = "123456789";
    uint32_t crc = l1if_crc32q(check_str, 9);
    assert(crc == 0x3010BF7FU);

    // 3. Verify bit-flip detection on a framed NAV_PVT_BIN record
    struct {
        RFE_Header_t hdr;
        l1if_nav_pvt_bin_t pvt;
    } __attribute__((packed)) rec;
    std::memset(&rec, 0, sizeof(rec));
    rec.hdr.pkt_type    = PKT_TYPE_NAV_PVT_BIN;
    rec.hdr.fs_rate     = (uint32_t)L1IF_TCXO_HZ;
    rec.hdr.payload_len = (uint16_t)sizeof(l1if_nav_pvt_bin_t);
    rec.pvt.nav_state   = L1IF_NAV_STATE_SBAS;
    rec.pvt.gps_week    = 2447;
    rec.pvt.rx_tow_sec  = 345600.200;

    uint32_t crc_ok = l1if_crc32q(&rec, sizeof(rec));
    rec.pvt.gps_week ^= 1U;
    uint32_t crc_bad = l1if_crc32q(&rec, sizeof(rec));
    assert(crc_ok != crc_bad);

    // 4. Verify framed 0x19 RTK_PVT CRC-32Q integrity
    struct {
        RFE_Header_t hdr;
        l1if_rtk_pvt_t rtk;
    } __attribute__((packed)) rtk_rec;
    std::memset(&rtk_rec, 0, sizeof(rtk_rec));
    rtk_rec.hdr.pkt_type      = PKT_TYPE_RTK_PVT;
    rtk_rec.hdr.payload_len   = (uint16_t)sizeof(l1if_rtk_pvt_t);
    rtk_rec.rtk.rtk_state     = L1IF_RTK_STATE_FIXED;
    rtk_rec.rtk.num_common_sv = 7U;
    rtk_rec.rtk.ref_prn       = 1U;
    rtk_rec.rtk.ratio         = 12.5f;
    uint32_t rtk_crc_ok = l1if_crc32q(&rtk_rec, sizeof(rtk_rec));
    rtk_rec.rtk.rtk_state ^= 1U;
    assert(rtk_crc_ok != l1if_crc32q(&rtk_rec, sizeof(rtk_rec)));

    // 5. Verify framed 0x17 SKY_MAP PCS fields and CRC-32Q integrity
    struct {
        RFE_Header_t hdr;
        l1if_sky_map_t sky;
    } __attribute__((packed)) sky_rec;
    std::memset(&sky_rec, 0, sizeof(sky_rec));
    sky_rec.hdr.pkt_type           = PKT_TYPE_SKY_MAP;
    sky_rec.hdr.payload_len        = (uint16_t)sizeof(l1if_sky_map_t);
    sky_rec.sky.gps_week           = 2447U;
    sky_rec.sky.rx_tow_sec         = 345600.0;
    sky_rec.sky.num_svs            = 1U;
    sky_rec.sky.svs[0].prn         = 14U;
    sky_rec.sky.svs[0].flags       = (uint8_t)(L1IF_SKY_FLAG_HAS_ALM | L1IF_SKY_FLAG_HAS_PCS);
    sky_rec.sky.svs[0].pcs_scope   = 1U;
    sky_rec.sky.svs[0].el_deg      = 42.5f;
    sky_rec.sky.svs[0].az_deg      = 190.0f;
    sky_rec.sky.svs[0].pcs_doppler_hz = -1425.0f;
    sky_rec.sky.svs[0].pcs_snr     = 11.4f;
    uint32_t sky_crc_ok = l1if_crc32q(&sky_rec, sizeof(sky_rec));
    sky_rec.sky.svs[0].pcs_scope ^= 1U;
    assert(sky_crc_ok != l1if_crc32q(&sky_rec, sizeof(sky_rec)));

    std::printf("[PASS] test_l1if_proto (hdr=%zu, pvt=%zu, status=%zu, obs=%zu, ui=%zu, raw=%zu, sky=%zu, rtk=%zu)\n",
                sizeof(RFE_Header_t), sizeof(l1if_nav_pvt_bin_t), sizeof(l1if_sensor_status_t),
                sizeof(l1if_sync_obs_t), sizeof(l1if_ui_channels_t), sizeof(l1if_raw_nav_frame_t),
                sizeof(l1if_sky_map_t), sizeof(l1if_rtk_pvt_t));
    return 0;
}
