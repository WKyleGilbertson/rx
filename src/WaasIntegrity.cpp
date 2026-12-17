#include "WaasIntegrity.hpp"
#include <cstring>

namespace {

WaasDegradationParams from_c_deg(const l1if_c_waas_deg_t& c) {
    WaasDegradationParams d{};
    d.valid        = c.valid;
    d.b_rrc        = c.b_rrc;
    d.c_ltc_lsb    = c.c_ltc_lsb;
    d.c_ltc_v1     = c.c_ltc_v1;
    d.i_ltc_v1     = c.i_ltc_v1;
    d.c_ltc_v0     = c.c_ltc_v0;
    d.tau_ltc      = c.tau_ltc;
    d.c_geo_lsb    = c.c_geo_lsb;
    d.c_geo_v      = c.c_geo_v;
    d.i_geo        = c.i_geo;
    d.c_er         = c.c_er;
    d.c_iono_step  = c.c_iono_step;
    d.i_iono       = c.i_iono;
    d.c_iono_ramp  = c.c_iono_ramp;
    d.rss_udre     = c.rss_udre;
    d.rss_iono     = c.rss_iono;
    d.c_covariance = c.c_covariance;
    d.t_rec        = c.t_rec;
    return d;
}

WaasCovMatrix from_c_cov(const l1if_c_waas_cov_t& c) {
    WaasCovMatrix out{};
    out.valid     = c.valid;
    out.iodp      = c.iodp;
    out.scale_exp = c.scale_exp;
    std::memcpy(out.e, c.e, sizeof(out.e));
    out.t_rec     = c.t_rec;
    return out;
}

l1if_c_waas_cov_t to_c_cov(const WaasCovMatrix& in) {
    l1if_c_waas_cov_t out{};
    out.valid     = in.valid;
    out.iodp      = in.iodp;
    out.scale_exp = in.scale_exp;
    std::memcpy(out.e, in.e, sizeof(out.e));
    out.t_rec     = in.t_rec;
    return out;
}

l1if_c_waas_region_t to_c_reg(const WaasServiceRegion& r) {
    l1if_c_waas_region_t out{};
    out.lat1_deg = r.lat1_deg;
    out.lon1_deg = r.lon1_deg;
    out.lat2_deg = r.lat2_deg;
    out.lon2_deg = r.lon2_deg;
    out.shape    = r.shape;
    return out;
}

l1if_c_waas_service_msg_t to_c_smsg(const WaasServiceMsg& m) {
    l1if_c_waas_service_msg_t out{};
    out.valid              = m.valid;
    out.iods               = m.iods;
    out.num_msgs           = m.num_msgs;
    out.msg_num            = m.msg_num;
    out.num_regions        = m.num_regions;
    out.priority_code      = m.priority_code;
    out.delta_udre_in_idx  = m.delta_udre_in_idx;
    out.delta_udre_out_idx = m.delta_udre_out_idx;
    for (int k = 0; k < 5; ++k) out.regions[k] = to_c_reg(m.regions[k]);
    out.t_rec = m.t_rec;
    return out;
}

} // namespace

double WaasIntegrity::wrap_week(double dt) { return l1if_c_waas_wrap_week(dt); }

uint32_t WaasIntegrity::get_bits(const uint8_t* bits, uint8_t inv, int start, int len) {
    return l1if_c_waas_bits(bits, inv, start, len);
}

int32_t WaasIntegrity::get_signed(const uint8_t* bits, uint8_t inv, int start, int len) {
    return l1if_c_waas_sbits(bits, inv, start, len);
}

double WaasIntegrity::udrei_to_var_m2(uint8_t udrei) { return l1if_c_waas_udrei_to_var_m2(udrei); }
double WaasIntegrity::ai_to_accel_mps2(uint8_t ai) { return l1if_c_waas_ai_to_accel_mps2(ai); }
double WaasIntegrity::fast_corr_timeout_s(uint8_t ai, uint8_t iodf, bool has_mt7, bool pa_mode) {
    return l1if_c_waas_fast_corr_timeout_s(ai, iodf, has_mt7, pa_mode);
}
double WaasIntegrity::mt27_delta_udre_scale(uint8_t idx) { return l1if_c_waas_mt27_delta_udre_scale(idx); }
double WaasIntegrity::givei_to_var_m2(uint8_t givei) { return l1if_c_waas_givei_to_var_m2(givei); }

WaasDegradationParams WaasIntegrity::decode_mt10(const uint8_t* bits250, uint8_t inv, double rx_tow_sec) {
    l1if_c_waas_deg_t c{};
    l1if_c_waas_decode_mt10(bits250, inv, rx_tow_sec, &c);
    return from_c_deg(c);
}

WaasIonoBandMask WaasIntegrity::decode_mt18(const uint8_t* bits250, uint8_t inv, double rx_tow_sec) {
    l1if_c_waas_iono_mask_t c{};
    l1if_c_waas_decode_mt18(bits250, inv, rx_tow_sec, &c);
    WaasIonoBandMask out{};
    out.valid = c.valid; out.num_bands = c.num_bands; out.band = c.band; out.iodi = c.iodi; out.t_rec = c.t_rec;
    std::memcpy(out.mask.data(), c.mask, sizeof(c.mask));
    return out;
}

WaasIonoBlock WaasIntegrity::decode_mt26(const uint8_t* bits250, uint8_t inv, double rx_tow_sec) {
    l1if_c_waas_iono_block_t c{};
    l1if_c_waas_decode_mt26(bits250, inv, rx_tow_sec, &c);
    WaasIonoBlock out{};
    out.valid = c.valid; out.band = c.band; out.block = c.block; out.iodi = c.iodi; out.t_rec = c.t_rec;
    std::memcpy(out.delay_m.data(), c.delay_m, sizeof(c.delay_m));
    std::memcpy(out.givei.data(), c.givei, sizeof(c.givei));
    return out;
}

WaasServiceMsg WaasIntegrity::decode_mt27(const uint8_t* bits250, uint8_t inv, double rx_tow_sec) {
    l1if_c_waas_service_msg_t c{};
    l1if_c_waas_decode_mt27(bits250, inv, rx_tow_sec, &c);
    WaasServiceMsg out{};
    out.valid = c.valid; out.iods = c.iods; out.num_msgs = c.num_msgs; out.msg_num = c.msg_num;
    out.num_regions = c.num_regions; out.priority_code = c.priority_code;
    out.delta_udre_in_idx = c.delta_udre_in_idx; out.delta_udre_out_idx = c.delta_udre_out_idx;
    for (int k = 0; k < 5; ++k) {
        out.regions[k].lat1_deg = c.regions[k].lat1_deg;
        out.regions[k].lon1_deg = c.regions[k].lon1_deg;
        out.regions[k].lat2_deg = c.regions[k].lat2_deg;
        out.regions[k].lon2_deg = c.regions[k].lon2_deg;
        out.regions[k].shape    = c.regions[k].shape;
    }
    out.t_rec = c.t_rec;
    return out;
}

int WaasIntegrity::decode_mt28_block(const uint8_t* bits250, uint8_t inv,
                                     int block_idx, double rx_tow_sec, WaasCovMatrix& out_cov) {
    l1if_c_waas_cov_t c{};
    int slot = l1if_c_waas_decode_mt28_block(bits250, inv, block_idx, rx_tow_sec, &c);
    if (slot > 0) out_cov = from_c_cov(c);
    return slot;
}

double WaasIntegrity::compute_mt28_delta_udre(const WaasCovMatrix& cov,
                                              double los_x, double los_y, double los_z, double c_cov) {
    l1if_c_waas_cov_t c = to_c_cov(cov);
    return l1if_c_waas_compute_mt28_delta_udre(&c, los_x, los_y, los_z, c_cov);
}

bool WaasIntegrity::point_in_region(const WaasServiceRegion& reg, double lat_deg, double lon_deg) {
    l1if_c_waas_region_t c = to_c_reg(reg);
    return l1if_c_waas_point_in_region(&c, lat_deg, lon_deg);
}

double WaasIntegrity::resolve_mt27_delta_udre(const std::vector<WaasServiceMsg>& msgs,
                                              double lat_deg, double lon_deg,
                                              double rx_tow_sec, bool& has_active) {
    std::vector<l1if_c_waas_service_msg_t> c_msgs;
    c_msgs.reserve(msgs.size());
    for (const auto& m : msgs) c_msgs.push_back(to_c_smsg(m));
    return l1if_c_waas_resolve_mt27_delta_udre(
        c_msgs.empty() ? nullptr : c_msgs.data(), c_msgs.size(),
        lat_deg, lon_deg, rx_tow_sec, &has_active);
}

bool WaasIntegrity::ingest_integrity_msg(WaasGeoState& geo, uint8_t msg_type,
                                         const uint8_t* bits250, uint8_t inv, double rx_tow_sec) {
    return l1if_c_waas_ingest_integrity_msg(&geo.c, msg_type, bits250, inv, rx_tow_sec);
}
