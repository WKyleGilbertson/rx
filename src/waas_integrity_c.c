#include "waas_integrity_c.h"
#include <math.h>
#include <string.h>

static double cross2d(double px, double py, double ax, double ay, double bx, double by) {
    return (px - bx) * (ay - by) - (ax - bx) * (py - by);
}

void l1if_c_waas_geo_state_init(l1if_c_waas_geo_state_t *geo) {
    if (!geo) return;
    memset(geo, 0, sizeof(*geo));
    geo->mt0_tow = -1e9;
    geo->mt7_tow = -1e9;
    for (int s = 0; s < 52; ++s) {
        geo->fast[s].udrei = 15U;
    }
}

double l1if_c_waas_wrap_week(double dt) {
    if (dt >  302400.0) dt -= 604800.0;
    if (dt < -302400.0) dt += 604800.0;
    return dt;
}

double l1if_c_waas_wrap_day(double dt) {
    if (dt >  43200.0) dt -= 86400.0;
    if (dt < -43200.0) dt += 86400.0;
    return dt;
}

uint32_t l1if_c_waas_bits(const uint8_t *bits, uint8_t inv, int start, int len) {
    uint32_t val = 0U;
    for (int i = 0; i < len; ++i) val = (val << 1) | ((bits[start + i] ^ inv) & 1U);
    return val;
}

int32_t l1if_c_waas_sbits(const uint8_t *bits, uint8_t inv, int start, int len) {
    uint32_t u = l1if_c_waas_bits(bits, inv, start, len);
    if (len > 0 && len < 32 && (u & (1U << (len - 1)))) u |= (~0U << len);
    return (int32_t)u;
}

double l1if_c_waas_udrei_to_var_m2(uint8_t udrei) {
    static const double k_tbl[14] = {
        0.0520, 0.0924, 0.1444, 0.2830, 0.4678, 0.8315, 1.2992,
        1.8709, 2.5465, 3.3260, 5.1968, 20.7870, 230.9661, 2078.695
    };
    return (udrei < 14U) ? k_tbl[udrei] : 9999.0;
}

double l1if_c_waas_ai_to_accel_mps2(uint8_t ai) {
    static const double k_tbl[16] = {
        0.00000, 0.00005, 0.00009, 0.00012, 0.00015, 0.00020, 0.00030, 0.00045,
        0.00060, 0.00090, 0.00150, 0.00210, 0.00270, 0.00330, 0.00460, 0.00580
    };
    return k_tbl[(ai < 16U) ? ai : 15U];
}

double l1if_c_waas_fast_corr_timeout_s(uint8_t ai, uint8_t iodf, bool has_mt7, bool pa_mode) {
    static const double k_pa[16] = {
        120.0, 120.0, 102.0,  90.0, 90.0, 78.0, 66.0, 54.0,
         42.0,  30.0,  30.0,  18.0, 18.0, 18.0, 12.0, 12.0
    };
    static const double k_npa[16] = {
        180.0, 180.0, 153.0, 135.0, 135.0, 117.0, 99.0, 81.0,
         63.0,  45.0,  45.0,  27.0,  27.0,  27.0, 18.0, 18.0
    };
    if (!has_mt7 || iodf == 3U) return pa_mode ? 12.0 : 18.0;
    uint8_t idx = (ai < 16U) ? ai : 15U;
    return pa_mode ? k_pa[idx] : k_npa[idx];
}

double l1if_c_waas_mt27_delta_udre_scale(uint8_t idx) {
    static const double k_tbl[16] = {
        1.0, 1.1, 1.25, 1.5, 2.0, 3.0, 4.0, 5.0,
        6.0, 8.0, 10.0, 20.0, 30.0, 40.0, 50.0, 100.0
    };
    return k_tbl[(idx < 16U) ? idx : 15U];
}

double l1if_c_waas_givei_to_var_m2(uint8_t givei) {
    static const double k_tbl[15] = {
        0.0084, 0.0333, 0.0749, 0.1331, 0.2079, 0.2994, 0.4075, 0.5322,
        0.6735, 0.8315, 1.1974, 1.8709, 3.3260, 20.7870, 187.0826
    };
    return (givei < 15U) ? k_tbl[givei] : 9999.0;
}

void l1if_c_waas_decode_mt10(const uint8_t *bits250, uint8_t inv, double rx_tow_sec, l1if_c_waas_deg_t *out) {
    if (!bits250 || !out) return;
    memset(out, 0, sizeof(*out));
    out->b_rrc        = (double)l1if_c_waas_bits(bits250, inv, 14, 10) * 0.002;
    out->c_ltc_lsb    = (double)l1if_c_waas_bits(bits250, inv, 24, 10) * 0.002;
    out->c_ltc_v1     = (double)l1if_c_waas_bits(bits250, inv, 34, 10) * 0.00005;
    out->i_ltc_v1     = (double)l1if_c_waas_bits(bits250, inv, 44, 9);
    out->c_ltc_v0     = (double)l1if_c_waas_bits(bits250, inv, 53, 10) * 0.002;
    out->tau_ltc      = (double)l1if_c_waas_bits(bits250, inv, 63, 9);
    out->c_geo_lsb    = (double)l1if_c_waas_bits(bits250, inv, 72, 10) * 0.0005;
    out->c_geo_v      = (double)l1if_c_waas_bits(bits250, inv, 82, 10) * 0.00005;
    out->i_geo        = (double)l1if_c_waas_bits(bits250, inv, 92, 9);
    out->c_er         = (double)l1if_c_waas_bits(bits250, inv, 101, 6) * 0.5;
    out->c_iono_step  = (double)l1if_c_waas_bits(bits250, inv, 107, 10) * 0.001;
    out->i_iono       = (double)l1if_c_waas_bits(bits250, inv, 117, 9);
    out->c_iono_ramp  = (double)l1if_c_waas_bits(bits250, inv, 126, 10) * 0.000005;
    out->rss_udre     = (l1if_c_waas_bits(bits250, inv, 136, 1) != 0U);
    out->rss_iono     = (l1if_c_waas_bits(bits250, inv, 137, 1) != 0U);
    out->c_covariance = (double)l1if_c_waas_bits(bits250, inv, 138, 10) * 0.1;
    out->t_rec        = rx_tow_sec;
    out->valid        = true;
}

void l1if_c_waas_decode_mt18(const uint8_t *bits250, uint8_t inv, double rx_tow_sec, l1if_c_waas_iono_mask_t *out) {
    if (!bits250 || !out) return;
    memset(out, 0, sizeof(*out));
    out->num_bands = (uint8_t)l1if_c_waas_bits(bits250, inv, 14, 4);
    out->band      = (uint8_t)l1if_c_waas_bits(bits250, inv, 18, 4);
    out->iodi      = (uint8_t)l1if_c_waas_bits(bits250, inv, 22, 2);
    for (int i = 0; i < 201; ++i) out->mask[i] = (uint8_t)((bits250[24 + i] ^ inv) & 1U);
    out->t_rec = rx_tow_sec;
    out->valid = (out->band <= 10U);
}

void l1if_c_waas_decode_mt26(const uint8_t *bits250, uint8_t inv, double rx_tow_sec, l1if_c_waas_iono_block_t *out) {
    if (!bits250 || !out) return;
    memset(out, 0, sizeof(*out));
    out->band  = (uint8_t)l1if_c_waas_bits(bits250, inv, 14, 4);
    out->block = (uint8_t)l1if_c_waas_bits(bits250, inv, 18, 4);
    for (int k = 0; k < 15; ++k) {
        int b = 22 + k * 13;
        uint32_t d_raw = l1if_c_waas_bits(bits250, inv, b, 9);
        uint8_t g = (uint8_t)l1if_c_waas_bits(bits250, inv, b + 9, 4);
        out->delay_m[k] = (d_raw == 511U) ? -1.0 : ((double)d_raw * 0.125);
        out->givei[k]   = (d_raw == 511U) ? 15U : g;
    }
    out->iodi  = (uint8_t)l1if_c_waas_bits(bits250, inv, 217, 2);
    out->t_rec = rx_tow_sec;
    out->valid = true;
}

void l1if_c_waas_decode_mt27(const uint8_t *bits250, uint8_t inv, double rx_tow_sec, l1if_c_waas_service_msg_t *out) {
    if (!bits250 || !out) return;
    memset(out, 0, sizeof(*out));
    out->iods               = (uint8_t)l1if_c_waas_bits(bits250, inv, 14, 3);
    out->num_msgs           = (uint8_t)(l1if_c_waas_bits(bits250, inv, 17, 3) + 1U);
    out->msg_num            = (uint8_t)(l1if_c_waas_bits(bits250, inv, 20, 3) + 1U);
    uint8_t nr              = (uint8_t)l1if_c_waas_bits(bits250, inv, 23, 3);
    out->num_regions        = (nr > 5U) ? 5U : nr;
    out->priority_code      = (uint8_t)l1if_c_waas_bits(bits250, inv, 26, 2);
    out->delta_udre_in_idx  = (uint8_t)l1if_c_waas_bits(bits250, inv, 28, 4);
    out->delta_udre_out_idx = (uint8_t)l1if_c_waas_bits(bits250, inv, 32, 4);
    for (uint8_t k = 0; k < out->num_regions; ++k) {
        int b = 36 + (int)k * 35;
        out->regions[k].lat1_deg = (int16_t)l1if_c_waas_sbits(bits250, inv, b + 0, 8);
        out->regions[k].lon1_deg = (int16_t)l1if_c_waas_sbits(bits250, inv, b + 8, 9);
        out->regions[k].lat2_deg = (int16_t)l1if_c_waas_sbits(bits250, inv, b + 17, 8);
        out->regions[k].lon2_deg = (int16_t)l1if_c_waas_sbits(bits250, inv, b + 25, 9);
        out->regions[k].shape    = (uint8_t)l1if_c_waas_bits(bits250, inv, b + 34, 1);
    }
    out->t_rec = rx_tow_sec;
    out->valid = true;
}

int l1if_c_waas_decode_mt28_block(const uint8_t *bits250, uint8_t inv, int block_idx, double rx_tow_sec, l1if_c_waas_cov_t *out) {
    if (!bits250 || !out || block_idx < 0 || block_idx > 1) return 0;
    uint8_t iodp = (uint8_t)l1if_c_waas_bits(bits250, inv, 14, 2);
    int b = 16 + block_idx * 105;
    int slot = (int)l1if_c_waas_bits(bits250, inv, b, 6);
    if (slot < 1 || slot > 51) return 0;
    memset(out, 0, sizeof(*out));
    out->valid     = true;
    out->iodp      = iodp;
    out->scale_exp = (uint8_t)l1if_c_waas_bits(bits250, inv, b + 6, 3);
    out->e[0][0]   = (double)l1if_c_waas_bits(bits250, inv, b + 9, 9);
    out->e[1][1]   = (double)l1if_c_waas_bits(bits250, inv, b + 18, 9);
    out->e[2][2]   = (double)l1if_c_waas_bits(bits250, inv, b + 27, 9);
    out->e[3][3]   = (double)l1if_c_waas_bits(bits250, inv, b + 36, 9);
    out->e[0][1]   = (double)l1if_c_waas_sbits(bits250, inv, b + 45, 10);
    out->e[0][2]   = (double)l1if_c_waas_sbits(bits250, inv, b + 55, 10);
    out->e[0][3]   = (double)l1if_c_waas_sbits(bits250, inv, b + 65, 10);
    out->e[1][2]   = (double)l1if_c_waas_sbits(bits250, inv, b + 75, 10);
    out->e[1][3]   = (double)l1if_c_waas_sbits(bits250, inv, b + 85, 10);
    out->e[2][3]   = (double)l1if_c_waas_sbits(bits250, inv, b + 95, 10);
    out->t_rec     = rx_tow_sec;
    return slot;
}

double l1if_c_waas_compute_mt28_delta_udre(const l1if_c_waas_cov_t *cov, double los_x, double los_y, double los_z, double c_cov) {
    if (!cov || !cov->valid) return 1.0;
    double scale = ldexp(1.0, (int)cov->scale_exp - 5);
    double l[4]  = {los_x, los_y, los_z, 1.0};
    double norm_sq = 0.0;
    for (int r = 0; r < 4; ++r) {
        double vr = 0.0;
        for (int c = r; c < 4; ++c) vr += (cov->e[r][c] * scale) * l[c];
        norm_sq += vr * vr;
    }
    return sqrt((norm_sq > 0.0) ? norm_sq : 0.0) + ((c_cov > 0.0) ? c_cov : 0.0) * scale;
}

bool l1if_c_waas_point_in_region(const l1if_c_waas_region_t *reg, double lat_deg, double lon_deg) {
    if (!reg) return false;
    if (reg->shape == 1U) {
        double lat_lo = (reg->lat1_deg < reg->lat2_deg) ? (double)reg->lat1_deg : (double)reg->lat2_deg;
        double lat_hi = (reg->lat1_deg > reg->lat2_deg) ? (double)reg->lat1_deg : (double)reg->lat2_deg;
        if (lat_deg < lat_lo || lat_deg > lat_hi) return false;
        if (reg->lon1_deg <= reg->lon2_deg) return (lon_deg >= (double)reg->lon1_deg && lon_deg <= (double)reg->lon2_deg);
        if ((reg->lon1_deg - reg->lon2_deg) > 180) return (lon_deg >= (double)reg->lon1_deg || lon_deg <= (double)reg->lon2_deg);
        return (lon_deg >= (double)reg->lon2_deg && lon_deg <= (double)reg->lon1_deg);
    }
    double d1 = cross2d(lon_deg, lat_deg, (double)reg->lon1_deg, (double)reg->lat1_deg, (double)reg->lon2_deg, (double)reg->lat2_deg);
    double d2 = cross2d(lon_deg, lat_deg, (double)reg->lon2_deg, (double)reg->lat2_deg, (double)reg->lon2_deg, (double)reg->lat1_deg);
    double d3 = cross2d(lon_deg, lat_deg, (double)reg->lon2_deg, (double)reg->lat1_deg, (double)reg->lon1_deg, (double)reg->lat1_deg);
    return !((d1 < 0.0 || d2 < 0.0 || d3 < 0.0) && (d1 > 0.0 || d2 > 0.0 || d3 > 0.0));
}

double l1if_c_waas_resolve_mt27_delta_udre(const l1if_c_waas_service_msg_t *msgs, size_t n_msgs, double lat_deg, double lon_deg, double rx_tow_sec, bool *out_has_active) {
    bool has_active = false, inside_any = false;
    int best_in_prio = -1, best_out_prio = -1;
    uint8_t best_in_idx = 0U, best_out_idx = 0U;
    if (msgs) {
        for (size_t i = 0; i < n_msgs; ++i) {
            const l1if_c_waas_service_msg_t *m = &msgs[i];
            if (!m->valid) continue;
            double age = l1if_c_waas_wrap_week(rx_tow_sec - m->t_rec);
            if (age < -2.0 || age > L1IF_WAAS_PA_MT27_TIMEOUT_S) continue;
            has_active = true;
            int prio = (int)m->priority_code;
            if (prio > best_out_prio || (prio == best_out_prio && m->delta_udre_out_idx > best_out_idx)) {
                best_out_prio = prio;
                best_out_idx = m->delta_udre_out_idx;
            }
            for (uint8_t k = 0; k < m->num_regions && k < 5U; ++k) {
                if (l1if_c_waas_point_in_region(&m->regions[k], lat_deg, lon_deg)) {
                    inside_any = true;
                    if (prio > best_in_prio || (prio == best_in_prio && m->delta_udre_in_idx > best_in_idx)) {
                        best_in_prio = prio;
                        best_in_idx = m->delta_udre_in_idx;
                    }
                }
            }
        }
    }
    if (out_has_active) *out_has_active = has_active;
    return has_active ? l1if_c_waas_mt27_delta_udre_scale(inside_any ? best_in_idx : best_out_idx) : 1.0;
}

bool l1if_c_waas_ingest_integrity_msg(l1if_c_waas_geo_state_t *geo, uint8_t msg_type, const uint8_t *bits250, uint8_t inv, double rx_tow_sec) {
    if (!geo || !bits250) return false;
    if (msg_type == 10U) {
        l1if_c_waas_decode_mt10(bits250, inv, rx_tow_sec, &geo->mt10);
        return true;
    }
    if (msg_type == 18U) {
        l1if_c_waas_iono_mask_t bm;
        l1if_c_waas_decode_mt18(bits250, inv, rx_tow_sec, &bm);
        if (!bm.valid) return false;
        geo->mt18[bm.band] = bm;
        return true;
    }
    if (msg_type == 26U) {
        l1if_c_waas_iono_block_t blk;
        l1if_c_waas_decode_mt26(bits250, inv, rx_tow_sec, &blk);
        if (blk.band <= 10U && blk.block < 16U) geo->mt26[blk.band][blk.block] = blk;
        return true;
    }
    if (msg_type == 27U) {
        l1if_c_waas_service_msg_t sm;
        l1if_c_waas_decode_mt27(bits250, inv, rx_tow_sec, &sm);
        if (geo->mt27_count > 0U && geo->mt27[0].iods != sm.iods) geo->mt27_count = 0U;
        for (uint8_t i = 0; i < geo->mt27_count; ++i) {
            if (geo->mt27[i].msg_num == sm.msg_num) { geo->mt27[i] = sm; return true; }
        }
        if (geo->mt27_count < 8U) geo->mt27[geo->mt27_count++] = sm;
        return true;
    }
    if (msg_type == 28U) {
        if (!geo->has_mask || l1if_c_waas_bits(bits250, inv, 14, 2) != geo->iodp) return false;
        for (int b = 0; b < 2; ++b) {
            l1if_c_waas_cov_t cov;
            int slot = l1if_c_waas_decode_mt28_block(bits250, inv, b, rx_tow_sec, &cov);
            if (slot >= 1 && slot <= 51) geo->mt28[slot] = cov;
        }
        return true;
    }
    return false;
}
