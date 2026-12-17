#include "waas_corrections_c.h"
#include "ephemeris_math_c.h"
#include <math.h>
#include <string.h>

static double clamp_d(double v, double lo, double hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static void update_fast_slot_c(l1if_c_waas_geo_state_t *geo, int slot, double prc_m,
                               uint8_t udrei, uint8_t iodf, double rx_tow_sec) {
    if (slot < 1 || slot > 51) return;
    l1if_c_waas_fast_corr_t *fc = &geo->fast[slot];
    double rrc = 0.0, dt_rrc = 0.0;
    if (fc->valid && fc->t_of > 0.0 && rx_tow_sec > 0.0 && iodf != 3U && fc->iodf != 3U) {
        double dt = l1if_c_waas_wrap_week(rx_tow_sec - fc->t_of);
        if (dt >= 4.0 && dt <= 30.0 && fc->ai != 0U) {
            rrc = clamp_d((prc_m - fc->prc_m) / dt, -0.04, 0.04);
            dt_rrc = dt;
        }
    }
    fc->prc_m   = prc_m;
    fc->rrc_mps = rrc;
    fc->dt_rrc  = dt_rrc;
    fc->t_of    = rx_tow_sec;
    fc->udrei   = udrei;
    fc->iodf    = iodf;
    fc->valid   = (udrei < 14U);
}

static void parse_ltc_half_c(l1if_c_waas_geo_state_t *geo, const uint8_t *bits,
                             uint8_t inv, int start_bit, double rx_tow_sec) {
    if (!geo->has_mask) return;
    uint32_t vel_code = l1if_c_waas_bits(bits, inv, start_bit, 1);
    if (vel_code == 0U) {
        if (l1if_c_waas_bits(bits, inv, start_bit + 103, 2) != geo->iodp) return;
        for (int k = 0; k < 2; ++k) {
            int b = start_bit + 1 + k * 51;
            uint32_t slot = l1if_c_waas_bits(bits, inv, b, 6);
            if (slot == 0U || slot > 51U) continue;
            uint8_t prn = geo->slot_to_prn[slot];
            if (prn < 1U || prn > 32U) continue;
            l1if_c_waas_ltc_t ltc;
            memset(&ltc, 0, sizeof(ltc));
            ltc.valid    = true;
            ltc.vel_code = 0U;
            ltc.iode     = (uint8_t)l1if_c_waas_bits(bits, inv, b + 6, 8);
            ltc.dx_m     = (double)l1if_c_waas_sbits(bits, inv, b + 14, 9) * 0.125;
            ltc.dy_m     = (double)l1if_c_waas_sbits(bits, inv, b + 23, 9) * 0.125;
            ltc.dz_m     = (double)l1if_c_waas_sbits(bits, inv, b + 32, 9) * 0.125;
            ltc.daf0_s   = (double)l1if_c_waas_sbits(bits, inv, b + 41, 10) * ldexp(1.0, -31);
            ltc.t_rec    = rx_tow_sec;
            geo->ltc[prn] = ltc;
        }
    } else {
        int b = start_bit + 1;
        uint32_t slot = l1if_c_waas_bits(bits, inv, b, 6);
        uint32_t iodp = l1if_c_waas_bits(bits, inv, b + 103, 2);
        if (slot == 0U || slot > 51U || iodp != geo->iodp) return;
        uint8_t prn = geo->slot_to_prn[slot];
        if (prn < 1U || prn > 32U) return;
        l1if_c_waas_ltc_t ltc;
        memset(&ltc, 0, sizeof(ltc));
        ltc.valid    = true;
        ltc.vel_code = 1U;
        ltc.iode     = (uint8_t)l1if_c_waas_bits(bits, inv, b + 6, 8);
        ltc.dx_m     = (double)l1if_c_waas_sbits(bits, inv, b + 14, 11) * 0.125;
        ltc.dy_m     = (double)l1if_c_waas_sbits(bits, inv, b + 25, 11) * 0.125;
        ltc.dz_m     = (double)l1if_c_waas_sbits(bits, inv, b + 36, 11) * 0.125;
        ltc.daf0_s   = (double)l1if_c_waas_sbits(bits, inv, b + 47, 11) * ldexp(1.0, -31);
        ltc.dvx_mps  = (double)l1if_c_waas_sbits(bits, inv, b + 58, 8)  * ldexp(1.0, -11);
        ltc.dvy_mps  = (double)l1if_c_waas_sbits(bits, inv, b + 66, 8)  * ldexp(1.0, -11);
        ltc.dvz_mps  = (double)l1if_c_waas_sbits(bits, inv, b + 74, 8)  * ldexp(1.0, -11);
        ltc.daf1_sps = (double)l1if_c_waas_sbits(bits, inv, b + 82, 8)  * ldexp(1.0, -39);
        ltc.t0_tod   = (double)l1if_c_waas_bits(bits, inv, b + 90, 13) * 16.0;
        ltc.t_rec    = rx_tow_sec;
        geo->ltc[prn] = ltc;
    }
}

uint32_t l1if_c_waas_ingest_message(l1if_c_waas_geo_state_t *geo, uint8_t msg_type,
                                    const uint8_t *bits250, uint8_t inv, double rx_tow_sec) {
    if (!geo || !bits250) return 0U;
    if (msg_type == 0U) { geo->mt0_tow = rx_tow_sec; return 0U; }
    if (msg_type == 10U || msg_type == 18U || msg_type == 26U || msg_type == 27U || msg_type == 28U) {
        if (!l1if_c_waas_ingest_integrity_msg(geo, msg_type, bits250, inv, rx_tow_sec)) return 0U;
        if (msg_type == 10U) return L1IF_WAAS_INC_MT10;
        if (msg_type == 26U) return L1IF_WAAS_INC_MT26;
        if (msg_type == 27U) return L1IF_WAAS_INC_MT27;
        if (msg_type == 28U) return L1IF_WAAS_INC_MT28;
        return 0U;
    }
    if (msg_type == 1U) {
        uint8_t new_iodp = (uint8_t)l1if_c_waas_bits(bits250, inv, 224, 2);
        memset(geo->slot_to_prn, 0, sizeof(geo->slot_to_prn));
        int slot = 1;
        for (int i = 0; i < 210 && slot <= 51; ++i) {
            if (((bits250[14 + i] ^ inv) & 1U) != 0U) {
                uint8_t prn = (i < 37 || (i >= 119 && i < 158)) ? (uint8_t)(i + 1) : 0U;
                geo->slot_to_prn[slot++] = prn;
            }
        }
        if (geo->has_mask && new_iodp != geo->iodp) {
            memset(geo->fast, 0, sizeof(geo->fast));
            for (int s = 0; s < 52; ++s) geo->fast[s].udrei = 15U;
            memset(geo->ltc, 0, sizeof(geo->ltc));
            memset(geo->mt28, 0, sizeof(geo->mt28));
        }
        geo->iodp = new_iodp;
        geo->has_mask = true;
        return L1IF_WAAS_INC_MT1;
    }
    if (!geo->has_mask) return 0U;

    if (msg_type >= 2U && msg_type <= 5U) {
        uint8_t iodf = (uint8_t)l1if_c_waas_bits(bits250, inv, 14, 2);
        if (l1if_c_waas_bits(bits250, inv, 16, 2) != geo->iodp) return 0U;
        int base_slot = (int)(msg_type - 2U) * 13 + 1;
        for (int k = 0; k < 13 && (base_slot + k) <= 51; ++k) {
            double prc_m = (double)l1if_c_waas_sbits(bits250, inv, 18 + k * 12, 12) * 0.125;
            uint8_t udrei = (uint8_t)l1if_c_waas_bits(bits250, inv, 174 + k * 4, 4);
            update_fast_slot_c(geo, base_slot + k, prc_m, udrei, iodf, rx_tow_sec);
        }
        return L1IF_WAAS_INC_FAST;
    }
    if (msg_type == 6U) {
        for (int s = 1; s <= 51; ++s) {
            uint8_t iodf_blk = (uint8_t)l1if_c_waas_bits(bits250, inv, 14 + ((s - 1) / 13) * 2, 2);
            uint8_t udrei = (uint8_t)l1if_c_waas_bits(bits250, inv, 22 + (s - 1) * 4, 4);
            if (iodf_blk == 3U || iodf_blk == geo->fast[s].iodf) {
                geo->fast[s].udrei = udrei;
                geo->fast[s].valid = (udrei < 14U) && (geo->fast[s].t_of > 0.0);
            }
        }
        return 0U;
    }
    if (msg_type == 7U) {
        if (l1if_c_waas_bits(bits250, inv, 18, 2) != geo->iodp) return 0U;
        geo->t_lat   = (uint8_t)l1if_c_waas_bits(bits250, inv, 14, 4);
        geo->mt7_tow = rx_tow_sec;
        for (int s = 1; s <= 51; ++s) geo->fast[s].ai = (uint8_t)l1if_c_waas_bits(bits250, inv, 22 + (s - 1) * 4, 4);
        return 0U;
    }
    if (msg_type == 24U) {
        uint8_t iodp = (uint8_t)l1if_c_waas_bits(bits250, inv, 110, 2);
        uint8_t blk  = (uint8_t)l1if_c_waas_bits(bits250, inv, 112, 2);
        uint8_t iodf = (uint8_t)l1if_c_waas_bits(bits250, inv, 114, 2);
        if (iodp == geo->iodp) {
            int base_slot = (int)blk * 13 + 1;
            for (int k = 0; k < 6 && (base_slot + k) <= 51; ++k) {
                double prc_m = (double)l1if_c_waas_sbits(bits250, inv, 14 + k * 12, 12) * 0.125;
                uint8_t udrei = (uint8_t)l1if_c_waas_bits(bits250, inv, 86 + k * 4, 4);
                update_fast_slot_c(geo, base_slot + k, prc_m, udrei, iodf, rx_tow_sec);
            }
        }
        parse_ltc_half_c(geo, bits250, inv, 120, rx_tow_sec);
        return L1IF_WAAS_INC_FAST | L1IF_WAAS_INC_LTC;
    }
    if (msg_type == 25U) {
        parse_ltc_half_c(geo, bits250, inv, 14, rx_tow_sec);
        parse_ltc_half_c(geo, bits250, inv, 120, rx_tow_sec);
        return L1IF_WAAS_INC_LTC;
    }
    return 0U;
}

bool l1if_c_waas_eval_geo_gps_corr(const l1if_c_waas_geo_state_t *geo, uint8_t prn, int iode, double rx_tow_sec,
                                   double *out_dx_m, double *out_dy_m, double *out_dz_m,
                                   double *out_pr_corr_m, double *out_udre_var_m2) {
    if (!geo || !geo->has_mask || prn < 1U || prn > 32U || rx_tow_sec <= 0.0) return false;
    if (geo->mt0_tow > 0.0 && fabs(l1if_c_waas_wrap_week(rx_tow_sec - geo->mt0_tow)) < 60.0) return false;
    int slot = 0;
    for (int s = 1; s <= 51; ++s) { if (geo->slot_to_prn[s] == prn) { slot = s; break; } }
    if (slot == 0) return false;

    const l1if_c_waas_fast_corr_t *fc = &geo->fast[slot];
    if (!fc->valid || fc->udrei >= 14U || fc->t_of <= 0.0) return false;
    double dt_mt7 = (geo->mt7_tow > 0.0) ? l1if_c_waas_wrap_week(rx_tow_sec - geo->mt7_tow) : 1e9;
    bool has_mt7 = (dt_mt7 >= -2.0 && dt_mt7 <= L1IF_WAAS_PA_MT7_TIMEOUT_S);
    double dt_fc = l1if_c_waas_wrap_week(rx_tow_sec - fc->t_of);
    if (dt_fc < -2.0 || dt_fc > l1if_c_waas_fast_corr_timeout_s(fc->ai, fc->iodf, has_mt7, false)) return false;

    const l1if_c_waas_ltc_t *ltc = &geo->ltc[prn];
    if (!ltc->valid) return false;
    double ltc_age = l1if_c_waas_wrap_week(rx_tow_sec - ltc->t_rec);
    if (((iode >= 0) && ltc->iode != (uint8_t)iode) || ltc_age < -2.0 || ltc_age > 240.0) return false;

    double dt_lt = 0.0;
    if (ltc->vel_code == 1U) {
        double tod = fmod(rx_tow_sec, 86400.0);
        if (tod < 0.0) tod += 86400.0;
        dt_lt = l1if_c_waas_wrap_day(tod - ltc->t0_tod);
    }
    *out_dx_m = ltc->dx_m + ltc->dvx_mps * dt_lt;
    *out_dy_m = ltc->dy_m + ltc->dvy_mps * dt_lt;
    *out_dz_m = ltc->dz_m + ltc->dvz_mps * dt_lt;
    *out_pr_corr_m = fc->prc_m + fc->rrc_mps * ((dt_fc > 0.0) ? dt_fc : 0.0) +
                     (ltc->daf0_s + ltc->daf1_sps * dt_lt) * L1IF_C_MPS;
    *out_udre_var_m2 = l1if_c_waas_udrei_to_var_m2(fc->udrei);
    return true;
}

bool l1if_c_waas_get_cov_matrix(const l1if_c_waas_geo_state_t *geo, uint8_t prn, l1if_c_waas_cov_t *out_cov) {
    if (!geo || !out_cov || !geo->has_mask) return false;
    for (int s = 1; s <= 51; ++s) {
        if (geo->slot_to_prn[s] == prn && geo->mt28[s].valid) { *out_cov = geo->mt28[s]; return true; }
    }
    return false;
}

void l1if_c_waas_geo_counts(const l1if_c_waas_geo_state_t *geo, size_t *out_ltc_svs, size_t *out_mt18_bands) {
    size_t ltc_n = 0, mt18_n = 0;
    if (geo) {
        for (int p = 1; p <= 32; ++p) { if (geo->ltc[p].valid) ltc_n++; }
        for (int b = 0; b < 11; ++b) { if (geo->mt18[b].valid) mt18_n++; }
    }
    if (out_ltc_svs) *out_ltc_svs = ltc_n;
    if (out_mt18_bands) *out_mt18_bands = mt18_n;
}
