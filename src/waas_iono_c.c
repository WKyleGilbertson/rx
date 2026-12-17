#include "waas_protection_c.h"
#include <math.h>
#include <string.h>

#define L1IF_PI_VAL  3.14159265358979323846
#define L1IF_DEG2RAD (L1IF_PI_VAL / 180.0)
#define L1IF_RE_IONO 6378136.3
#define L1IF_HI_IONO 350000.0

static double clamp_d(double v, double lo, double hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static int wrap_lon_int(int lon_deg) {
    while (lon_deg >= 180) lon_deg -= 360;
    while (lon_deg < -180) lon_deg += 360;
    return lon_deg;
}

static int igp_index_in_band(int band, int lat_deg, int lon_deg) {
    lon_deg = wrap_lon_int(lon_deg);
    if (band >= 0 && band <= 8) {
        int lon_start = -180 + band * 40;
        if (lon_deg < lon_start || lon_deg > lon_start + 35 || ((lon_deg - lon_start) % 5 != 0)) return -1;
        int idx = 0;
        for (int c = 0; c < 8; ++c) {
            int clon = lon_start + c * 5;
            bool has_s85    = (((clon + 140) % 90 + 90) % 90 == 0);
            bool has_mid_hi = ((c & 1) == 0);
            bool has_n85    = (((clon + 180) % 90 + 90) % 90 == 0);
            if (clon != lon_deg) {
                idx += 23 + (has_mid_hi ? 4 : 0) + (has_s85 ? 1 : 0) + (has_n85 ? 1 : 0);
                continue;
            }
            if (has_s85) { if (lat_deg == -85) return idx; idx++; }
            if (has_mid_hi) {
                if (lat_deg == -75) return idx;
                if (lat_deg == -65) return idx + 1;
                idx += 2;
            }
            if (lat_deg >= -55 && lat_deg <= 55 && (lat_deg + 55) % 5 == 0) return idx + (lat_deg + 55) / 5;
            idx += 23;
            if (has_mid_hi) {
                if (lat_deg == 65) return idx;
                if (lat_deg == 75) return idx + 1;
                idx += 2;
            }
            return (has_n85 && lat_deg == 85) ? idx : -1;
        }
        return -1;
    }
    if (band == 9) {
        if (lat_deg == 60 && (lon_deg + 180) % 5 == 0)  return (lon_deg + 180) / 5;
        if (lat_deg == 65 && (lon_deg + 180) % 10 == 0) return 72  + (lon_deg + 180) / 10;
        if (lat_deg == 70 && (lon_deg + 180) % 10 == 0) return 108 + (lon_deg + 180) / 10;
        if (lat_deg == 75 && (lon_deg + 180) % 10 == 0) return 144 + (lon_deg + 180) / 10;
        if (lat_deg == 85 && (lon_deg + 180) % 30 == 0) return 180 + (lon_deg + 180) / 30;
        return -1;
    }
    if (band == 10) {
        if (lat_deg == -60 && (lon_deg + 180) % 5 == 0)  return (lon_deg + 180) / 5;
        if (lat_deg == -65 && (lon_deg + 180) % 10 == 0) return 72  + (lon_deg + 180) / 10;
        if (lat_deg == -70 && (lon_deg + 180) % 10 == 0) return 108 + (lon_deg + 180) / 10;
        if (lat_deg == -75 && (lon_deg + 180) % 10 == 0) return 144 + (lon_deg + 180) / 10;
        if (lat_deg == -85 && lon_deg >= -170 && lon_deg <= 160 && (lon_deg + 170) % 30 == 0) {
            return 180 + (lon_deg + 170) / 30;
        }
    }
    return -1;
}

typedef struct {
    bool in_mask;
    bool monitored;
    bool do_not_use;
    double delay_m;
    uint8_t givei;
    double age_s;
} igp_sample_t;

static igp_sample_t lookup_igp(const l1if_c_waas_geo_state_t *geo, int lat_deg, int lon_deg, double rx_tow_sec) {
    igp_sample_t out;
    memset(&out, 0, sizeof(out));
    out.givei = 15U;
    lon_deg = wrap_lon_int(lon_deg);
    int cand[2] = {(lon_deg + 180) / 40, -1};
    if (cand[0] < 0) cand[0] = 0;
    if (cand[0] > 8) cand[0] = 8;
    if (lat_deg >= 60) cand[1] = 9;
    else if (lat_deg <= -60) cand[1] = 10;

    for (int ci = 0; ci < 2; ++ci) {
        int b = cand[ci];
        if (b < 0 || b > 10 || !geo->mt18[b].valid) continue;
        const l1if_c_waas_iono_mask_t *bm = &geo->mt18[b];
        double dt_m18 = l1if_c_waas_wrap_week(rx_tow_sec - bm->t_rec);
        if (dt_m18 < -2.0 || dt_m18 > L1IF_WAAS_PA_MT18_TIMEOUT_S) continue;

        int bit_idx = igp_index_in_band(b, lat_deg, lon_deg);
        if (bit_idx < 0 || bit_idx >= 201 || bm->mask[bit_idx] == 0U) continue;

        out.in_mask = true;
        int ones = 0;
        for (int i = 0; i < bit_idx; ++i) ones += (bm->mask[i] != 0U) ? 1 : 0;
        int blk_id = ones / 15;
        int slot_k = ones % 15;
        if (blk_id < 0 || blk_id >= 16) continue;
        const l1if_c_waas_iono_block_t *blk = &geo->mt26[b][blk_id];
        if (!blk->valid || blk->iodi != bm->iodi) continue;
        double dt_i = l1if_c_waas_wrap_week(rx_tow_sec - blk->t_rec);
        if (dt_i < -2.0 || dt_i > L1IF_WAAS_PA_MT26_TIMEOUT_S) continue;

        if (blk->delay_m[slot_k] < 0.0) {
            out.do_not_use = true;
            out.monitored = false;
            return out;
        }
        if (blk->givei[slot_k] < 15U) {
            out.monitored = true;
            out.delay_m = blk->delay_m[slot_k];
            out.givei = blk->givei[slot_k];
            out.age_s = (dt_i > 0.0) ? dt_i : 0.0;
            return out;
        }
    }
    return out;
}

static bool tri_contains_pt(int miss, double x_pp, double y_pp) {
    if (miss == 3) return (x_pp + y_pp >= 1.0 - 1e-9);
    if (miss == 0) return (y_pp >= x_pp - 1e-9);
    if (miss == 1) return (x_pp + y_pp <= 1.0 + 1e-9);
    return (x_pp >= y_pp - 1e-9);
}

static bool eval_igp_cell(const l1if_c_waas_geo_state_t *geo, double rx_tow_sec,
                          double ipp_lat, double ipp_lon,
                          int lat1, int lat2, int lon1, int lon2,
                          double *out_vert_delay_m, double *out_uive_var_m2, double *out_age_s,
                          bool *cell_selected) {
    *cell_selected = false;
    double dlat = (double)(lat2 - lat1), dlon = (double)(lon2 - lon1);
    if (dlat <= 0.0 || dlon <= 0.0) return false;

    double lon_rel = ipp_lon - (double)lon1;
    while (lon_rel < -180.0) lon_rel += 360.0;
    while (lon_rel >= 180.0) lon_rel -= 360.0;
    double x_pp = clamp_d(lon_rel / dlon, 0.0, 1.0);
    double y_pp = clamp_d((ipp_lat - (double)lat1) / dlat, 0.0, 1.0);

    /* DO-229E Fig. A-19/A-20 corner numbering: v1=SE, v2=NE, v3=NW, v4=SW */
    igp_sample_t c[4];
    c[0] = lookup_igp(geo, lat1, lon2, rx_tow_sec);
    c[1] = lookup_igp(geo, lat2, lon2, rx_tow_sec);
    c[2] = lookup_igp(geo, lat2, lon1, rx_tow_sec);
    c[3] = lookup_igp(geo, lat1, lon1, rx_tow_sec);

    int n_mask = 0, miss_mask = -1;
    for (int k = 0; k < 4; ++k) { if (c[k].in_mask) n_mask++; else miss_mask = k; }
    if (n_mask < 3 || (n_mask == 3 && !tri_contains_pt(miss_mask, x_pp, y_pp))) return false;

    *cell_selected = true;
    int n_mon = 0, miss_mon = -1;
    for (int k = 0; k < 4; ++k) {
        if (c[k].in_mask && c[k].do_not_use) return false;
        if (c[k].in_mask && c[k].monitored) n_mon++;
        else miss_mon = k;
    }
    if (n_mon < 3) return false;

    double w[4] = {0.0, 0.0, 0.0, 0.0};
    if (n_mon == 4) {
        w[0] = x_pp * (1.0 - y_pp);
        w[1] = x_pp * y_pp;
        w[2] = (1.0 - x_pp) * y_pp;
        w[3] = (1.0 - x_pp) * (1.0 - y_pp);
    } else {
        if (!tri_contains_pt(miss_mon, x_pp, y_pp)) return false;
        if (miss_mon == 3)      { w[0] = 1.0 - y_pp; w[1] = x_pp + y_pp - 1.0; w[2] = 1.0 - x_pp; }
        else if (miss_mon == 0) { w[1] = x_pp; w[2] = y_pp - x_pp; w[3] = 1.0 - y_pp; }
        else if (miss_mon == 1) { w[0] = x_pp; w[2] = y_pp; w[3] = 1.0 - x_pp - y_pp; }
        else                    { w[0] = x_pp - y_pp; w[1] = y_pp; w[3] = 1.0 - x_pp; }
    }

    double v_delay = 0.0, uive_var = 0.0, max_age = 0.0;
    const l1if_c_waas_deg_t *deg = &geo->mt10;
    for (int k = 0; k < 4; ++k) {
        if (w[k] <= 0.0) continue;
        double gv = l1if_c_waas_givei_to_var_m2(c[k].givei);
        double dt_k = c[k].age_s;
        double eps_i = deg->c_iono_ramp * dt_k +
                       ((deg->i_iono > 0.0) ? (deg->c_iono_step * floor(dt_k / deg->i_iono)) : 0.0);
        double igp_v = deg->rss_iono ? (gv + eps_i * eps_i)
                                     : pow(sqrt((gv > 0.0) ? gv : 0.0) + eps_i, 2.0);
        v_delay  += w[k] * c[k].delay_m;
        uive_var += w[k] * igp_v;
        if (dt_k > max_age) max_age = dt_k;
    }
    *out_vert_delay_m = v_delay;
    *out_uive_var_m2  = uive_var;
    *out_age_s        = max_age;
    return true;
}

void l1if_c_waas_compute_ipp(double rx_lat_deg, double rx_lon_deg, double az_deg, double el_deg,
                             double *out_ipp_lat_deg, double *out_ipp_lon_deg) {
    double phi_u = rx_lat_deg * L1IF_DEG2RAD, lam_u = rx_lon_deg * L1IF_DEG2RAD;
    double az_r  = az_deg * L1IF_DEG2RAD;
    double el_r  = ((el_deg > 5.0) ? el_deg : 5.0) * L1IF_DEG2RAD;
    double ratio = L1IF_RE_IONO / (L1IF_RE_IONO + L1IF_HI_IONO);
    double psi_pp = (0.5 * L1IF_PI_VAL) - el_r - asin(clamp_d(ratio * cos(el_r), -1.0, 1.0));
    double sp_pp = clamp_d(sin(phi_u) * cos(psi_pp) + cos(phi_u) * sin(psi_pp) * cos(az_r), -1.0, 1.0);
    double phi_pp = asin(sp_pp);
    double cp_pp = cos(phi_pp);
    if (cp_pp < 1e-9) cp_pp = 1e-9;
    double dlam = asin(clamp_d(sin(psi_pp) * sin(az_r) / cp_pp, -1.0, 1.0));

    bool polar_flip = false;
    if (rx_lat_deg > 70.0 && tan(psi_pp) * cos(az_r) > tan(0.5 * L1IF_PI_VAL - phi_u)) polar_flip = true;
    else if (rx_lat_deg < -70.0 && tan(psi_pp) * cos(az_r + L1IF_PI_VAL) > tan(0.5 * L1IF_PI_VAL + phi_u)) polar_flip = true;
    double lam_pp = polar_flip ? (lam_u + L1IF_PI_VAL - dlam) : (lam_u + dlam);
    double ipp_lat = phi_pp / L1IF_DEG2RAD;
    double ipp_lon = lam_pp / L1IF_DEG2RAD;
    while (ipp_lon >= 180.0) ipp_lon -= 360.0;
    while (ipp_lon < -180.0) ipp_lon += 360.0;
    if (out_ipp_lat_deg) *out_ipp_lat_deg = ipp_lat;
    if (out_ipp_lon_deg) *out_ipp_lon_deg = ipp_lon;
}

bool l1if_c_waas_interpolate_iono_ipp(const l1if_c_waas_geo_state_t *geo, double rx_tow_sec,
                                      double rx_lat_deg, double rx_lon_deg, double az_deg, double el_deg,
                                      double *out_vert_delay_m, double *out_uive_var_m2, double *out_age_s) {
    if (!geo || !out_vert_delay_m || !out_uive_var_m2 || !out_age_s) return false;
    double ipp_lat = 0.0, ipp_lon = 0.0;
    l1if_c_waas_compute_ipp(rx_lat_deg, rx_lon_deg, az_deg, el_deg, &ipp_lat, &ipp_lon);
    if (fabs(ipp_lat) > 75.0) return false;

    int cells[3][4];
    int n_cells = 0;
    int lat5  = (int)floor(ipp_lat / 5.0) * 5;
    int lon5  = (int)floor(ipp_lon / 5.0) * 5;
    int lon10 = (int)floor(ipp_lon / 10.0) * 10;
    int lat10_odd = (int)floor((ipp_lat - 5.0) / 10.0) * 10 + 5;

    if (fabs(ipp_lat) < 60.0) {
        int lat10 = (int)floor(ipp_lat / 10.0) * 10;
        cells[n_cells][0] = lat5;      cells[n_cells][1] = lat5 + 5;       cells[n_cells][2] = lon5;  cells[n_cells][3] = lon5 + 5;   n_cells++;
        cells[n_cells][0] = lat10;     cells[n_cells][1] = lat10 + 10;     cells[n_cells][2] = lon10; cells[n_cells][3] = lon10 + 10; n_cells++;
        cells[n_cells][0] = lat10_odd; cells[n_cells][1] = lat10_odd + 10; cells[n_cells][2] = lon10; cells[n_cells][3] = lon10 + 10; n_cells++;
    } else {
        cells[n_cells][0] = lat5;      cells[n_cells][1] = lat5 + 5;       cells[n_cells][2] = lon10; cells[n_cells][3] = lon10 + 10; n_cells++;
        cells[n_cells][0] = lat10_odd; cells[n_cells][1] = lat10_odd + 10; cells[n_cells][2] = lon10; cells[n_cells][3] = lon10 + 10; n_cells++;
    }

    for (int i = 0; i < n_cells; ++i) {
        bool selected = false;
        if (eval_igp_cell(geo, rx_tow_sec, ipp_lat, ipp_lon,
                          cells[i][0], cells[i][1], cells[i][2], cells[i][3],
                          out_vert_delay_m, out_uive_var_m2, out_age_s, &selected)) return true;
        if (selected) return false;
    }
    return false;
}
