#include "waas_integrity_c.h"
#include "waas_protection_c.h"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

int ref_igp_index(int band, int lat_deg, int lon_deg) {
    while (lon_deg >= 180) lon_deg -= 360;
    while (lon_deg < -180) lon_deg += 360;
    if (band >= 0 && band <= 8) {
        int lon_start = -180 + band * 40;
        if (lon_deg < lon_start || lon_deg > lon_start + 35 || ((lon_deg - lon_start) % 5 != 0)) return -1;
        int idx = 0;
        for (int c = 0; c < 8; ++c) {
            int clon = lon_start + c * 5;
            bool has_s85 = (((clon + 140) % 90 + 90) % 90 == 0);
            bool has_mid_hi = ((c & 1) == 0);
            bool has_n85 = (((clon + 180) % 90 + 90) % 90 == 0);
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

struct GridBuilder {
    struct Entry {
        bool masked = false;
        double delay_m = 2.0;
        uint8_t givei = 5U;
    };
    Entry tbl[11][201]{};
    l1if_c_waas_geo_state_t geo{};

    void reset() {
        std::memset(tbl, 0, sizeof(tbl));
        l1if_c_waas_geo_state_init(&geo);
        geo.mt10.valid = true;
        geo.mt10.c_iono_ramp = 0.0005;
        geo.mt10.c_iono_step = 0.01;
        geo.mt10.i_iono = 30.0;
        geo.mt10.rss_iono = false;
    }

    void add(int band, int lat, int lon, double delay_m, uint8_t givei) {
        int idx = ref_igp_index(band, lat, lon);
        assert(idx >= 0 && idx < 201);
        tbl[band][idx] = {true, delay_m, givei};
    }

    void build_band(int band, double t_mt18, double t_mt26, uint8_t iodi18 = 1U, uint8_t iodi26 = 1U) {
        auto& bm = geo.mt18[band];
        std::memset(&bm, 0, sizeof(bm));
        bm.valid = true;
        bm.band = static_cast<uint8_t>(band);
        bm.iodi = iodi18;
        bm.t_rec = t_mt18;
        for (int b = 0; b < 16; ++b) std::memset(&geo.mt26[band][b], 0, sizeof(geo.mt26[band][b]));

        int ones = 0;
        for (int i = 0; i < 201; ++i) {
            if (!tbl[band][i].masked) continue;
            bm.mask[i] = 1U;
            int blk = ones / 15;
            int slot = ones % 15;
            assert(blk < 16);
            auto& b26 = geo.mt26[band][blk];
            b26.valid = true;
            b26.band = static_cast<uint8_t>(band);
            b26.block = static_cast<uint8_t>(blk);
            b26.iodi = iodi26;
            b26.t_rec = t_mt26;
            b26.delay_m[slot] = tbl[band][i].delay_m;
            b26.givei[slot] = tbl[band][i].givei;
            ones++;
        }
    }
};

void test_compute_ipp_edge_cases() {
    double lat = 0.0, lon = 0.0;
    // Low elevation clamp (< 5 deg) and NULL output pointers
    l1if_c_waas_compute_ipp(40.0, -100.0, 45.0, 2.0, &lat, &lon);
    l1if_c_waas_compute_ipp(40.0, -100.0, 45.0, 2.0, nullptr, nullptr);
    double lat5 = 0.0, lon5 = 0.0;
    l1if_c_waas_compute_ipp(40.0, -100.0, 45.0, 5.0, &lat5, &lon5);
    assert(std::fabs(lat - lat5) < 1e-9 && std::fabs(lon - lon5) < 1e-9);

    // Exact pole (cp_pp < 1e-9 clamp)
    l1if_c_waas_compute_ipp(90.0, 0.0, 0.0, 90.0, &lat, &lon);
    assert(std::fabs(lat - 90.0) < 1e-6);

    // High-latitude North polar flip true (looking North across pole) and false (looking South)
    l1if_c_waas_compute_ipp(85.0, 10.0, 0.0, 10.0, &lat, &lon);
    assert(std::fabs(lon - (-170.0)) < 1.0);
    l1if_c_waas_compute_ipp(85.0, 10.0, 180.0, 10.0, &lat, &lon);
    assert(std::fabs(lon - 10.0) < 1.0);

    // High-latitude South polar flip true (looking South across pole) and false (looking North)
    l1if_c_waas_compute_ipp(-85.0, -170.0, 180.0, 10.0, &lat, &lon);
    assert(std::fabs(lon - 10.0) < 1.0);
    l1if_c_waas_compute_ipp(-85.0, -170.0, 0.0, 10.0, &lat, &lon);
    assert(std::fabs(lon - (-170.0)) < 1.0);

    // Dateline wrap >= +180 and < -180
    l1if_c_waas_compute_ipp(10.0, 179.0, 90.0, 10.0, &lat, &lon);
    assert(lon >= -180.0 && lon < -150.0);
    l1if_c_waas_compute_ipp(10.0, -179.0, 270.0, 10.0, &lat, &lon);
    assert(lon > 150.0 && lon < 180.0);
}

void test_guards_timeouts_and_dnu() {
    GridBuilder gb;
    gb.reset();
    double vd = 0.0, uive = 0.0, age = 0.0;

    // NULL pointer guards and |ipp_lat| > 75 deg guard
    assert(!l1if_c_waas_interpolate_iono_ipp(nullptr, 2000.0, 40.0, -100.0, 0.0, 90.0, &vd, &uive, &age));
    assert(!l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 40.0, -100.0, 0.0, 90.0, nullptr, &uive, &age));
    assert(!l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 40.0, -100.0, 0.0, 90.0, &vd, nullptr, &age));
    assert(!l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 40.0, -100.0, 0.0, 90.0, &vd, &uive, nullptr));
    assert(!l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 76.0, -100.0, 0.0, 90.0, &vd, &uive, &age));

    // Empty geo -> exhausts all 3 candidate cells and returns false
    assert(!l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 37.5, -97.5, 0.0, 90.0, &vd, &uive, &age));

    // Populate a 5x5 cell [35,40]x[-100,-95] in band 2
    auto populate_cell = [&](double d_se, uint8_t g_se, uint8_t g_ne, double t18, double t26, uint8_t i18, uint8_t i26) {
        gb.reset();
        gb.add(2, 35, -95, d_se, g_se);
        gb.add(2, 40, -95, 2.0, g_ne);
        gb.add(2, 40, -100, 2.0, 5U);
        gb.add(2, 35, -100, 2.0, 5U);
        gb.build_band(2, t18, t26, i18, i26);
    };

    // MT18 future (dt < -2) and stale (dt > 1200)
    populate_cell(2.0, 5U, 5U, 2010.0, 1990.0, 1U, 1U);
    assert(!l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 37.5, -97.5, 0.0, 90.0, &vd, &uive, &age));
    populate_cell(2.0, 5U, 5U, 500.0, 1990.0, 1U, 1U);
    assert(!l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 37.5, -97.5, 0.0, 90.0, &vd, &uive, &age));

    // MT26 IODI mismatch, missing block, future (dt < -2), and stale (dt > 600)
    populate_cell(2.0, 5U, 5U, 1990.0, 1990.0, 1U, 2U);
    assert(!l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 37.5, -97.5, 0.0, 90.0, &vd, &uive, &age));
    populate_cell(2.0, 5U, 5U, 1990.0, 1990.0, 1U, 1U);
    gb.geo.mt26[2][0].valid = false;
    assert(!l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 37.5, -97.5, 0.0, 90.0, &vd, &uive, &age));
    populate_cell(2.0, 5U, 5U, 1990.0, 2010.0, 1U, 1U);
    assert(!l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 37.5, -97.5, 0.0, 90.0, &vd, &uive, &age));
    populate_cell(2.0, 5U, 5U, 1990.0, 1000.0, 1U, 1U);
    assert(!l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 37.5, -97.5, 0.0, 90.0, &vd, &uive, &age));

    // Do-Not-Use corner (delay_m < 0.0) and < 3 monitored corners (2 with GIVEI=15)
    populate_cell(-1.0, 5U, 5U, 1990.0, 1990.0, 1U, 1U);
    assert(!l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 37.5, -97.5, 0.0, 90.0, &vd, &uive, &age));
    populate_cell(2.0, 15U, 15U, 1990.0, 1990.0, 1U, 1U);
    assert(!l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 37.5, -97.5, 0.0, 90.0, &vd, &uive, &age));

    // Nominal with RSS iono, i_iono == 0, and negative dt_i in [-2, 0] (clamped to age 0)
    populate_cell(2.0, 5U, 5U, 1990.0, 2001.0, 1U, 1U);
    gb.geo.mt10.rss_iono = true;
    gb.geo.mt10.i_iono = 0.0;
    assert(l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 37.5, -97.5, 0.0, 90.0, &vd, &uive, &age));
    assert(std::fabs(vd - 2.0) < 1e-6 && age == 0.0 && uive > 0.0);
}

void test_3pt_triangles_and_high_lat_bands() {
    GridBuilder gb;
    double vd = 0.0, uive = 0.0, age = 0.0;

    // Test all 4 missing corners (miss = 0:SE, 1:NE, 2:NW, 3:SW) for both 3-point mask & 3-point monitored
    // Cell [35,40] x [-100,-95] in band 2; corners: 0=(35,-95), 1=(40,-95), 2=(40,-100), 3=(35,-100)
    const int clat[4] = {35, 40, 40, 35};
    const int clon[4] = {-95, -95, -100, -100};
    const double in_lat[4]  = {38.5, 36.0, 36.0, 38.5};
    const double in_lon[4]  = {-99.0, -99.0, -96.0, -96.0};
    const double out_lat[4] = {36.0, 39.0, 39.0, 36.0};
    const double out_lon[4] = {-96.0, -96.0, -99.0, -99.0};

    for (int miss = 0; miss < 4; ++miss) {
        // Case A: 3 corners in mask (1 omitted) -> inside succeeds, outside fails
        gb.reset();
        for (int k = 0; k < 4; ++k) {
            if (k != miss) gb.add(2, clat[k], clon[k], 3.0, 4U);
        }
        gb.build_band(2, 1990.0, 1990.0);
        assert(l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, in_lat[miss], in_lon[miss], 0.0, 90.0, &vd, &uive, &age));
        assert(std::fabs(vd - 3.0) < 1e-6);
        assert(!l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, out_lat[miss], out_lon[miss], 0.0, 90.0, &vd, &uive, &age));

        // Case B: 4 corners in mask, 1 unmonitored (GIVEI=15) -> cell selected, outside rejected
        gb.reset();
        for (int k = 0; k < 4; ++k) {
            gb.add(2, clat[k], clon[k], 2.5, (k == miss) ? 15U : 4U);
        }
        gb.build_band(2, 1990.0, 1990.0);
        assert(l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, in_lat[miss], in_lon[miss], 0.0, 90.0, &vd, &uive, &age));
        assert(std::fabs(vd - 2.5) < 1e-6);
        assert(!l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, out_lat[miss], out_lon[miss], 0.0, 90.0, &vd, &uive, &age));
    }

    // High-latitude Band 9 (North 60..75 and 85 boundary) + Band 0..8 high-lat lookup (-75/-65/+65/+75/+85)
    gb.reset();
    for (int lon = -100; lon <= -80; lon += 10) {
        for (int lat = 60; lat <= 75; lat += 5) gb.add(9, lat, lon, 1.8, 5U);
    }
    gb.add(9, 85, -180, 1.8, 5U);
    gb.add(9, 85, -150, 1.8, 5U);
    gb.add(9, 85, -90, 1.8, 5U);
    gb.build_band(9, 1990.0, 1990.0);
    // Also enable band 2 (clon -100..-65, has_n85 at -90) and band 1 (has_s85 at -140)
    gb.add(2, 65, -100, 1.8, 5U);
    gb.add(2, 75, -100, 1.8, 5U);
    gb.add(2, 85, -90, 1.8, 5U);
    gb.add(2, -65, -100, 1.8, 5U);
    gb.add(2, -75, -100, 1.8, 5U);
    gb.build_band(2, 1990.0, 1990.0);
    gb.add(1, 35, -140, 1.8, 5U);
    gb.add(1, 40, -140, 1.8, 5U);
    gb.add(1, 35, -135, 1.8, 5U);
    gb.add(1, 40, -135, 1.8, 5U);
    gb.build_band(1, 1990.0, 1990.0);

    // Band 9 cells: [60,65], [65,70], [70,75], and boundary ipp_lat=75.0 (tests lat=80 invalid & lat=85)
    assert(l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 62.5, -95.0, 0.0, 90.0, &vd, &uive, &age));
    assert(l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 67.5, -95.0, 0.0, 90.0, &vd, &uive, &age));
    assert(l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 72.5, -95.0, 0.0, 90.0, &vd, &uive, &age));
    assert(l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 75.0, -95.0, 0.0, 90.0, &vd, &uive, &age));
    assert(!l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 75.0, -175.0, 0.0, 90.0, &vd, &uive, &age));

    // Band 1 with has_s85 column (-140) and dateline lon2 == +180 wrap in band 8
    assert(l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 37.5, -137.5, 0.0, 90.0, &vd, &uive, &age));
    gb.add(8, 35, 175, 2.0, 5U);
    gb.add(8, 40, 175, 2.0, 5U);
    gb.build_band(8, 1990.0, 1990.0);
    gb.add(0, 35, -180, 2.0, 5U);
    gb.add(0, 40, -180, 2.0, 5U);
    gb.build_band(0, 1990.0, 1990.0);
    assert(l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, 37.5, 177.5, 0.0, 90.0, &vd, &uive, &age));

    // High-latitude Band 10 (South -60..-75)
    for (int lon = -100; lon <= -80; lon += 10) {
        for (int lat = -75; lat <= -60; lat += 5) gb.add(10, lat, lon, 1.5, 5U);
    }
    gb.build_band(10, 1990.0, 1990.0);
    assert(l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, -62.5, -95.0, 0.0, 90.0, &vd, &uive, &age));
    assert(l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, -67.5, -95.0, 0.0, 90.0, &vd, &uive, &age));
    assert(l1if_c_waas_interpolate_iono_ipp(&gb.geo, 2000.0, -72.5, -95.0, 0.0, 90.0, &vd, &uive, &age));
}

} // namespace

int main() {
    test_compute_ipp_edge_cases();
    test_guards_timeouts_and_dnu();
    test_3pt_triangles_and_high_lat_bands();

    std::printf("[PASS] test_waas_iono\n");
    return 0;
}
