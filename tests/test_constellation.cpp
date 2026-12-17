#include "ConstellationManager.hpp"
#include "constellation_c.h"
#include <cassert>
#include <cmath>
#include <cstdio>

namespace {

void test_lazy_init_and_reset() {
    // Exercise lazy ensure_init_locked() before any explicit reset()
    l1if_c_utc_page_t utc{};
    l1if_c_constellation_get_utc(&utc);
    assert(!utc.is_valid && utc.dt_ls == 18 && utc.dt_lsf == 18);

    l1if_c_iono_page_t iono{};
    l1if_c_constellation_get_iono(&iono);
    assert(!iono.is_valid);

    l1if_c_waas_geo_ephem_t sbas{};
    assert(!l1if_c_constellation_get_sbas_ephem(131, &sbas));
    assert(!sbas.is_valid && sbas.ura == 15U);

    l1if_c_almanac_t alm{};
    assert(!l1if_c_constellation_get_almanac(1, &alm));
    assert(!alm.is_valid && alm.health == 0xFFU);
    assert(l1if_c_constellation_get_almanac_count() == 0);

    l1if_c_constellation_reset();
    assert(l1if_c_constellation_get_almanac_count() == 0);
}

void test_gps_ephem_store() {
    l1if_c_constellation_reset();
    l1if_c_gps_ephem_t in{};
    in.prn = 7;
    in.is_valid = true;
    in.is_verified = true;
    in.week_number = 415U;
    in.toc = 201600U;
    in.toe = 201600U;
    in.af0 = -1.2e-4;
    in.af1 = 3.4e-12;
    in.ecc = 0.0085;
    in.sqrta = 5153.625;
    in.i0 = 0.95;
    in.omega0 = 1.25;
    in.omega = -0.75;
    in.m0 = 0.5;

    // NULL and out-of-range guards
    l1if_c_constellation_commit_ephem(7, nullptr);
    l1if_c_constellation_commit_ephem(0, &in);
    l1if_c_constellation_commit_ephem(33, &in);
    assert(!l1if_c_constellation_has_ephem(0));
    assert(!l1if_c_constellation_has_ephem(33));
    assert(!l1if_c_constellation_has_ephem(7));

    l1if_c_gps_ephem_t out{};
    out.prn = 99;
    assert(!l1if_c_constellation_get_ephem(7, nullptr));
    assert(!l1if_c_constellation_get_ephem(0, &out) && out.prn == 0);
    assert(!l1if_c_constellation_get_ephem(33, &out) && out.prn == 0);
    assert(!l1if_c_constellation_get_ephem(7, &out));

    // Boundary PRNs 1 and 32 plus PRN 7
    l1if_c_constellation_commit_ephem(1, &in);
    l1if_c_constellation_commit_ephem(7, &in);
    l1if_c_constellation_commit_ephem(32, &in);
    assert(l1if_c_constellation_has_ephem(1));
    assert(l1if_c_constellation_has_ephem(7));
    assert(l1if_c_constellation_has_ephem(32));
    assert(l1if_c_constellation_get_ephem(7, &out));
    assert(out.week_number == 415U && out.toe == 201600U && std::fabs(out.sqrta - 5153.625) < 1e-9);

    // Slot eviction via invalid ephemeris commit
    l1if_c_gps_ephem_t inv{};
    inv.is_valid = false;
    l1if_c_constellation_commit_ephem(7, &inv);
    assert(!l1if_c_constellation_has_ephem(7));
    assert(!l1if_c_constellation_get_ephem(7, &out));

    // Print helper: both invalid/missing PRN and valid PRN paths
    l1if_c_constellation_print_ephem_check(7);
    l1if_c_constellation_print_ephem_check(1);
}

void test_sbas_ephem_store() {
    l1if_c_constellation_reset();
    l1if_c_waas_geo_ephem_t in{};
    in.is_valid = true;
    in.toa = 3600U;
    in.ura = 2U;
    in.x = 42164000.0;
    in.y = -1500000.0;
    in.z = 25000.0;
    in.af0 = 1.5e-8;

    // NULL and out-of-range guards (< 120, > 158)
    l1if_c_constellation_commit_sbas_ephem(131, nullptr);
    l1if_c_constellation_commit_sbas_ephem(119, &in);
    l1if_c_constellation_commit_sbas_ephem(159, &in);
    assert(!l1if_c_constellation_has_sbas_ephem(119));
    assert(!l1if_c_constellation_has_sbas_ephem(159));
    assert(!l1if_c_constellation_has_sbas_ephem(131));

    l1if_c_waas_geo_ephem_t out{};
    assert(!l1if_c_constellation_get_sbas_ephem(131, nullptr));
    assert(!l1if_c_constellation_get_sbas_ephem(119, &out) && out.ura == 15U);
    assert(!l1if_c_constellation_get_sbas_ephem(159, &out) && out.ura == 15U);
    assert(!l1if_c_constellation_get_sbas_ephem(131, &out) && out.ura == 15U);

    // Boundary SBAS PRNs 120 and 158 plus nominal 131
    l1if_c_constellation_commit_sbas_ephem(120, &in);
    l1if_c_constellation_commit_sbas_ephem(131, &in);
    l1if_c_constellation_commit_sbas_ephem(158, &in);
    assert(l1if_c_constellation_has_sbas_ephem(120));
    assert(l1if_c_constellation_has_sbas_ephem(131));
    assert(l1if_c_constellation_has_sbas_ephem(158));
    assert(l1if_c_constellation_get_sbas_ephem(131, &out));
    assert(out.is_valid && out.toa == 3600U && out.ura == 2U && std::fabs(out.x - 42164000.0) < 1e-6);

    // Eviction
    l1if_c_waas_geo_ephem_t inv{};
    inv.is_valid = false;
    inv.ura = 15U;
    l1if_c_constellation_commit_sbas_ephem(131, &inv);
    assert(!l1if_c_constellation_has_sbas_ephem(131));
    assert(!l1if_c_constellation_get_sbas_ephem(131, &out) && out.ura == 15U);
}

void test_almanac_iono_utc_store() {
    l1if_c_constellation_reset();
    l1if_c_almanac_t a{};
    a.prn = 15;
    a.is_valid = true;
    a.health = 0x00U;
    a.toa = 40960U;
    a.week = 415U;
    a.sqrta = 5153.5;

    // Almanac guards
    assert(!l1if_c_constellation_commit_almanac(15, nullptr));
    assert(!l1if_c_constellation_commit_almanac(0, &a));
    assert(!l1if_c_constellation_commit_almanac(33, &a));
    assert(!l1if_c_constellation_has_almanac(0));
    assert(!l1if_c_constellation_has_almanac(33));
    assert(!l1if_c_constellation_has_almanac(15));

    l1if_c_almanac_t a_out{};
    assert(!l1if_c_constellation_get_almanac(15, nullptr));
    assert(!l1if_c_constellation_get_almanac(0, &a_out) && a_out.health == 0xFFU);
    assert(!l1if_c_constellation_get_almanac(33, &a_out) && a_out.health == 0xFFU);
    assert(!l1if_c_constellation_get_almanac(15, &a_out) && a_out.health == 0xFFU);

    // First commit returns true (is_new), duplicate commit returns false
    assert(l1if_c_constellation_commit_almanac(1, &a));
    assert(l1if_c_constellation_commit_almanac(15, &a));
    assert(!l1if_c_constellation_commit_almanac(15, &a));
    assert(l1if_c_constellation_commit_almanac(32, &a));
    assert(l1if_c_constellation_get_almanac_count() == 3);
    assert(l1if_c_constellation_has_almanac(15));
    assert(l1if_c_constellation_get_almanac(15, &a_out));
    assert(a_out.is_valid && a_out.toa == 40960U && a_out.health == 0x00U);

    // Evict one almanac slot and verify count drops
    l1if_c_almanac_t a_inv{};
    a_inv.is_valid = false;
    a_inv.health = 0xFFU;
    assert(!l1if_c_constellation_commit_almanac(15, &a_inv));
    assert(l1if_c_constellation_get_almanac_count() == 2);
    assert(!l1if_c_constellation_has_almanac(15));

    // Iono NULL guards, first vs repeat commit, and readback
    l1if_c_iono_page_t iono{};
    iono.is_valid = true;
    iono.alpha[0] = 1.5e-8;
    iono.beta[3] = -65536.0;
    assert(!l1if_c_constellation_commit_iono(nullptr));
    l1if_c_constellation_get_iono(nullptr);
    assert(l1if_c_constellation_commit_iono(&iono));
    assert(!l1if_c_constellation_commit_iono(&iono));
    l1if_c_iono_page_t iono_out{};
    l1if_c_constellation_get_iono(&iono_out);
    assert(iono_out.is_valid && std::fabs(iono_out.alpha[0] - 1.5e-8) < 1e-16);

    // UTC NULL guards, first vs repeat commit, and readback
    l1if_c_utc_page_t utc{};
    utc.is_valid = true;
    utc.a0 = -2.5e-9;
    utc.a1 = 1.0e-15;
    utc.tot = 147456;
    utc.wn_t = 415;
    utc.dt_ls = 18;
    utc.dt_lsf = 19;
    utc.wn_lsf = 420;
    utc.dn = 7;
    assert(!l1if_c_constellation_commit_utc(nullptr));
    l1if_c_constellation_get_utc(nullptr);
    assert(l1if_c_constellation_commit_utc(&utc));
    assert(!l1if_c_constellation_commit_utc(&utc));
    l1if_c_utc_page_t utc_out{};
    l1if_c_constellation_get_utc(&utc_out);
    assert(utc_out.is_valid && utc_out.dt_ls == 18 && utc_out.dt_lsf == 19 && utc_out.wn_lsf == 420);
}

void test_cpp_wrapper_roundtrip() {
    auto& cm = ConstellationManager::getInstance();
    cm.reset();

    Ephemeris e{};
    e.prn = 9;
    e.isValid = true;
    e.weekNumber = 416U;
    e.toe = 7200U;
    cm.commitEphemeris(9, e);
    assert(cm.hasValidEphemeris(9) && cm.getEphemeris(9).toe == 7200U);

    AlmanacEntry a{};
    a.prn = 9;
    a.isValid = true;
    a.health = 0U;
    a.toa = 8192U;
    assert(cm.commitAlmanac(9, a));
    assert(cm.getAlmanacCount() == 1 && cm.hasValidAlmanac(9) && cm.getAlmanac(9).toa == 8192U);

    IonoParams io{};
    io.isValid = true;
    io.alpha[1] = 2.0e-8;
    assert(cm.commitIono(io) && cm.getIono().isValid);

    UtcParams u{};
    u.isValid = true;
    u.dt_ls = 18;
    u.dt_lsf = 18;
    assert(cm.commitUtc(u) && cm.getUtc().isValid);
    cm.printEphemerisSanityCheck(9);
}

} // namespace

int main() {
    test_lazy_init_and_reset();
    test_gps_ephem_store();
    test_sbas_ephem_store();
    test_almanac_iono_utc_store();
    test_cpp_wrapper_roundtrip();

    std::printf("[PASS] test_constellation\n");
    return 0;
}
