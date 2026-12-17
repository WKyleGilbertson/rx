#pragma once
#include "Ephemeris.h"
#include "constellation_c.h"

class ConstellationManager {
public:
    static ConstellationManager &getInstance() {
        static ConstellationManager instance;
        return instance;
    }

    void reset() { l1if_c_constellation_reset(); }

    void commitEphemeris(int prn, const Ephemeris &e) {
        l1if_c_gps_ephem_t c{};
        c.prn = e.prn; c.is_valid = e.isValid; c.is_verified = e.isVerified;
        c.week_number = e.weekNumber; c.toc = e.toc;
        c.af0 = e.af0; c.af1 = e.af1; c.af2 = e.af2; c.tgd = e.tgd;
        c.toe = e.toe; c.ecc = e.ecc; c.sqrta = e.sqrta; c.m0 = e.m0;
        c.crs = e.crs; c.cuc = e.cuc; c.dn = e.dn; c.cus = e.cus;
        c.i0 = e.i0; c.omega0 = e.omega0; c.omega = e.omega;
        c.omega_dot = e.omegaDot; c.i_dot = e.iDot;
        c.cic = e.cic; c.cis = e.cis; c.crc = e.crc;
        l1if_c_constellation_commit_ephem(prn, &c);
    }

    bool hasValidEphemeris(int prn) { return l1if_c_constellation_has_ephem(prn); }

    Ephemeris getEphemeris(int prn) {
        l1if_c_gps_ephem_t c{};
        l1if_c_constellation_get_ephem(prn, &c);
        Ephemeris e{};
        e.prn = c.prn; e.isValid = c.is_valid; e.isVerified = c.is_verified;
        e.weekNumber = c.week_number; e.toc = c.toc;
        e.af0 = c.af0; e.af1 = c.af1; e.af2 = c.af2; e.tgd = c.tgd;
        e.toe = c.toe; e.ecc = c.ecc; e.sqrta = c.sqrta; e.m0 = c.m0;
        e.crs = c.crs; e.cuc = c.cuc; e.dn = c.dn; e.cus = c.cus;
        e.i0 = c.i0; e.omega0 = c.omega0; e.omega = c.omega;
        e.omegaDot = c.omega_dot; e.iDot = c.i_dot;
        e.cic = c.cic; e.cis = c.cis; e.crc = c.crc;
        return e;
    }

    bool commitAlmanac(int prn, const AlmanacEntry &a) {
        l1if_c_almanac_t c{};
        c.prn = a.prn; c.is_valid = a.isValid; c.health = a.health;
        c.toa = a.toa; c.week = a.week; c.ecc = a.ecc; c.i0 = a.i0;
        c.omega_dot = a.omegaDot; c.sqrta = a.sqrta; c.omega0 = a.omega0;
        c.omega = a.omega; c.m0 = a.m0; c.af0 = a.af0; c.af1 = a.af1;
        return l1if_c_constellation_commit_almanac(prn, &c);
    }

    int getAlmanacCount() { return l1if_c_constellation_get_almanac_count(); }

    bool hasValidAlmanac(int prn) { return l1if_c_constellation_has_almanac(prn); }

    AlmanacEntry getAlmanac(int prn) {
        l1if_c_almanac_t c{};
        l1if_c_constellation_get_almanac(prn, &c);
        AlmanacEntry a{};
        a.prn = c.prn; a.isValid = c.is_valid; a.health = c.health;
        a.toa = c.toa; a.week = c.week; a.ecc = c.ecc; a.i0 = c.i0;
        a.omegaDot = c.omega_dot; a.sqrta = c.sqrta; a.omega0 = c.omega0;
        a.omega = c.omega; a.m0 = c.m0; a.af0 = c.af0; a.af1 = c.af1;
        return a;
    }

    bool commitIono(const IonoParams &iono) {
        l1if_c_iono_page_t c{};
        c.is_valid = iono.isValid;
        for (int i = 0; i < 4; ++i) { c.alpha[i] = iono.alpha[i]; c.beta[i] = iono.beta[i]; }
        return l1if_c_constellation_commit_iono(&c);
    }

    IonoParams getIono() {
        l1if_c_iono_page_t c{};
        l1if_c_constellation_get_iono(&c);
        IonoParams out{};
        out.isValid = c.is_valid;
        for (int i = 0; i < 4; ++i) { out.alpha[i] = c.alpha[i]; out.beta[i] = c.beta[i]; }
        return out;
    }

    bool commitUtc(const UtcParams &u) {
        l1if_c_utc_page_t c{};
        c.is_valid = u.isValid; c.a0 = u.A0; c.a1 = u.A1;
        c.tot = u.tot; c.wn_t = u.WNt; c.dt_ls = u.dt_ls;
        c.dt_lsf = u.dt_lsf; c.wn_lsf = u.wn_lsf; c.dn = u.dn;
        return l1if_c_constellation_commit_utc(&c);
    }

    UtcParams getUtc() {
        l1if_c_utc_page_t c{};
        l1if_c_constellation_get_utc(&c);
        UtcParams out{};
        out.isValid = c.is_valid; out.A0 = c.a0; out.A1 = c.a1;
        out.tot = c.tot; out.WNt = c.wn_t; out.dt_ls = c.dt_ls;
        out.dt_lsf = c.dt_lsf; out.wn_lsf = c.wn_lsf; out.dn = c.dn;
        return out;
    }

    void printEphemerisSanityCheck(int prn) {
        l1if_c_constellation_print_ephem_check(prn);
    }

private:
    ConstellationManager() = default;
};
