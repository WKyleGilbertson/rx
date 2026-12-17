#include "NavDecoder.h"
#include "EepromStorage.hpp"
#include <cstdio>

namespace {

l1if_c_gps_ephem_t to_c_ephem(const Ephemeris& e) {
    l1if_c_gps_ephem_t out{};
    out.prn = e.prn;
    out.is_valid = e.isValid;
    out.is_verified = e.isVerified;
    out.week_number = e.weekNumber;
    out.toc = e.toc;
    out.af0 = e.af0;
    out.af1 = e.af1;
    out.af2 = e.af2;
    out.tgd = e.tgd;
    out.toe = e.toe;
    out.ecc = e.ecc;
    out.sqrta = e.sqrta;
    out.m0 = e.m0;
    out.crs = e.crs;
    out.cuc = e.cuc;
    out.dn = e.dn;
    out.cus = e.cus;
    out.i0 = e.i0;
    out.omega0 = e.omega0;
    out.omega = e.omega;
    out.omega_dot = e.omegaDot;
    out.i_dot = e.iDot;
    out.cic = e.cic;
    out.cis = e.cis;
    out.crc = e.crc;
    return out;
}

Ephemeris from_c_ephem(const l1if_c_gps_ephem_t& c) {
    Ephemeris out{};
    out.prn = c.prn;
    out.isValid = c.is_valid;
    out.isVerified = c.is_verified;
    out.weekNumber = c.week_number;
    out.toc = c.toc;
    out.af0 = c.af0;
    out.af1 = c.af1;
    out.af2 = c.af2;
    out.tgd = c.tgd;
    out.toe = c.toe;
    out.ecc = c.ecc;
    out.sqrta = c.sqrta;
    out.m0 = c.m0;
    out.crs = c.crs;
    out.cuc = c.cuc;
    out.dn = c.dn;
    out.cus = c.cus;
    out.i0 = c.i0;
    out.omega0 = c.omega0;
    out.omega = c.omega;
    out.omegaDot = c.omega_dot;
    out.iDot = c.i_dot;
    out.cic = c.cic;
    out.cis = c.cis;
    out.crc = c.crc;
    return out;
}

} // namespace

NavDecoder::NavDecoder(int prn) {
    l1if_c_nav_decoder_init(&_c_dec, prn);
    sync_ephemeris_from_c();
}

void NavDecoder::sync_ephemeris_from_c() {
    _ephemeris = from_c_ephem(_c_dec.ephemeris);
}

void NavDecoder::log_ephemeris_event(l1if_c_eph_event_t ev) const {
    if (ev == L1IF_C_EPH_EVENT_NONE) return;
    const char* action = (ev == L1IF_C_EPH_EVENT_FIRST_LOCK)
                             ? "decoded"
                             : ((ev == L1IF_C_EPH_EVENT_IODE_REFRESHED) ? "IODE refreshed"
                                                                        : "cross-checked");
    printf("\n[NAV] PRN %02d | Ephemeris %s (%s)! Week: %u | Toc: %u | Toe: %u\n",
           _c_dec.prn,
           action,
           _ephemeris.isVerified ? "DO-229 VERIFIED" : "PROVISIONAL",
           _ephemeris.weekNumber, _ephemeris.toc, _ephemeris.toe);
}

void NavDecoder::clear_ephemeris() {
    l1if_c_nav_decoder_clear_ephemeris(&_c_dec);
    sync_ephemeris_from_c();
}

void NavDecoder::inject_ephemeris(const Ephemeris& eph) {
    l1if_c_gps_ephem_t c_eph = to_c_ephem(eph);
    l1if_c_nav_decoder_inject_ephemeris(&_c_dec, &c_eph);
    sync_ephemeris_from_c();
}

void NavDecoder::ingest_stored_subframe(int subframeID, const uint32_t words[10]) {
    bool need_alm = false;
    l1if_c_eph_event_t eph_ev = L1IF_C_EPH_EVENT_NONE;
    l1if_c_nav_decoder_ingest_stored_subframe(&_c_dec, subframeID, words, &need_alm, &eph_ev);
    sync_ephemeris_from_c();
    if (need_alm) {
        decode_almanac_iono_utc();
    }
    log_ephemeris_event(eph_ev);
}

void NavDecoder::process_bit(int8_t bit) {
    l1if_c_nav_step_result_t res{};
    l1if_c_nav_decoder_process_bit(&_c_dec, bit, &res);

    if (res.sync_locked_now) {
        printf("[NAV] PRN %02d | Subframe Sync LOCKED! SF:%d TOW:%u (%s)\n",
               _c_dec.prn, res.subframe_id, res.tow, _c_dec.is_inverted ? "INV" : "NORM");
    }

    if (res.subframe_completed) {
        if (EepromStorage::writes_enabled()) {
            EepromStorage::getInstance().queue_subframe(
                _c_dec.prn, res.subframe_id, res.page_id, _c_dec.subframe_words);
        }
        if (_raw_frame_cb) {
            uint8_t raw[30];
            l1if_c_nav_pack_raw_subframe(_c_dec.subframe_words, raw);
            _raw_frame_cb(static_cast<uint8_t>(_c_dec.prn), 30U, res.subframe_start_tow, raw);
        }
        printf("[NAV] PRN %02d | Completed Subframe %d (TOW: %u)\n",
               _c_dec.prn, res.subframe_id, res.tow);
        sync_ephemeris_from_c();
        if (res.need_almanac_decode) {
            decode_almanac_iono_utc();
        }
        log_ephemeris_event(res.eph_event);
    }
}
