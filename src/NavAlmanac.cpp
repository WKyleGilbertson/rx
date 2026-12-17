#include "NavDecoder.h"
#include "ConstellationManager.hpp"
#include "EepromStorage.hpp"
#include "nav_almanac_c.h"
#include <cstdio>

void NavDecoder::decode_almanac_iono_utc() {
    uint8_t data_id = (uint8_t)((_c_dec.subframe_words[2] >> 22) & 0x03U);
    uint8_t sv_id   = (uint8_t)((_c_dec.subframe_words[2] >> 16) & 0x3FU);
    uint32_t wk     = _c_dec.staging_eph.week_number ? _c_dec.staging_eph.week_number
                                                     : _c_dec.ephemeris.week_number;

    l1if_c_almanac_t c_alm{};
    if (l1if_c_decode_almanac_word(_c_dec.subframe_words, wk, &c_alm) && c_alm.is_valid) {
        AlmanacEntry alm{};
        alm.prn      = c_alm.prn;
        alm.isValid  = true;
        alm.health   = c_alm.health;
        alm.toa      = c_alm.toa;
        alm.week     = c_alm.week;
        alm.ecc      = c_alm.ecc;
        alm.i0       = c_alm.i0;
        alm.omegaDot = c_alm.omega_dot;
        alm.sqrta    = c_alm.sqrta;
        alm.omega0   = c_alm.omega0;
        alm.omega    = c_alm.omega;
        alm.m0       = c_alm.m0;
        alm.af0      = c_alm.af0;
        alm.af1      = c_alm.af1;

        if (ConstellationManager::getInstance().commitAlmanac(alm.prn, alm)) {
            int total = ConstellationManager::getInstance().getAlmanacCount();
            printf("[ALM] Decoded Almanac for PRN %02d (via PRN %02d) | Toa:%u Health:0x%02X | Collected: %d/32\n",
                   alm.prn, _c_dec.prn, alm.toa, alm.health, total);
        }
    } else if (data_id == 1U && sv_id == 56U) {
        l1if_c_iono_page_t c_iono{};
        l1if_c_utc_page_t c_utc{};
        l1if_c_decode_iono_utc_words(_c_dec.subframe_words, &c_iono, &c_utc);

        IonoParams iono{};
        iono.isValid = c_iono.is_valid;
        for (int i = 0; i < 4; ++i) {
            iono.alpha[i] = c_iono.alpha[i];
            iono.beta[i]  = c_iono.beta[i];
        }

        UtcParams utc{};
        utc.isValid = c_utc.is_valid;
        utc.A0      = c_utc.a0;
        utc.A1      = c_utc.a1;
        utc.tot     = c_utc.tot;
        utc.WNt     = c_utc.wn_t;
        utc.dt_ls   = c_utc.dt_ls;
        utc.dt_lsf  = c_utc.dt_lsf;
        utc.wn_lsf  = c_utc.wn_lsf;
        utc.dn      = c_utc.dn;

        ConstellationManager::getInstance().commitUtc(utc);
        if (EepromStorage::writes_enabled()) {
            EepromStorage::getInstance().queue_subframe(_c_dec.prn, 4, 18, _c_dec.subframe_words);
        }
        if (ConstellationManager::getInstance().commitIono(iono)) {
            printf("[IONO] Decoded Klobuchar Iono & UTC (via PRN %02d): a0=%.2e b0=%.2e dTls=%ds\n",
                   _c_dec.prn, iono.alpha[0], iono.beta[0], (int)utc.dt_ls);
        }
    }
}
