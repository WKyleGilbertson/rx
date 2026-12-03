#include "NavDecoder.h"
#include "ConstellationManager.hpp"
#include "EepromStorage.hpp"
#include <cmath>
#include <cstdio>

void NavDecoder::decode_almanac_iono_utc() {
    const double GPS_PI = 3.1415926535898;
    uint8_t data_id = (uint8_t)((_subframeWords[2] >> 22) & 0x03U);
    uint8_t sv_id   = (uint8_t)((_subframeWords[2] >> 16) & 0x3FU);

    // 1. Almanac Orbit & Clock Page for PRNs 1..32 (Data ID = 1)
    if (data_id == 1 && sv_id >= 1 && sv_id <= 32) {
        AlmanacEntry alm = {};
        alm.prn      = (int)sv_id;
        alm.ecc      = (double)(_subframeWords[2] & 0xFFFFU) * pow(2, -21);
        alm.toa      = ((_subframeWords[3] >> 16) & 0xFFU) * 4096U;
        double d_i   = (double)extend_sign(_subframeWords[3] & 0xFFFFU, 16) * pow(2, -19) * GPS_PI;
        alm.i0       = (0.30 * GPS_PI) + d_i;
        alm.omegaDot = (double)extend_sign((_subframeWords[4] >> 8) & 0xFFFFU, 16) * pow(2, -38) * GPS_PI;
        alm.health   = (uint8_t)(_subframeWords[4] & 0xFFU);
        alm.sqrta    = (double)(_subframeWords[5] & 0xFFFFFFU) * pow(2, -11);
        alm.omega0   = (double)extend_sign(_subframeWords[6] & 0xFFFFFFU, 24) * pow(2, -23) * GPS_PI;
        alm.omega    = (double)extend_sign(_subframeWords[7] & 0xFFFFFFU, 24) * pow(2, -23) * GPS_PI;
        alm.m0       = (double)extend_sign(_subframeWords[8] & 0xFFFFFFU, 24) * pow(2, -23) * GPS_PI;

        uint32_t af0_msb = (_subframeWords[9] >> 16) & 0xFFU;
        uint32_t af0_lsb = (_subframeWords[9] >> 2)  & 0x07U;
        uint32_t af0_raw = (af0_msb << 3) | af0_lsb;
        uint32_t af1_raw = (_subframeWords[9] >> 5)  & 0x7FFU;

        alm.af0  = (double)extend_sign(af0_raw, 11) * pow(2, -20);
        alm.af1  = (double)extend_sign(af1_raw, 11) * pow(2, -38);
        alm.week = _staging_eph.weekNumber ? _staging_eph.weekNumber : _ephemeris.weekNumber;

        if (alm.sqrta > 2500.0 && alm.sqrta < 7000.0) {
            alm.isValid = true;
            if (ConstellationManager::getInstance().commitAlmanac(alm.prn, alm)) {
                int total = ConstellationManager::getInstance().getAlmanacCount();
                printf("[ALM] Decoded Almanac for PRN %02d (via PRN %02d) | Toa:%u Health:0x%02X | Collected: %d/32\n",
                       alm.prn, _prn, alm.toa, alm.health, total);
            }
        }
    }
    // 2. Subframe 4 Page 18 (SV_ID = 56): Ionospheric Klobuchar & UTC Parameters
    else if (data_id == 1 && sv_id == 56) {
        IonoParams iono = {};
        iono.alpha[0] = (double)extend_sign((_subframeWords[2] >> 8) & 0xFFU, 8)  * pow(2, -30);
        iono.alpha[1] = (double)extend_sign(_subframeWords[2] & 0xFFU, 8)         * pow(2, -27);
        iono.alpha[2] = (double)extend_sign((_subframeWords[3] >> 16) & 0xFFU, 8) * pow(2, -24);
        iono.alpha[3] = (double)extend_sign((_subframeWords[3] >> 8) & 0xFFU, 8)  * pow(2, -24);

        iono.beta[0]  = (double)extend_sign(_subframeWords[3] & 0xFFU, 8)         * pow(2, 11);
        iono.beta[1]  = (double)extend_sign((_subframeWords[4] >> 16) & 0xFFU, 8) * pow(2, 14);
        iono.beta[2]  = (double)extend_sign((_subframeWords[4] >> 8) & 0xFFU, 8)  * pow(2, 16);
        iono.beta[3]  = (double)extend_sign(_subframeWords[4] & 0xFFU, 8)         * pow(2, 16);
        iono.isValid  = true;

        UtcParams utc = {};
        utc.A1 = (double)extend_sign(_subframeWords[5] & 0xFFFFFFU, 24) * pow(2, -50);

        uint32_t a0_msb = _subframeWords[6] & 0xFFFFFFU;
        uint32_t a0_lsb = (_subframeWords[7] >> 16) & 0xFFU;
        uint32_t a0_raw = (a0_msb << 8) | a0_lsb;
        utc.A0 = (double)extend_sign(a0_raw, 32) * pow(2, -30);

        utc.tot    = ((_subframeWords[7] >> 8) & 0xFFU) * 4096;
        utc.WNt    = _subframeWords[7] & 0xFFU;
        utc.dt_ls  = (int8_t)extend_sign((_subframeWords[8] >> 16) & 0xFFU, 8);
        utc.wn_lsf = (_subframeWords[8] >> 8) & 0xFFU;
        utc.dn     = _subframeWords[8] & 0xFFU;
        utc.dt_lsf = (int8_t)extend_sign((_subframeWords[9] >> 16) & 0xFFU, 8);
        utc.isValid = true;
        ConstellationManager::getInstance().commitUtc(utc);

        EepromStorage::getInstance().queue_subframe(_prn, 4, 18, _subframeWords);

        if (ConstellationManager::getInstance().commitIono(iono)) {
            printf("[IONO] Decoded Klobuchar Iono & UTC (via PRN %02d): a0=%.2e b0=%.2e dTls=%ds\n",
                   _prn, iono.alpha[0], iono.beta[0], (int)utc.dt_ls);
        }
    }
}
