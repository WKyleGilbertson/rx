#include "NavDecoder.h"
#include "ConstellationManager.hpp"
#include "EepromStorage.hpp"
#include <cmath>
#include <cstdio>
#include <string>
#include <algorithm>

NavDecoder::NavDecoder(int prn) : _prn(prn) {
    _shiftReg64 = 0;
    _shiftReg = 0;
    _frameSync = false;
    _isInverted = false;
    _subframeBitIdx = 0;
    _wordCounter = 0;
    _parityFailCount = 0;
    _parityPassCount = 0;
    _d29Star = 0;
    _d30Star = 0;
    _tow = 0;
    _currentSubframeStartTow = 0.0;
    _subframeID = 0;
   _hasSF1 = false;
    _hasSF2 = false;
    _hasSF3 = false;
    _ephemeris = {};
    _ephemeris.prn = prn;
    _ephemeris.isValid = false;
    _staging_eph = {};
    _staging_eph.prn = prn;
    _iode1 = 0xFF;
    _iode2 = 0xFE;
    _iode3 = 0xFD;
    
    std::fill(std::begin(_subframeWords), std::end(_subframeWords), 0);
}

int32_t NavDecoder::extend_sign(uint32_t val, int bits) {
    if (val & (1U << (bits - 1))) {
        return (int32_t)(val | (~0U << bits));
    }
    return (int32_t)val;
}

void NavDecoder::process_bit(int8_t bit) {
    uint32_t rawBit = (bit > 0) ? 1 : 0;

    // _shiftReg64 always stores raw (un-inverted) bits for clean 62-bit TLM+HOW sliding search
    _shiftReg64 = (_shiftReg64 << 1) | rawBit;

    if (!_frameSync) {
        // Sliding 62-bit window: [prev_d29, prev_d30 (2b)] [Word 1 TLM (30b)] [Word 2 HOW (30b)]
        uint32_t w1_raw = (uint32_t)((_shiftReg64 >> 30) & 0x3FFFFFFFULL);
        uint32_t w2_raw = (uint32_t)(_shiftReg64 & 0x3FFFFFFFULL);
        int prev_d29 = (int)((_shiftReg64 >> 61) & 1ULL);
        int prev_d30 = (int)((_shiftReg64 >> 60) & 1ULL);

        // Check both normal (inv=0) and inverted (inv=1) BPSK polarities
        for (int inv = 0; inv <= 1; ++inv) {
            uint32_t mask = inv ? 0x3FFFFFFFU : 0U;
            uint32_t w1 = w1_raw ^ mask;
            uint32_t w2 = w2_raw ^ mask;
            int d29_0 = prev_d29 ^ inv;
            int d30_0 = prev_d30 ^ inv;

            uint32_t w1_data = (d30_0 ? (~w1 >> 6) : (w1 >> 6)) & 0xFFFFFFU;
            uint8_t preamble = (uint8_t)((w1_data >> 16) & 0xFFU);
            if (preamble != 0x8B) continue;

            if (!is_parity_valid(w1, d29_0, d30_0)) continue;

            int w1_d29 = (int)((w1 >> 1) & 1U);
            int w1_d30 = (int)(w1 & 1U);

            if (!is_parity_valid(w2, w1_d29, w1_d30)) continue;

            // Verify Word 2 (HOW) Subframe ID is 1..5 and last 2 bits (d29, d30) are 00
            int w2_d29 = (int)((w2 >> 1) & 1U);
            int w2_d30 = (int)(w2 & 1U);
            if (w2_d29 != 0 || w2_d30 != 0) continue;

            uint32_t w2_data = (w1_d30 ? (~w2 >> 6) : (w2 >> 6)) & 0xFFFFFFU;
            int sf_id = (int)((w2_data >> 2) & 0x07U);
            if (sf_id < 1 || sf_id > 5) continue;

            // TRUE SUBFRAME SYNC LOCKED!
            _isInverted = (inv == 1);
            _frameSync = true;
            _subframeWords[0] = w1_data;
            _subframeWords[1] = w2_data;
            _tow = ((w2_data >> 7) & 0x1FFFFU) * 6;
            _currentSubframeStartTow = (double)_tow - 6.0;
            _subframeID = sf_id;
            _d29Star = w2_d29;
            _d30Star = w2_d30;
            _wordCounter = 2;
            _subframeBitIdx = 0;
            _parityPassCount += 2;
            _parityFailCount = 0;

            printf("[NAV] PRN %02d | Subframe Sync LOCKED! SF:%d TOW:%u (%s)\n",
                   _prn, _subframeID, _tow, _isInverted ? "INV" : "NORM");
            break;
        }
    } else {
        uint32_t bVal = _isInverted ? !rawBit : rawBit;
        _shiftReg = ((_shiftReg << 1) | bVal) & 0x3FFFFFFFU;
        _subframeBitIdx++;

        if (_subframeBitIdx >= 30) {
            _subframeBitIdx = 0;
            _wordCounter++; // Advances 3..10, then wraps to 1

            if (!handle_word(_wordCounter)) {
                if (!_frameSync) _wordCounter = 0;
            } else {
                if (_wordCounter == 10) {
                    _wordCounter = 0;
                    _currentSubframeStartTow += 6.0;
                }
            }
        }
    }
}

bool NavDecoder::handle_word(int wordNum) {
    bool valid = is_parity_valid(_shiftReg, _d29Star, _d30Star);

    // Test opposite polarity in case of a 180-deg Costas PLL phase slip
    if (!valid) {
        uint32_t invertedWord = (~_shiftReg) & 0x3FFFFFFFU;
        if (is_parity_valid(invertedWord, !_d29Star, !_d30Star)) {
            _isInverted = !_isInverted;
            _d30Star = !_d30Star;
            _d29Star = !_d29Star;
            _shiftReg = invertedWord;
            valid = true;
        }
    }

    if (!valid) {
        _parityFailCount++;
        if (_parityFailCount >= 3) {
            _frameSync = false;
        }
        return false;
    }

    _parityPassCount++;

    // IS-GPS-200: If previous word's D30* was 1, data bits D1..D24 are inverted!
    uint32_t rawData24 = (_shiftReg >> 6) & 0xFFFFFFU;
    uint32_t dataBits = _d30Star ? (~rawData24 & 0xFFFFFFU) : rawData24;

    if (wordNum >= 1 && wordNum <= 10) {
        _subframeWords[wordNum - 1] = dataBits;
    }

    if (wordNum == 1) {
        uint8_t preamble = (uint8_t)((dataBits >> 16) & 0xFFU);
        if (preamble != 0x8B) {
            _frameSync = false;
            return false;
        }
    } else if (wordNum == 2) {
        uint32_t rawTOW = (dataBits >> 7) & 0x1FFFFU;
        _tow = rawTOW * 6;
        _currentSubframeStartTow = (double)_tow - 6.0;
        _subframeID = (int)((dataBits >> 2) & 0x07U);
        if (_subframeID < 1 || _subframeID > 5) {
            _frameSync = false;
            return false;
        }
    } else if (wordNum == 10) {
        // --- ADDED EEPROM STORAGE PATCH HERE ---
        int page_id = 0;
        if (_subframeID == 4 || _subframeID == 5) {
            page_id = (int)((_subframeWords[2] >> 16) & 0x3FU);
            if (_subframeID == 4 && page_id == 56) page_id = 25; // Map Iono page into slot 25
        }
        
        // Asynchronously save this fully validated subframe to NVRAM
        EepromStorage::getInstance().queue_subframe(_prn, _subframeID, page_id, _subframeWords);
        // ---------------------------------------

        printf("[NAV] PRN %02d | Completed Subframe %d (TOW: %u)\n", _prn, _subframeID, _tow);
        decode_subframe(_subframeID);
    }

    _d29Star = (int)((_shiftReg >> 1) & 1U);
    _d30Star = (int)(_shiftReg & 1U);

    return true;
}

bool NavDecoder::is_parity_valid(uint32_t word, int lastD29, int lastD30) {
    uint32_t d[31];
    for (int i = 1; i <= 30; ++i) {
        d[i] = (word >> (30 - i)) & 1U;
    }

    uint32_t D[25];
    for (int i = 1; i <= 24; ++i) {
        D[i] = d[i] ^ (uint32_t)lastD30;
    }

    uint32_t p1 = lastD29 ^ D[1] ^ D[2] ^ D[3] ^ D[5] ^ D[6] ^ D[10] ^ D[11] ^ D[12] ^ D[13] ^ D[14] ^ D[17] ^ D[18] ^ D[20] ^ D[23];
    uint32_t p2 = lastD30 ^ D[2] ^ D[3] ^ D[4] ^ D[6] ^ D[7] ^ D[11] ^ D[12] ^ D[13] ^ D[14] ^ D[15] ^ D[18] ^ D[19] ^ D[21] ^ D[24];
    uint32_t p3 = lastD29 ^ D[1] ^ D[3] ^ D[4] ^ D[5] ^ D[7] ^ D[8] ^ D[12] ^ D[13] ^ D[14] ^ D[15] ^ D[16] ^ D[19] ^ D[20] ^ D[22];
    uint32_t p4 = lastD30 ^ D[2] ^ D[4] ^ D[5] ^ D[6] ^ D[8] ^ D[9] ^ D[13] ^ D[14] ^ D[15] ^ D[16] ^ D[17] ^ D[20] ^ D[21] ^ D[23];
    uint32_t p5 = lastD30 ^ D[1] ^ D[3] ^ D[5] ^ D[6] ^ D[7] ^ D[9] ^ D[10] ^ D[14] ^ D[15] ^ D[16] ^ D[17] ^ D[18] ^ D[21] ^ D[22] ^ D[24];
    uint32_t p6 = lastD29 ^ D[3] ^ D[5] ^ D[6] ^ D[8] ^ D[9] ^ D[10] ^ D[11] ^ D[13] ^ D[15] ^ D[19] ^ D[22] ^ D[23] ^ D[24];

    return (p1 == d[25] && p2 == d[26] && p3 == d[27] && p4 == d[28] && p5 == d[29] && p6 == d[30]);
}

void NavDecoder::decode_subframe(int subframeID) {
    const double GPS_PI = 3.1415926535898;
    uint32_t prev_toe = _ephemeris.toe;

    if (subframeID == 1) {
        _iode1 = (uint8_t)((_subframeWords[7] >> 16) & 0xFFU);
        _staging_eph.weekNumber = (_subframeWords[2] >> 14) & 0x3FF;
        _staging_eph.toc = (_subframeWords[7] & 0xFFFF) * 16;
        _staging_eph.af2 = extend_sign((_subframeWords[8] >> 16) & 0xFF, 8) * pow(2, -55);
        _staging_eph.af1 = extend_sign(_subframeWords[8] & 0xFFFF, 16) * pow(2, -43);
        _staging_eph.af0 = extend_sign((_subframeWords[9] >> 2) & 0x3FFFFF, 22) * pow(2, -31);
        _staging_eph.tgd = extend_sign(_subframeWords[6] & 0xFF, 8) * pow(2, -31);
        _hasSF1 = true;
    }
    else if (subframeID == 2) {
        _iode2 = (uint8_t)((_subframeWords[2] >> 16) & 0xFFU);
        _staging_eph.crs = extend_sign(_subframeWords[2] & 0xFFFF, 16) * pow(2, -5);
        _staging_eph.dn = extend_sign(_subframeWords[3] >> 8, 16) * pow(2, -43) * GPS_PI;
        uint32_t m0_raw = ((_subframeWords[3] & 0xFF) << 24) | _subframeWords[4];
        _staging_eph.m0 = extend_sign(m0_raw, 32) * pow(2, -31) * GPS_PI;
        _staging_eph.cuc = extend_sign(_subframeWords[5] >> 8, 16) * pow(2, -29);
        uint32_t e_raw = ((_subframeWords[5] & 0xFF) << 24) | _subframeWords[6];
        _staging_eph.ecc = e_raw * pow(2, -33);
        _staging_eph.cus = extend_sign(_subframeWords[7] >> 8, 16) * pow(2, -29);
        uint32_t sqrta_raw = ((_subframeWords[7] & 0xFF) << 24) | _subframeWords[8];
        _staging_eph.sqrta = sqrta_raw * pow(2, -19);
        _staging_eph.toe = ((_subframeWords[9] >> 8) & 0xFFFF) * 16;
        _hasSF2 = true;
    }
    else if (subframeID == 3) {
        _staging_eph.cic = extend_sign(_subframeWords[2] >> 8, 16) * pow(2, -29);
        uint32_t omega0_raw = ((_subframeWords[2] & 0xFF) << 24) | _subframeWords[3];
        _staging_eph.omega0 = extend_sign(omega0_raw, 32) * pow(2, -31) * GPS_PI;
        _staging_eph.cis = extend_sign(_subframeWords[4] >> 8, 16) * pow(2, -29);
        uint32_t i0_raw = ((_subframeWords[4] & 0xFF) << 24) | _subframeWords[5];
        _staging_eph.i0 = extend_sign(i0_raw, 32) * pow(2, -31) * GPS_PI;
        _staging_eph.crc = extend_sign(_subframeWords[6] >> 8, 16) * pow(2, -5);
        uint32_t omega_raw = ((_subframeWords[6] & 0xFF) << 24) | (_subframeWords[7] & 0xFFFFFF);
        _staging_eph.omega = extend_sign(omega_raw, 32) * pow(2, -31) * GPS_PI;
        _staging_eph.omegaDot = extend_sign(_subframeWords[8], 24) * pow(2, -43) * GPS_PI;
        _iode3 = (uint8_t)((_subframeWords[9] >> 16) & 0xFFU);
        _staging_eph.iDot = extend_sign((_subframeWords[9] >> 2) & 0x3FFF, 14) * pow(2, -43) * GPS_PI;
        _hasSF3 = true;
    }
    else if (subframeID == 4 || subframeID == 5) {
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
        // 2. Subframe 4 Page 18 (SV_ID = 56): Ionospheric Klobuchar Parameters
        else if (data_id == 1 && sv_id == 56) {
            IonoParams iono = {};
            iono.alpha[0] = (double)extend_sign((_subframeWords[2] >> 8) & 0xFFU, 8) * pow(2, -30);
            iono.alpha[1] = (double)extend_sign(_subframeWords[2] & 0xFFU, 8)        * pow(2, -27);
            iono.alpha[2] = (double)extend_sign((_subframeWords[3] >> 16) & 0xFFU, 8)* pow(2, -24);
            iono.alpha[3] = (double)extend_sign((_subframeWords[3] >> 8) & 0xFFU, 8) * pow(2, -24);

            iono.beta[0]  = (double)extend_sign(_subframeWords[3] & 0xFFU, 8)        * pow(2, 11);
            iono.beta[1]  = (double)extend_sign((_subframeWords[4] >> 16) & 0xFFU, 8)* pow(2, 14);
            iono.beta[2]  = (double)extend_sign((_subframeWords[4] >> 8) & 0xFFU, 8) * pow(2, 16);
            iono.beta[3]  = (double)extend_sign(_subframeWords[4] & 0xFFU, 8)        * pow(2, 16);
            iono.isValid  = true;
            // --- DECODE UTC PARAMETERS (IS-GPS-200 Section 20.3.3.5.2.4) ---
            UtcParams utc = {};
            utc.A1 = (double)extend_sign(_subframeWords[5] & 0xFFFFFFU, 24) * pow(2, -50);
            
            uint32_t a0_msb = _subframeWords[6] & 0xFFFFFFU;
            uint32_t a0_lsb = (_subframeWords[7] >> 16) & 0xFFU;
            uint32_t a0_raw = (a0_msb << 8) | a0_lsb;
            utc.A0 = (double)extend_sign(a0_raw, 32) * pow(2, -30);
            
            utc.tot = ((_subframeWords[7] >> 8) & 0xFFU) * 4096;
            utc.WNt = _subframeWords[7] & 0xFFU;
            
            utc.dt_ls  = (int8_t)extend_sign((_subframeWords[8] >> 16) & 0xFFU, 8);
            utc.wn_lsf = (_subframeWords[8] >> 8) & 0xFFU;
            utc.dn     = _subframeWords[8] & 0xFFU;
            utc.dt_lsf = (int8_t)extend_sign((_subframeWords[9] >> 16) & 0xFFU, 8);
            utc.isValid = true;
            ConstellationManager::getInstance().commitUtc(utc);
            // ---------------------------------------------------------------
            
            // Queue Subframe 4, Page 18 to be written to EEPROM
            EepromStorage::getInstance().queue_subframe(_prn, 4, 18, _subframeWords);
            
            if (ConstellationManager::getInstance().commitIono(iono)) {
                printf("[IONO] Decoded Klobuchar Iono & UTC (via PRN %02d): a0=%.2e b0=%.2e dTls=%ds\n",
                       _prn, iono.alpha[0], iono.beta[0], (int)utc.dt_ls);

            }
        }
    }

    if (_hasSF1 && _hasSF2 && _hasSF3 && (_iode1 == _iode2) && (_iode2 == _iode3)) {
        bool first_lock = !_ephemeris.isValid;
        bool updated_toe = (_ephemeris.isValid && prev_toe != 0 && _staging_eph.toe != prev_toe);
        bool matches_prior = (_ephemeris.isValid &&
                              _ephemeris.toe == _staging_eph.toe &&
                              std::fabs(_ephemeris.sqrta - _staging_eph.sqrta) < 1e-4 &&
                              std::fabs(_ephemeris.af0 - _staging_eph.af0) < 1e-7);
        bool was_verified = _ephemeris.isVerified;
        _ephemeris = _staging_eph;
        _ephemeris.prn = _prn;
        _ephemeris.isValid = true;
        _ephemeris.isVerified = matches_prior || was_verified;

        // Keep _hasSF1..3 true so UI shows '123'; only verify when a distinct subframe TOW arrives
        if (first_lock && !was_verified) {
            _ephemeris.isVerified = false;
        }

        if (first_lock || updated_toe || (!was_verified && _ephemeris.isVerified)) {
            printf("\n[NAV] PRN %02d | Ephemeris %s (%s)! Week: %u | Toc: %u | Toe: %u\n",
                   _prn,
                   first_lock ? "decoded" : (updated_toe ? "IODE refreshed" : "cross-checked"),
                   _ephemeris.isVerified ? "DO-229 VERIFIED" : "PROVISIONAL",
                   _ephemeris.weekNumber, _ephemeris.toc, _ephemeris.toe);
        }
    }
}