#include "nav_almanac_c.h"
#include <math.h>

#define L1IF_GPS_PI 3.1415926535898

int32_t l1if_c_extend_sign(uint32_t val, int bits) {
    if (bits <= 0 || bits >= 32) return (int32_t)val;
    uint32_t sign_bit = 1U << (bits - 1);
    if (val & sign_bit) {
        uint32_t mask = (~0U) << bits;
        return (int32_t)(val | mask);
    }
    return (int32_t)val;
}

bool l1if_c_decode_almanac_word(const uint32_t sf_words[10],
                                uint32_t fallback_week,
                                l1if_c_almanac_t *out) {
    if (!sf_words || !out) return false;
    uint8_t data_id = (uint8_t)((sf_words[2] >> 22) & 0x03U);
    uint8_t sv_id   = (uint8_t)((sf_words[2] >> 16) & 0x3FU);
    if (data_id != 1U || sv_id < 1U || sv_id > 32U) return false;

    out->prn       = (int)sv_id;
    out->is_valid  = false;
    out->ecc       = (double)(sf_words[2] & 0xFFFFU) * pow(2.0, -21.0);
    out->toa       = ((sf_words[3] >> 16) & 0xFFU) * 4096U;
    double d_i     = (double)l1if_c_extend_sign(sf_words[3] & 0xFFFFU, 16) *
                     pow(2.0, -19.0) * L1IF_GPS_PI;
    out->i0        = (0.30 * L1IF_GPS_PI) + d_i;
    out->omega_dot = (double)l1if_c_extend_sign((sf_words[4] >> 8) & 0xFFFFU, 16) *
                     pow(2.0, -38.0) * L1IF_GPS_PI;
    out->health    = (uint8_t)(sf_words[4] & 0xFFU);
    out->sqrta     = (double)(sf_words[5] & 0xFFFFFFU) * pow(2.0, -11.0);
    out->omega0    = (double)l1if_c_extend_sign(sf_words[6] & 0xFFFFFFU, 24) *
                     pow(2.0, -23.0) * L1IF_GPS_PI;
    out->omega     = (double)l1if_c_extend_sign(sf_words[7] & 0xFFFFFFU, 24) *
                     pow(2.0, -23.0) * L1IF_GPS_PI;
    out->m0        = (double)l1if_c_extend_sign(sf_words[8] & 0xFFFFFFU, 24) *
                     pow(2.0, -23.0) * L1IF_GPS_PI;

    uint32_t af0_msb = (sf_words[9] >> 16) & 0xFFU;
    uint32_t af0_lsb = (sf_words[9] >> 2)  & 0x07U;
    uint32_t af0_raw = (af0_msb << 3) | af0_lsb;
    uint32_t af1_raw = (sf_words[9] >> 5)  & 0x7FFU;

    out->af0  = (double)l1if_c_extend_sign(af0_raw, 11) * pow(2.0, -20.0);
    out->af1  = (double)l1if_c_extend_sign(af1_raw, 11) * pow(2.0, -38.0);
    out->week = fallback_week;

    if (out->sqrta > 2500.0 && out->sqrta < 7000.0) {
        out->is_valid = true;
        return true;
    }
    return false;
}

void l1if_c_decode_iono_utc_words(const uint32_t sf_words[10],
                                  l1if_c_iono_page_t *out_iono,
                                  l1if_c_utc_page_t *out_utc) {
    if (!sf_words || !out_iono || !out_utc) return;

    out_iono->alpha[0] = (double)l1if_c_extend_sign((sf_words[2] >> 8) & 0xFFU, 8) *
                         pow(2.0, -30.0);
    out_iono->alpha[1] = (double)l1if_c_extend_sign(sf_words[2] & 0xFFU, 8) *
                         pow(2.0, -27.0);
    out_iono->alpha[2] = (double)l1if_c_extend_sign((sf_words[3] >> 16) & 0xFFU, 8) *
                         pow(2.0, -24.0);
    out_iono->alpha[3] = (double)l1if_c_extend_sign((sf_words[3] >> 8) & 0xFFU, 8) *
                         pow(2.0, -24.0);

    out_iono->beta[0]  = (double)l1if_c_extend_sign(sf_words[3] & 0xFFU, 8) *
                         pow(2.0, 11.0);
    out_iono->beta[1]  = (double)l1if_c_extend_sign((sf_words[4] >> 16) & 0xFFU, 8) *
                         pow(2.0, 14.0);
    out_iono->beta[2]  = (double)l1if_c_extend_sign((sf_words[4] >> 8) & 0xFFU, 8) *
                         pow(2.0, 16.0);
    out_iono->beta[3]  = (double)l1if_c_extend_sign(sf_words[4] & 0xFFU, 8) *
                         pow(2.0, 16.0);
    out_iono->is_valid = true;

    out_utc->a1 = (double)l1if_c_extend_sign(sf_words[5] & 0xFFFFFFU, 24) *
                  pow(2.0, -50.0);

    uint32_t a0_msb = sf_words[6] & 0xFFFFFFU;
    uint32_t a0_lsb = (sf_words[7] >> 16) & 0xFFU;
    uint32_t a0_raw = (a0_msb << 8) | a0_lsb;
    out_utc->a0 = (double)l1if_c_extend_sign(a0_raw, 32) * pow(2.0, -30.0);

    out_utc->tot      = (int)(((sf_words[7] >> 8) & 0xFFU) * 4096U);
    out_utc->wn_t     = (int)(sf_words[7] & 0xFFU);
    out_utc->dt_ls    = (int)(int8_t)l1if_c_extend_sign((sf_words[8] >> 16) & 0xFFU, 8);
    out_utc->wn_lsf   = (int)((sf_words[8] >> 8) & 0xFFU);
    out_utc->dn       = (int)(sf_words[8] & 0xFFU);
    out_utc->dt_lsf   = (int)(int8_t)l1if_c_extend_sign((sf_words[9] >> 16) & 0xFFU, 8);
    out_utc->is_valid = true;
}
