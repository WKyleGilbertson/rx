#include "nav_decoder_c.h"
#include "nav_almanac_c.h"
#include <math.h>
#include <string.h>

#define L1IF_GPS_PI 3.1415926535898

static void reset_staging_c(l1if_c_nav_decoder_t *dec) {
    memset(&dec->staging_eph, 0, sizeof(dec->staging_eph));
    dec->staging_eph.prn = dec->prn;
    dec->has_sf1 = false;
    dec->has_sf2 = false;
    dec->has_sf3 = false;
    dec->iode1 = 0xFFU;
    dec->iode2 = 0xFEU;
    dec->iode3 = 0xFDU;
}

void l1if_c_nav_decoder_init(l1if_c_nav_decoder_t *dec, int prn) {
    if (!dec) return;
    memset(dec, 0, sizeof(*dec));
    dec->prn = prn;
    dec->current_subframe_start_tow = -1.0;
    dec->ephemeris.prn = prn;
    dec->ephemeris.is_valid = false;
    reset_staging_c(dec);
}

void l1if_c_nav_decoder_reset_sync(l1if_c_nav_decoder_t *dec) {
    if (!dec) return;
    dec->frame_sync = false;
    dec->subframe_bit_idx = 0;
    dec->word_counter = 0;
    dec->shift_reg64 = 0ULL;
    dec->shift_reg = 0U;
    dec->current_subframe_start_tow = -1.0;
}

void l1if_c_nav_decoder_clear_ephemeris(l1if_c_nav_decoder_t *dec) {
    if (!dec) return;
    memset(&dec->ephemeris, 0, sizeof(dec->ephemeris));
    dec->ephemeris.is_valid = false;
    reset_staging_c(dec);
}

void l1if_c_nav_decoder_inject_ephemeris(l1if_c_nav_decoder_t *dec,
                                         const l1if_c_gps_ephem_t *eph) {
    if (!dec || !eph) return;
    dec->ephemeris = *eph;
    dec->ephemeris.is_valid = true;
    reset_staging_c(dec);
}

double l1if_c_nav_decoder_tx_time_sec(const l1if_c_nav_decoder_t *dec) {
    if (!dec || !dec->frame_sync || dec->current_subframe_start_tow < 0.0) return 0.0;
    int bits_elapsed = (dec->word_counter * 30) + dec->subframe_bit_idx;
    double t = dec->current_subframe_start_tow + ((double)bits_elapsed * 0.020);
    if (t >= 604800.0) t -= 604800.0;
    return t;
}

bool l1if_c_nav_is_parity_valid(uint32_t word, int last_d29, int last_d30) {
    uint32_t d[31], D[25];
    for (int i = 1; i <= 30; ++i) d[i] = (word >> (30 - i)) & 1U;
    for (int i = 1; i <= 24; ++i) D[i] = d[i] ^ (uint32_t)last_d30;

    uint32_t p1 = (uint32_t)last_d29 ^ D[1] ^ D[2] ^ D[3] ^ D[5] ^ D[6] ^ D[10] ^ D[11] ^ D[12] ^ D[13] ^ D[14] ^ D[17] ^ D[18] ^ D[20] ^ D[23];
    uint32_t p2 = (uint32_t)last_d30 ^ D[2] ^ D[3] ^ D[4] ^ D[6] ^ D[7] ^ D[11] ^ D[12] ^ D[13] ^ D[14] ^ D[15] ^ D[18] ^ D[19] ^ D[21] ^ D[24];
    uint32_t p3 = (uint32_t)last_d29 ^ D[1] ^ D[3] ^ D[4] ^ D[5] ^ D[7] ^ D[8] ^ D[12] ^ D[13] ^ D[14] ^ D[15] ^ D[16] ^ D[19] ^ D[20] ^ D[22];
    uint32_t p4 = (uint32_t)last_d30 ^ D[2] ^ D[4] ^ D[5] ^ D[6] ^ D[8] ^ D[9] ^ D[13] ^ D[14] ^ D[15] ^ D[16] ^ D[17] ^ D[20] ^ D[21] ^ D[23];
    uint32_t p5 = (uint32_t)last_d30 ^ D[1] ^ D[3] ^ D[5] ^ D[6] ^ D[7] ^ D[9] ^ D[10] ^ D[14] ^ D[15] ^ D[16] ^ D[17] ^ D[18] ^ D[21] ^ D[22] ^ D[24];
    uint32_t p6 = (uint32_t)last_d29 ^ D[3] ^ D[5] ^ D[6] ^ D[8] ^ D[9] ^ D[10] ^ D[11] ^ D[13] ^ D[15] ^ D[19] ^ D[22] ^ D[23] ^ D[24];

    return (p1 == d[25] && p2 == d[26] && p3 == d[27] && p4 == d[28] && p5 == d[29] && p6 == d[30]);
}

void l1if_c_nav_pack_raw_subframe(const uint32_t sf_words[10], uint8_t out_raw[30]) {
    if (!sf_words || !out_raw) return;
    for (int w = 0; w < 10; ++w) {
        out_raw[w * 3 + 0] = (uint8_t)((sf_words[w] >> 16) & 0xFFU);
        out_raw[w * 3 + 1] = (uint8_t)((sf_words[w] >> 8) & 0xFFU);
        out_raw[w * 3 + 2] = (uint8_t)(sf_words[w] & 0xFFU);
    }
}

void l1if_c_nav_decoder_decode_subframe(l1if_c_nav_decoder_t *dec,
                                        int subframe_id,
                                        bool *out_need_almanac_decode,
                                        l1if_c_eph_event_t *out_eph_event) {
    if (out_need_almanac_decode) *out_need_almanac_decode = false;
    if (out_eph_event) *out_eph_event = L1IF_C_EPH_EVENT_NONE;
    if (!dec) return;

    const uint32_t *w = dec->subframe_words;
    uint32_t prev_toe = dec->ephemeris.toe;

    if (subframe_id == 1) {
        dec->iode1 = (uint8_t)((w[7] >> 16) & 0xFFU);
        dec->staging_eph.week_number = (w[2] >> 14) & 0x3FFU;
        dec->staging_eph.toc = (w[7] & 0xFFFFU) * 16U;
        dec->staging_eph.af2 = (double)l1if_c_extend_sign((w[8] >> 16) & 0xFFU, 8) * pow(2.0, -55.0);
        dec->staging_eph.af1 = (double)l1if_c_extend_sign(w[8] & 0xFFFFU, 16) * pow(2.0, -43.0);
        dec->staging_eph.af0 = (double)l1if_c_extend_sign((w[9] >> 2) & 0x3FFFFFU, 22) * pow(2.0, -31.0);
        dec->staging_eph.tgd = (double)l1if_c_extend_sign(w[6] & 0xFFU, 8) * pow(2.0, -31.0);
        dec->has_sf1 = true;
    } else if (subframe_id == 2) {
        dec->iode2 = (uint8_t)((w[2] >> 16) & 0xFFU);
        dec->staging_eph.crs = (double)l1if_c_extend_sign(w[2] & 0xFFFFU, 16) * pow(2.0, -5.0);
        dec->staging_eph.dn = (double)l1if_c_extend_sign((w[3] >> 8) & 0xFFFFU, 16) * pow(2.0, -43.0) * L1IF_GPS_PI;
        dec->staging_eph.m0 = (double)l1if_c_extend_sign(((w[3] & 0xFFU) << 24) | w[4], 32) * pow(2.0, -31.0) * L1IF_GPS_PI;
        dec->staging_eph.cuc = (double)l1if_c_extend_sign((w[5] >> 8) & 0xFFFFU, 16) * pow(2.0, -29.0);
        dec->staging_eph.ecc = (double)(((w[5] & 0xFFU) << 24) | w[6]) * pow(2.0, -33.0);
        dec->staging_eph.cus = (double)l1if_c_extend_sign((w[7] >> 8) & 0xFFFFU, 16) * pow(2.0, -29.0);
        dec->staging_eph.sqrta = (double)(((w[7] & 0xFFU) << 24) | w[8]) * pow(2.0, -19.0);
        dec->staging_eph.toe = ((w[9] >> 8) & 0xFFFFU) * 16U;
        dec->has_sf2 = true;
    } else if (subframe_id == 3) {
        dec->staging_eph.cic = (double)l1if_c_extend_sign((w[2] >> 8) & 0xFFFFU, 16) * pow(2.0, -29.0);
        dec->staging_eph.omega0 = (double)l1if_c_extend_sign(((w[2] & 0xFFU) << 24) | w[3], 32) * pow(2.0, -31.0) * L1IF_GPS_PI;
        dec->staging_eph.cis = (double)l1if_c_extend_sign((w[4] >> 8) & 0xFFFFU, 16) * pow(2.0, -29.0);
        dec->staging_eph.i0 = (double)l1if_c_extend_sign(((w[4] & 0xFFU) << 24) | w[5], 32) * pow(2.0, -31.0) * L1IF_GPS_PI;
        dec->staging_eph.crc = (double)l1if_c_extend_sign((w[6] >> 8) & 0xFFFFU, 16) * pow(2.0, -5.0);
        dec->staging_eph.omega = (double)l1if_c_extend_sign(((w[6] & 0xFFU) << 24) | (w[7] & 0xFFFFFFU), 32) * pow(2.0, -31.0) * L1IF_GPS_PI;
        dec->staging_eph.omega_dot = (double)l1if_c_extend_sign(w[8] & 0xFFFFFFU, 24) * pow(2.0, -43.0) * L1IF_GPS_PI;
        dec->iode3 = (uint8_t)((w[9] >> 16) & 0xFFU);
        dec->staging_eph.i_dot = (double)l1if_c_extend_sign((w[9] >> 2) & 0x3FFFU, 14) * pow(2.0, -43.0) * L1IF_GPS_PI;
        dec->has_sf3 = true;
    } else if (subframe_id == 4 || subframe_id == 5) {
        if (out_need_almanac_decode) *out_need_almanac_decode = true;
    }

    if (dec->has_sf1 && dec->has_sf2 && dec->has_sf3 &&
        (dec->iode1 == dec->iode2) && (dec->iode2 == dec->iode3)) {
        bool first_lock = !dec->ephemeris.is_valid;
        bool updated_toe = (dec->ephemeris.is_valid && prev_toe != 0U && dec->staging_eph.toe != prev_toe);
        bool matches_prior = (dec->ephemeris.is_valid &&
                              dec->ephemeris.toe == dec->staging_eph.toe &&
                              fabs(dec->ephemeris.sqrta - dec->staging_eph.sqrta) < 1e-4 &&
                              fabs(dec->ephemeris.af0 - dec->staging_eph.af0) < 1e-7);
        bool was_verified = dec->ephemeris.is_verified;
        dec->ephemeris = dec->staging_eph;
        dec->ephemeris.prn = dec->prn;
        dec->ephemeris.is_valid = true;
        dec->ephemeris.is_verified = (first_lock && !was_verified) ? false : (matches_prior || was_verified);

        if (out_eph_event) {
            if (first_lock) *out_eph_event = L1IF_C_EPH_EVENT_FIRST_LOCK;
            else if (updated_toe) *out_eph_event = L1IF_C_EPH_EVENT_IODE_REFRESHED;
            else if (!was_verified && dec->ephemeris.is_verified) *out_eph_event = L1IF_C_EPH_EVENT_CROSS_CHECKED;
        }
    }
}

void l1if_c_nav_decoder_ingest_stored_subframe(l1if_c_nav_decoder_t *dec,
                                               int subframe_id,
                                               const uint32_t words[10],
                                               bool *out_need_almanac_decode,
                                               l1if_c_eph_event_t *out_eph_event) {
    if (out_need_almanac_decode) *out_need_almanac_decode = false;
    if (out_eph_event) *out_eph_event = L1IF_C_EPH_EVENT_NONE;
    if (!dec || !words) return;

    for (int i = 0; i < 10; ++i) dec->subframe_words[i] = words[i] & 0xFFFFFFU;
    dec->tow = ((dec->subframe_words[1] >> 7) & 0x1FFFFU) * 6U;
    dec->subframe_id = subframe_id;
    l1if_c_nav_decoder_decode_subframe(dec, subframe_id, out_need_almanac_decode, out_eph_event);
}

static bool handle_word_c(l1if_c_nav_decoder_t *dec, int word_num, l1if_c_nav_step_result_t *res) {
    bool valid = l1if_c_nav_is_parity_valid(dec->shift_reg, dec->d29_star, dec->d30_star);

    /* Test opposite polarity in case of a 180-deg Costas PLL phase slip */
    if (!valid) {
        uint32_t inv_word = (~dec->shift_reg) & 0x3FFFFFFFU;
        if (l1if_c_nav_is_parity_valid(inv_word, !dec->d29_star, !dec->d30_star)) {
            dec->is_inverted = !dec->is_inverted;
            dec->d30_star = !dec->d30_star;
            dec->d29_star = !dec->d29_star;
            dec->shift_reg = inv_word;
            valid = true;
        }
    }

    if (!valid) {
        if (++dec->parity_fail_count >= 3) dec->frame_sync = false;
        return false;
    }

    dec->parity_pass_count++;
    uint32_t raw_data24 = (dec->shift_reg >> 6) & 0xFFFFFFU;
    uint32_t data_bits = dec->d30_star ? (~raw_data24 & 0xFFFFFFU) : raw_data24;
    if (word_num >= 1 && word_num <= 10) dec->subframe_words[word_num - 1] = data_bits;

    if (word_num == 1) {
        if ((uint8_t)((data_bits >> 16) & 0xFFU) != 0x8BU) {
            dec->frame_sync = false;
            return false;
        }
    } else if (word_num == 2) {
        dec->tow = ((data_bits >> 7) & 0x1FFFFU) * 6U;
        dec->current_subframe_start_tow = (dec->tow == 0U) ? 604794.0 : ((double)dec->tow - 6.0);
        dec->subframe_id = (int)((data_bits >> 2) & 0x07U);
        if (dec->subframe_id < 1 || dec->subframe_id > 5) {
            dec->frame_sync = false;
            return false;
        }
    } else if (word_num == 10) {
        int page_id = 0;
        if (dec->subframe_id == 4 || dec->subframe_id == 5) {
            page_id = (int)((dec->subframe_words[2] >> 16) & 0x3FU);
            if (dec->subframe_id == 4 && page_id == 56) page_id = 25;
        }
        if (res) {
            res->subframe_completed = true;
            res->subframe_id = dec->subframe_id;
            res->page_id = page_id;
            res->tow = dec->tow;
            res->subframe_start_tow = dec->current_subframe_start_tow;
        }
        l1if_c_nav_decoder_decode_subframe(dec, dec->subframe_id,
            res ? &res->need_almanac_decode : NULL, res ? &res->eph_event : NULL);
    }

    dec->d29_star = (int)((dec->shift_reg >> 1) & 1U);
    dec->d30_star = (int)(dec->shift_reg & 1U);
    return true;
}

void l1if_c_nav_decoder_process_bit(l1if_c_nav_decoder_t *dec,
                                    int8_t bit,
                                    l1if_c_nav_step_result_t *out_res) {
    if (out_res) memset(out_res, 0, sizeof(*out_res));
    if (!dec) return;

    uint32_t raw_bit = (bit > 0) ? 1U : 0U;
    dec->shift_reg64 = (dec->shift_reg64 << 1) | raw_bit;

    if (!dec->frame_sync) {
        uint32_t w1_raw = (uint32_t)((dec->shift_reg64 >> 30) & 0x3FFFFFFFULL);
        uint32_t w2_raw = (uint32_t)(dec->shift_reg64 & 0x3FFFFFFFULL);
        int prev_d29 = (int)((dec->shift_reg64 >> 61) & 1ULL);
        int prev_d30 = (int)((dec->shift_reg64 >> 60) & 1ULL);

        for (int inv = 0; inv <= 1; ++inv) {
            uint32_t mask = inv ? 0x3FFFFFFFU : 0U;
            uint32_t w1 = w1_raw ^ mask, w2 = w2_raw ^ mask;
            int d29_0 = prev_d29 ^ inv, d30_0 = prev_d30 ^ inv;

            uint32_t w1_data = (d30_0 ? (~w1 >> 6) : (w1 >> 6)) & 0xFFFFFFU;
            if ((uint8_t)((w1_data >> 16) & 0xFFU) != 0x8BU) continue;
            if (!l1if_c_nav_is_parity_valid(w1, d29_0, d30_0)) continue;

            int w1_d29 = (int)((w1 >> 1) & 1U), w1_d30 = (int)(w1 & 1U);
            if (!l1if_c_nav_is_parity_valid(w2, w1_d29, w1_d30)) continue;

            int w2_d29 = (int)((w2 >> 1) & 1U), w2_d30 = (int)(w2 & 1U);
            if (w2_d29 != 0 || w2_d30 != 0) continue;

            uint32_t w2_data = (w1_d30 ? (~w2 >> 6) : (w2 >> 6)) & 0xFFFFFFU;
            int sf_id = (int)((w2_data >> 2) & 0x07U);
            if (sf_id < 1 || sf_id > 5) continue;

            dec->is_inverted = (inv == 1);
            dec->frame_sync = true;
            dec->subframe_words[0] = w1_data;
            dec->subframe_words[1] = w2_data;
            dec->tow = ((w2_data >> 7) & 0x1FFFFU) * 6U;
            dec->current_subframe_start_tow = (dec->tow == 0U) ? 604794.0 : ((double)dec->tow - 6.0);
            dec->subframe_id = sf_id;
            dec->d29_star = w2_d29;
            dec->d30_star = w2_d30;
            dec->word_counter = 2;
            dec->subframe_bit_idx = 0;
            dec->parity_pass_count += 2;
            dec->parity_fail_count = 0;

            if (out_res) {
                out_res->sync_locked_now = true;
                out_res->subframe_id = dec->subframe_id;
                out_res->tow = dec->tow;
                out_res->subframe_start_tow = dec->current_subframe_start_tow;
            }
            break;
        }
    } else {
        uint32_t b_val = dec->is_inverted ? !raw_bit : raw_bit;
        dec->shift_reg = ((dec->shift_reg << 1) | b_val) & 0x3FFFFFFFU;
        if (++dec->subframe_bit_idx >= 30) {
            dec->subframe_bit_idx = 0;
            dec->word_counter++;
            if (!handle_word_c(dec, dec->word_counter, out_res)) {
                if (!dec->frame_sync) dec->word_counter = 0;
            } else if (dec->word_counter == 10) {
                dec->word_counter = 0;
                dec->current_subframe_start_tow += 6.0;
                if (dec->current_subframe_start_tow >= 604800.0) dec->current_subframe_start_tow -= 604800.0;
            }
        }
    }
}
