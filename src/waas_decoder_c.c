#include "waas_decoder_c.h"
#include <math.h>
#include <string.h>

static int parity7(int x) {
    int p = 0;
    while (x) {
        p ^= (x & 1);
        x >>= 1;
    }
    return p;
}

static uint8_t extract_byte(const uint8_t *bits, uint8_t inv) {
    uint8_t val = 0;
    for (int i = 0; i < 8; ++i) val = (uint8_t)((val << 1) | ((bits[i] ^ inv) & 1U));
    return val;
}

static bool is_correction_msg_type(uint8_t mt) {
    return (mt == 0U || mt == 1U || (mt >= 2U && mt <= 7U) ||
            mt == 10U || mt == 18U || (mt >= 24U && mt <= 28U));
}

void l1if_c_waas_decoder_init(l1if_c_waas_decoder_t *dec, int prn) {
    if (!dec) return;
    memset(dec, 0, sizeof(*dec));
    dec->prn = prn;
    dec->eph.ura = 15U;

    for (int state = 0; state < 64; ++state) {
        for (int bit = 0; bit <= 1; ++bit) {
            int shift_reg = (bit << 6) | state;
            int g1 = parity7(shift_reg & 0x79); /* 171 octal */
            int g2 = parity7(shift_reg & 0x5B); /* 133 octal */
            dec->branch_expected[state][bit][0] = g1 ? (int8_t)-1 : (int8_t)1;
            dec->branch_expected[state][bit][1] = g2 ? (int8_t)-1 : (int8_t)1;
        }
    }
    l1if_c_waas_decoder_reset_sync(dec);
}

void l1if_c_waas_decoder_reset_sync(l1if_c_waas_decoder_t *dec) {
    if (!dec) return;
    for (int p = 0; p < 2; ++p) {
        for (int s = 0; s < 64; ++s) dec->v[p].state_metrics[s] = 1000000;
        dec->v[p].state_metrics[0] = 0;
        memset(dec->v[p].traceback_buffer, 0, sizeof(dec->v[p].traceback_buffer));
        dec->v[p].tb_idx = 0;
        dec->v[p].bit_ring_len = 0;
    }
    dec->sym_count = 0ULL;
    dec->prev_sym = 0;
    dec->sync_locked = false;
    dec->locked_phase = 0;
    dec->locked_inv = 0U;
    dec->bits_since_lock = 0;
    dec->crc_pass_count = 0;
    dec->crc_fail_count = 0;
    dec->consec_crc_fails = 0;
    dec->current_msg_start_tow = 0.0;
}

bool l1if_c_waas_check_crc24(const uint8_t *bits250, uint8_t inv) {
    if (!bits250) return false;
    uint32_t crc = 0U;
    for (int i = 0; i < 226; ++i) {
        uint32_t b = (bits250[i] ^ inv) & 1U;
        uint32_t msb = (crc >> 23) & 1U;
        crc = ((crc << 1) & 0xFFFFFFU) ^ ((msb ^ b) ? 0x864CFBU : 0U);
    }
    uint32_t rx_crc = 0U;
    for (int i = 226; i < 250; ++i) rx_crc = (rx_crc << 1) | ((bits250[i] ^ inv) & 1U);
    return (crc == rx_crc);
}

uint32_t l1if_c_waas_get_bits(const uint8_t *bits, uint8_t inv, int start_bit, int len) {
    uint32_t val = 0U;
    for (int i = 0; i < len; ++i) val = (val << 1) | ((bits[start_bit + i] ^ inv) & 1U);
    return val;
}

int32_t l1if_c_waas_get_signed_bits(const uint8_t *bits, uint8_t inv, int start_bit, int len) {
    uint32_t val = l1if_c_waas_get_bits(bits, inv, start_bit, len);
    if (len > 0 && len < 32 && (val & (1U << (len - 1)))) val |= (~0U << len);
    return (int32_t)val;
}

void l1if_c_waas_decode_mt9(const uint8_t *bits250, uint8_t inv, l1if_c_waas_geo_ephem_t *out_eph) {
    if (!bits250 || !out_eph) return;

    uint32_t iodn = l1if_c_waas_get_bits(bits250, inv, 14, 8);
    uint32_t t0   = l1if_c_waas_get_bits(bits250, inv, 22, 13);
    uint32_t ura  = l1if_c_waas_get_bits(bits250, inv, 35, 4);
    (void)iodn;

    out_eph->toa = t0 * 16U;
    out_eph->ura = (uint8_t)ura;
    out_eph->x   = (double)l1if_c_waas_get_signed_bits(bits250, inv, 39, 30) * 0.08;
    out_eph->y   = (double)l1if_c_waas_get_signed_bits(bits250, inv, 69, 30) * 0.08;
    out_eph->z   = (double)l1if_c_waas_get_signed_bits(bits250, inv, 99, 25) * 0.4;
    out_eph->vx  = (double)l1if_c_waas_get_signed_bits(bits250, inv, 124, 17) * 0.000625;
    out_eph->vy  = (double)l1if_c_waas_get_signed_bits(bits250, inv, 141, 17) * 0.000625;
    out_eph->vz  = (double)l1if_c_waas_get_signed_bits(bits250, inv, 158, 18) * 0.004;
    out_eph->ax  = (double)l1if_c_waas_get_signed_bits(bits250, inv, 176, 10) * 0.0000125;
    out_eph->ay  = (double)l1if_c_waas_get_signed_bits(bits250, inv, 186, 10) * 0.0000125;
    out_eph->az  = (double)l1if_c_waas_get_signed_bits(bits250, inv, 196, 10) * 0.0000625;
    out_eph->af0 = (double)l1if_c_waas_get_signed_bits(bits250, inv, 206, 12) * pow(2.0, -31.0);
    out_eph->af1 = (double)l1if_c_waas_get_signed_bits(bits250, inv, 218, 8) * pow(2.0, -40.0);
    out_eph->is_valid = (ura < 15U);
}

double l1if_c_waas_decoder_tx_time_sec(const l1if_c_waas_decoder_t *dec) {
    if (!dec || !dec->sync_locked || dec->current_msg_start_tow <= 0.0) return 0.0;
    return dec->current_msg_start_tow + ((double)dec->bits_since_lock * 0.004);
}

static uint8_t step_viterbi_c(const l1if_c_waas_decoder_t *dec,
                              l1if_c_waas_viterbi_t *v, int32_t sym1, int32_t sym2) {
    int32_t next_metrics[64];
    for (int s = 0; s < 64; ++s) next_metrics[s] = 100000000;

    for (int state = 0; state < 64; ++state) {
        for (int bit = 0; bit <= 1; ++bit) {
            int next_state = (bit << 5) | (state >> 1);
            int exp1 = (int)dec->branch_expected[state][bit][0];
            int exp2 = (int)dec->branch_expected[state][bit][1];
            int32_t path_metric = v->state_metrics[state] - (sym1 * exp1 + sym2 * exp2);

            if (path_metric < next_metrics[next_state]) {
                next_metrics[next_state] = path_metric;
                v->traceback_buffer[v->tb_idx][next_state] = (uint8_t)state;
            }
        }
    }

    int best_state = 0;
    int32_t best_metric = next_metrics[0];
    for (int s = 1; s < 64; ++s) {
        if (next_metrics[s] < best_metric) {
            best_metric = next_metrics[s];
            best_state = s;
        }
    }
    for (int s = 0; s < 64; ++s) v->state_metrics[s] = next_metrics[s] - best_metric;

    int tb_state = best_state;
    for (int i = 0; i < 63; ++i) {
        int ptr = (v->tb_idx - i + 128) % 128;
        tb_state = (int)v->traceback_buffer[ptr][tb_state];
    }
    v->tb_idx = (v->tb_idx + 1) % 128;
    return (uint8_t)((tb_state >> 5) & 1);
}

static void handle_valid_frame_c(l1if_c_waas_decoder_t *dec, const uint8_t *bits,
                                 uint8_t inv, bool first_lock, l1if_c_waas_frame_event_t *out_ev) {
    uint8_t preamble = extract_byte(bits, inv);
    uint8_t msg_type = (uint8_t)l1if_c_waas_get_bits(bits, inv, 8, 6);

    if (msg_type == 9U) l1if_c_waas_decode_mt9(bits, inv, &dec->eph);

    if (out_ev) {
        memset(out_ev, 0, sizeof(*out_ev));
        out_ev->frame_valid = true;
        out_ev->first_lock = first_lock;
        out_ev->preamble = preamble;
        out_ev->msg_type = msg_type;
        out_ev->inv = inv;
        out_ev->locked_phase = dec->locked_phase;
        out_ev->mt9_decoded = (msg_type == 9U);
        out_ev->forward_to_corrections = (msg_type != 9U) && is_correction_msg_type(msg_type);
        out_ev->msg_start_tow = dec->current_msg_start_tow;
        memcpy(out_ev->bits, bits, 250U);
        for (int i = 0; i < 250; ++i) {
            if ((bits[i] ^ inv) & 1U) {
                out_ev->raw_frame[i >> 3] |= (uint8_t)(1U << (7 - (i & 7)));
            }
        }
    }
}

static bool process_decoded_bit_c(l1if_c_waas_decoder_t *dec, int phase,
                                  uint8_t bit, l1if_c_waas_frame_event_t *out_ev) {
    l1if_c_waas_viterbi_t *v = &dec->v[phase];
    if (v->bit_ring_len < 250) {
        v->bit_ring[v->bit_ring_len++] = bit;
    } else {
        memmove(&v->bit_ring[0], &v->bit_ring[1], 249U);
        v->bit_ring[249] = bit;
    }

    if (!dec->sync_locked) {
        if (v->bit_ring_len == 250) {
            for (uint8_t inv = 0U; inv <= 1U; ++inv) {
                uint8_t p_byte = extract_byte(v->bit_ring, inv);
                if ((p_byte == 0x53U || p_byte == 0x9AU || p_byte == 0xC6U) &&
                    l1if_c_waas_check_crc24(v->bit_ring, inv)) {
                    dec->sync_locked = true;
                    dec->locked_phase = phase;
                    dec->locked_inv = inv;
                    dec->bits_since_lock = 0;
                    dec->crc_pass_count++;
                    handle_valid_frame_c(dec, v->bit_ring, inv, true, out_ev);
                    v->bit_ring_len = 0;
                    return true;
                }
            }
        }
    } else if (phase == dec->locked_phase) {
        dec->bits_since_lock++;
        if (v->bit_ring_len >= 250) {
            bool emitted = false;
            if (l1if_c_waas_check_crc24(v->bit_ring, dec->locked_inv)) {
                dec->crc_pass_count++;
                dec->consec_crc_fails = 0;
                dec->bits_since_lock = 0;
                if (dec->current_msg_start_tow > 0.0) dec->current_msg_start_tow += 1.0;
                handle_valid_frame_c(dec, v->bit_ring, dec->locked_inv, false, out_ev);
                emitted = true;
            } else {
                dec->crc_fail_count++;
                if (++dec->consec_crc_fails >= 3) {
                    dec->sync_locked = false;
                    dec->consec_crc_fails = 0;
                }
            }
            v->bit_ring_len = 0;
            return emitted;
        }
    }
    return false;
}

bool l1if_c_waas_decoder_process_soft_symbol(l1if_c_waas_decoder_t *dec,
                                             int32_t ip,
                                             l1if_c_waas_frame_event_t *out_ev) {
    if (out_ev) memset(out_ev, 0, sizeof(*out_ev));
    if (!dec) return false;

    int32_t sym = ip / 64;
    dec->sym_count++;
    if (dec->sym_count == 1ULL) {
        dec->prev_sym = sym;
        return false;
    }

    int phase = (int)(dec->sym_count & 1ULL);
    bool emitted = false;
    if (!dec->sync_locked || phase == dec->locked_phase) {
        uint8_t bit = step_viterbi_c(dec, &dec->v[phase], dec->prev_sym, sym);
        emitted = process_decoded_bit_c(dec, phase, bit, out_ev);
    }
    dec->prev_sym = sym;
    return emitted;
}

bool l1if_c_waas_decoder_ingest_raw_frame(l1if_c_waas_decoder_t *dec,
                                          const uint8_t *data,
                                          uint8_t frame_len,
                                          double rx_tow_sec,
                                          l1if_c_waas_frame_event_t *out_ev) {
    if (out_ev) memset(out_ev, 0, sizeof(*out_ev));
    if (!dec || !data || frame_len < 32U) return false;

    uint8_t bits[250];
    for (int i = 0; i < 250; ++i) bits[i] = (uint8_t)((data[i >> 3] >> (7 - (i & 7))) & 1U);
    if (!l1if_c_waas_check_crc24(bits, 0U)) return false;

    if (rx_tow_sec > 0.0) dec->current_msg_start_tow = rx_tow_sec;
    dec->sync_locked = true;
    dec->crc_pass_count++;
    handle_valid_frame_c(dec, bits, 0U, false, out_ev);
    return true;
}
