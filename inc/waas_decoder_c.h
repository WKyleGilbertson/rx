#ifndef L1IF_WAAS_DECODER_C_H
#define L1IF_WAAS_DECODER_C_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool is_valid;
    uint32_t toa;
    uint8_t ura;
    double x;
    double y;
    double z;
    double vx;
    double vy;
    double vz;
    double ax;
    double ay;
    double az;
    double af0;
    double af1;
} l1if_c_waas_geo_ephem_t;

typedef struct {
    int32_t state_metrics[64];
    uint8_t traceback_buffer[128][64];
    int tb_idx;
    uint8_t bit_ring[250];
    int bit_ring_len;
} l1if_c_waas_viterbi_t;

typedef struct {
    int prn;
    int8_t branch_expected[64][2][2];
    l1if_c_waas_viterbi_t v[2];

    uint64_t sym_count;
    int32_t prev_sym;

    bool sync_locked;
    int locked_phase;
    uint8_t locked_inv;
    int bits_since_lock;
    int crc_pass_count;
    int crc_fail_count;
    int consec_crc_fails;

    double current_msg_start_tow;
    l1if_c_waas_geo_ephem_t eph;
} l1if_c_waas_decoder_t;

typedef struct {
    bool frame_valid;
    bool first_lock;
    uint8_t preamble;
    uint8_t msg_type;
    uint8_t inv;
    int locked_phase;
    bool mt9_decoded;
    bool forward_to_corrections;
    double msg_start_tow;
    uint8_t bits[250];
    uint8_t raw_frame[32];
} l1if_c_waas_frame_event_t;

void l1if_c_waas_decoder_init(l1if_c_waas_decoder_t *dec, int prn);

void l1if_c_waas_decoder_reset_sync(l1if_c_waas_decoder_t *dec);

bool l1if_c_waas_check_crc24(const uint8_t *bits250, uint8_t inv);

uint32_t l1if_c_waas_get_bits(const uint8_t *bits, uint8_t inv, int start_bit, int len);

int32_t l1if_c_waas_get_signed_bits(const uint8_t *bits, uint8_t inv, int start_bit, int len);

void l1if_c_waas_decode_mt9(const uint8_t *bits250,
                            uint8_t inv,
                            l1if_c_waas_geo_ephem_t *out_eph);

double l1if_c_waas_decoder_tx_time_sec(const l1if_c_waas_decoder_t *dec);

bool l1if_c_waas_decoder_process_soft_symbol(l1if_c_waas_decoder_t *dec,
                                             int32_t ip,
                                             l1if_c_waas_frame_event_t *out_ev);

bool l1if_c_waas_decoder_ingest_raw_frame(l1if_c_waas_decoder_t *dec,
                                          const uint8_t *data,
                                          uint8_t frame_len,
                                          double rx_tow_sec,
                                          l1if_c_waas_frame_event_t *out_ev);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_WAAS_DECODER_C_H */
