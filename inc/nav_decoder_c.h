#ifndef L1IF_NAV_DECODER_C_H
#define L1IF_NAV_DECODER_C_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int prn;
    bool is_valid;
    bool is_verified;

    uint32_t week_number;
    uint32_t toc;
    double af0;
    double af1;
    double af2;
    double tgd;

    uint32_t toe;
    double ecc;
    double sqrta;
    double m0;
    double crs;
    double cuc;
    double dn;
    double cus;

    double i0;
    double omega0;
    double omega;
    double omega_dot;
    double i_dot;
    double cic;
    double cis;
    double crc;
} l1if_c_gps_ephem_t;

typedef enum {
    L1IF_C_EPH_EVENT_NONE = 0,
    L1IF_C_EPH_EVENT_FIRST_LOCK = 1,
    L1IF_C_EPH_EVENT_IODE_REFRESHED = 2,
    L1IF_C_EPH_EVENT_CROSS_CHECKED = 3
} l1if_c_eph_event_t;

typedef struct {
    bool sync_locked_now;
    bool subframe_completed;
    int subframe_id;
    int page_id;
    uint32_t tow;
    double subframe_start_tow;
    bool need_almanac_decode;
    l1if_c_eph_event_t eph_event;
} l1if_c_nav_step_result_t;

typedef struct {
    int prn;

    uint64_t shift_reg64;
    uint32_t shift_reg;
    bool frame_sync;
    bool is_inverted;

    int subframe_bit_idx;
    int word_counter;
    int parity_fail_count;
    int parity_pass_count;
    int d29_star;
    int d30_star;

    uint32_t subframe_words[10];
    uint32_t tow;
    double current_subframe_start_tow;
    int subframe_id;

    l1if_c_gps_ephem_t ephemeris;
    l1if_c_gps_ephem_t staging_eph;
    bool has_sf1;
    bool has_sf2;
    bool has_sf3;
    uint8_t iode1;
    uint8_t iode2;
    uint8_t iode3;
} l1if_c_nav_decoder_t;

void l1if_c_nav_decoder_init(l1if_c_nav_decoder_t *dec, int prn);

void l1if_c_nav_decoder_reset_sync(l1if_c_nav_decoder_t *dec);

void l1if_c_nav_decoder_clear_ephemeris(l1if_c_nav_decoder_t *dec);

void l1if_c_nav_decoder_inject_ephemeris(l1if_c_nav_decoder_t *dec,
                                         const l1if_c_gps_ephem_t *eph);

double l1if_c_nav_decoder_tx_time_sec(const l1if_c_nav_decoder_t *dec);

bool l1if_c_nav_is_parity_valid(uint32_t word, int last_d29, int last_d30);

void l1if_c_nav_pack_raw_subframe(const uint32_t sf_words[10], uint8_t out_raw[30]);

void l1if_c_nav_decoder_decode_subframe(l1if_c_nav_decoder_t *dec,
                                        int subframe_id,
                                        bool *out_need_almanac_decode,
                                        l1if_c_eph_event_t *out_eph_event);

void l1if_c_nav_decoder_ingest_stored_subframe(l1if_c_nav_decoder_t *dec,
                                               int subframe_id,
                                               const uint32_t words[10],
                                               bool *out_need_almanac_decode,
                                               l1if_c_eph_event_t *out_eph_event);

void l1if_c_nav_decoder_process_bit(l1if_c_nav_decoder_t *dec,
                                    int8_t bit,
                                    l1if_c_nav_step_result_t *out_res);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_NAV_DECODER_C_H */
