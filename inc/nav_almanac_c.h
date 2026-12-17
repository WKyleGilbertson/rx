#ifndef L1IF_NAV_ALMANAC_C_H
#define L1IF_NAV_ALMANAC_C_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int prn;
    bool is_valid;
    uint8_t health;
    uint32_t toa;
    uint32_t week;
    double ecc;
    double i0;
    double omega_dot;
    double sqrta;
    double omega0;
    double omega;
    double m0;
    double af0;
    double af1;
} l1if_c_almanac_t;

typedef struct {
    bool is_valid;
    double alpha[4];
    double beta[4];
} l1if_c_iono_page_t;

typedef struct {
    bool is_valid;
    double a0;
    double a1;
    int tot;
    int wn_t;
    int dt_ls;
    int dt_lsf;
    int wn_lsf;
    int dn;
} l1if_c_utc_page_t;

int32_t l1if_c_extend_sign(uint32_t val, int bits);

bool l1if_c_decode_almanac_word(const uint32_t sf_words[10],
                                uint32_t fallback_week,
                                l1if_c_almanac_t *out);

void l1if_c_decode_iono_utc_words(const uint32_t sf_words[10],
                                  l1if_c_iono_page_t *out_iono,
                                  l1if_c_utc_page_t *out_utc);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_NAV_ALMANAC_C_H */
