#ifndef L1IF_CONSTELLATION_C_H
#define L1IF_CONSTELLATION_C_H

#include <stdbool.h>
#include <stdint.h>
#include "nav_decoder_c.h"
#include "nav_almanac_c.h"
#include "waas_decoder_c.h"

#ifdef __cplusplus
extern "C" {
#endif

#define L1IF_CONSTELLATION_MAX_GPS   32
#define L1IF_CONSTELLATION_SBAS_MIN  120
#define L1IF_CONSTELLATION_SBAS_MAX  158
#define L1IF_CONSTELLATION_MAX_SBAS  39

void l1if_c_constellation_reset(void);

void l1if_c_constellation_commit_ephem(int prn, const l1if_c_gps_ephem_t *eph);
bool l1if_c_constellation_has_ephem(int prn);
bool l1if_c_constellation_get_ephem(int prn, l1if_c_gps_ephem_t *out);

void l1if_c_constellation_commit_sbas_ephem(int prn, const l1if_c_waas_geo_ephem_t *eph);
bool l1if_c_constellation_has_sbas_ephem(int prn);
bool l1if_c_constellation_get_sbas_ephem(int prn, l1if_c_waas_geo_ephem_t *out);

bool l1if_c_constellation_commit_almanac(int prn, const l1if_c_almanac_t *alm);
int  l1if_c_constellation_get_almanac_count(void);
bool l1if_c_constellation_has_almanac(int prn);
bool l1if_c_constellation_get_almanac(int prn, l1if_c_almanac_t *out);

bool l1if_c_constellation_commit_iono(const l1if_c_iono_page_t *iono);
void l1if_c_constellation_get_iono(l1if_c_iono_page_t *out);

bool l1if_c_constellation_commit_utc(const l1if_c_utc_page_t *utc);
void l1if_c_constellation_get_utc(l1if_c_utc_page_t *out);

void l1if_c_constellation_print_ephem_check(int prn);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_CONSTELLATION_C_H */
