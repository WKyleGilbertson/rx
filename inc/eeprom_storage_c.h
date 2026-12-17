#ifndef L1IF_EEPROM_STORAGE_C_H
#define L1IF_EEPROM_STORAGE_C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define L1IF_EEPROM_BASE_SF123 0x0000U
#define L1IF_EEPROM_BASE_SF4   0x1800U
#define L1IF_EEPROM_BASE_SF5   0x2000U
#define L1IF_EEPROM_SF123_LEN  6144U
#define L1IF_EEPROM_SF4_LEN    2048U
#define L1IF_EEPROM_SF5_LEN    2048U

void l1if_c_eeprom_start(void);
void l1if_c_eeprom_shutdown(void);

void l1if_c_eeprom_set_writes_enabled(bool enabled);
bool l1if_c_eeprom_writes_enabled(void);

void l1if_c_eeprom_queue_subframe(int prn, int subframe_id, int page_id, const uint32_t words[10]);
bool l1if_c_eeprom_read_block(uint16_t mem_addr, uint8_t *buffer, size_t length);
bool l1if_c_eeprom_read_subframe_words(uint16_t mem_addr, uint32_t words[10]);

void l1if_c_eeprom_purge_region(uint16_t start_addr, size_t length);
void l1if_c_eeprom_purge_ephemeris(void);
void l1if_c_eeprom_purge_almanac(void);

int l1if_c_eeprom_restore_constellation(uint32_t *out_latest_week);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_EEPROM_STORAGE_C_H */
