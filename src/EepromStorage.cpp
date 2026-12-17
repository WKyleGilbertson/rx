#include "EepromStorage.hpp"

EepromStorage& EepromStorage::getInstance() {
    static EepromStorage instance;
    return instance;
}

EepromStorage::EepromStorage() : running_(true) {
    l1if_c_eeprom_start();
}

EepromStorage::~EepromStorage() {
    running_ = false;
    l1if_c_eeprom_shutdown();
}

void EepromStorage::queue_subframe(int prn, int subframe_id, int page_id, const uint32_t words[10]) {
    if (!writes_enabled()) return;
    l1if_c_eeprom_set_writes_enabled(true);
    l1if_c_eeprom_queue_subframe(prn, subframe_id, page_id, words);
}

bool EepromStorage::read_block(uint16_t mem_addr, uint8_t* buffer, size_t length) {
    return l1if_c_eeprom_read_block(mem_addr, buffer, length);
}

bool EepromStorage::read_subframe_words(uint16_t mem_addr, uint32_t words[10]) {
    return l1if_c_eeprom_read_subframe_words(mem_addr, words);
}

void EepromStorage::purge_region(uint16_t start_addr, size_t length) {
    l1if_c_eeprom_purge_region(start_addr, length);
}

void EepromStorage::purge_ephemeris() {
    l1if_c_eeprom_purge_ephemeris();
}

void EepromStorage::purge_almanac() {
    l1if_c_eeprom_purge_almanac();
}
