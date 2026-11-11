#pragma once
#include <string>
#include "l1if_hal.h"
#include "NavTypes.hpp"

class NvramStorage {
public:
    static std::string find_nvram_path() {
        return std::string(hal_nvram_find_path());
    }
    static bool save(HotStartNavState st) {
        return hal_nvram_save(st);
    }
    static bool load(HotStartNavState &st) {
        return hal_nvram_load(&st);
    }
    static bool purge() {
        return hal_nvram_purge();
    }
};