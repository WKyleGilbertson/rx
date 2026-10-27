#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

#define PKT_TYPE_USB_DATA 0x01
#define PKT_TYPE_BVF_DATA 0x03

struct RFE_Header_t {
    uint8_t pkt_type;
    uint32_t fs_rate;
    uint32_t unix_time;
    uint32_t sample_tick;
    uint32_t seq_num;
    char dev_tag[16];
    uint16_t payload_len;
} __attribute__((packed));

struct TimeTrio {
    uint32_t unixSecond;
    uint16_t msCount;
    uint8_t  fracMS;
};

struct ComplexSample {
    int16_t i;
    int16_t q;
};

struct UnpackEntry {
    struct ComplexSample s0;
    struct ComplexSample s1;
};

struct HotStartNavState {
    uint32_t magic;
    double   last_lat_deg;
    double   last_lon_deg;
    float    last_alt_m;
    uint32_t rtc_unix_sec;
    float    tcxo_drift_ppb;
    uint32_t valid_prn_mask;
    uint32_t checksum;
} __attribute__((packed));

#ifdef __cplusplus
extern "C" {
#endif

const struct UnpackEntry* GetLUT_FNHN(void);
const struct UnpackEntry* GetLUT_FNLN(void);
const struct UnpackEntry* GetLUT_BVF(void);

static inline void unpackL1IF_LUT(uint8_t b, const struct UnpackEntry* lut, struct ComplexSample* out0, struct ComplexSample* out1) {
    const struct UnpackEntry* entry = &lut[b];
    *out0 = entry->s0;
    *out1 = entry->s1;
}

struct TimeTrio get_timeData(uint32_t unixSeconds, uint32_t sampleTick, uint32_t Fs);
bool save_hotstart_state(const struct HotStartNavState *st);
bool load_hotstart_state(struct HotStartNavState *st);

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus
struct ReceiverConfig {
    static constexpr double L1_IF_HZ       = 4092000.0;
    static constexpr double DEF_SAMPLE_RATE = 16368000.0;
    static constexpr int    SAMPLES_PER_MS = 16368;
    static constexpr int    PCS_FFT_SIZE   = 16384;
    static constexpr double SAMPLES_PER_CHIP = 16.0;
    static constexpr double CODE_FREQ_HZ   = 1023000.0;
    static constexpr int    CA_CHIPS       = 1023;
};
#endif