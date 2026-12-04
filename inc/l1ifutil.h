#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

#define PKT_TYPE_USB_DATA     0x01
#define PKT_TYPE_CMD_LEGACY   0x02
#define PKT_TYPE_BVF_DATA     0x03
#define PKT_TYPE_TRK_SNAP     0x10  // 1 kHz TrackingEpochSnapshot payload
#define PKT_TYPE_PVT_JSON     0x11  // 5 Hz JSON PVT payload
#define PKT_TYPE_CMD_CH_CTRL  0x20  // Inbound ChannelControlCommand payload
#define PKT_TYPE_CMD_NCO_UPD  0x21  // Inbound channel_nco_update_t payload
#define PKT_TYPE_CMD_ASCII    0x22  // Inbound ASCII C2 command string

#pragma pack(push, 1)
struct RFE_Header_t {
    uint8_t  pkt_type;
    uint32_t fs_rate;
    uint32_t unix_time;
    uint32_t sample_tick;
    uint32_t seq_num;
    char     dev_tag[16];
    uint16_t payload_len;
} __attribute__((packed));
#pragma pack(pop)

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

#ifdef L1IF_BOARD_16368
#define L1IF_TCXO_HZ             16368000.0
#define L1IF_IF_HZ               4092000.0
#else
#define L1IF_TCXO_HZ             16367667.0
#define L1IF_IF_HZ               4123968.0
#endif
#define L1IF_HW_EPOCH_TICKS      16368.0
#define L1IF_HW_EPOCH_SEC        (L1IF_HW_EPOCH_TICKS / L1IF_TCXO_HZ)
#define L1IF_CODE_HZ             1023000.0
#define L1IF_CA_CHIPS            1023
#define L1IF_SAMPLES_PER_CHIP_D  (L1IF_TCXO_HZ / L1IF_CODE_HZ)
#define L1IF_SAMPLES_PER_MS_D    (L1IF_TCXO_HZ / 1000.0)
#define L1IF_NCO_SCALE_D         4294967296.0

#ifdef __cplusplus
extern "C" {
#endif

static inline uint32_t l1if_freq_to_nco_u32(double freq_hz) {
    double scaled = (freq_hz / L1IF_TCXO_HZ) * L1IF_NCO_SCALE_D;
    return (uint32_t)((int64_t)scaled);
}

static inline float l1if_epoch_to_chips_f(uint32_t timestamps_reg) {
    return (float)(timestamps_reg & 0xFFFFU) / (float)L1IF_SAMPLES_PER_CHIP_D;
}

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus
namespace RxConf {
    constexpr int    CA_CHIPS          = L1IF_CA_CHIPS;
    constexpr int    SAMPLES_PER_CHIP  = 16;
    constexpr int    SAMPLES_PER_MS    = 16368;
    constexpr int    PCS_FFT_SIZE      = 16384;

    constexpr float  DEF_SAMPLE_RATE   = (float)L1IF_TCXO_HZ;
    constexpr double TCXO_HZ           = L1IF_TCXO_HZ;
    constexpr double SAMPLES_PER_CHIP_D= L1IF_SAMPLES_PER_CHIP_D;

    constexpr double CODE_FREQ_HZ      = L1IF_CODE_HZ;
    constexpr double L1_IF_HZ          = L1IF_IF_HZ;

    constexpr int    EPL_PROMPT_BIT    = 32;
    constexpr int    EPL_EARLY_BIT     = 24;
    constexpr int    EPL_LATE_BIT      = 40;

    constexpr int    CHIP_TRAVEL_DELAY = 0;
}
#endif
