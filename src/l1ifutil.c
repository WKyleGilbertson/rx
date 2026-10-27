#define _GNU_SOURCE
#include "l1ifutil.h"
#include <fcntl.h>
#include <unistd.h>
#include <string.h>

struct TimeTrio get_timeData(uint32_t unixSeconds, uint32_t sampleTick, uint32_t Fs) {
    struct TimeTrio tme3;
    uint16_t samples_per_ms = (uint16_t)(Fs / 1000);
    uint8_t packets_per_ms = (uint8_t)(samples_per_ms / 2046);
    uint16_t current_packet_in_second = (sampleTick % Fs) / 2046;
    tme3.msCount = (uint16_t)(current_packet_in_second / packets_per_ms);
    tme3.fracMS = (uint8_t)(current_packet_in_second % packets_per_ms);
    tme3.unixSecond = unixSeconds;
    return tme3;
}

static int16_t map_bits(uint8_t m, uint8_t s) {
    int16_t val = (s == 0) ? 1 : -1;
    if (m != 0) val *= 3;
    return val;
}

static struct UnpackEntry fnhn_lut[256];
static struct UnpackEntry fnln_lut[256];
static struct UnpackEntry bvf_lut[256];
static int lut_initialized = 0;

static void init_luts(void) {
    if (lut_initialized) return;
    for (int b = 0; b < 256; ++b) {
        fnhn_lut[b].s0.i = map_bits((b >> 4) & 1, (b >> 5) & 1);
        fnhn_lut[b].s0.q = map_bits((b >> 6) & 1, (b >> 7) & 1);
        fnhn_lut[b].s1.i = map_bits((b >> 0) & 1, (b >> 1) & 1);
        fnhn_lut[b].s1.q = map_bits((b >> 2) & 1, (b >> 3) & 1);

        fnln_lut[b].s0.i = map_bits((b >> 0) & 1, (b >> 1) & 1);
        fnln_lut[b].s0.q = map_bits((b >> 2) & 1, (b >> 3) & 1);
        fnln_lut[b].s1.i = map_bits((b >> 4) & 1, (b >> 5) & 1);
        fnln_lut[b].s1.q = map_bits((b >> 6) & 1, (b >> 7) & 1);

        bvf_lut[b].s0.q = map_bits((b >> 0) & 1, (b >> 1) & 1);
        bvf_lut[b].s0.i = map_bits((b >> 2) & 1, (b >> 3) & 1);
        bvf_lut[b].s1.q = map_bits((b >> 4) & 1, (b >> 5) & 1);
        bvf_lut[b].s1.i = map_bits((b >> 6) & 1, (b >> 7) & 1);
    }
    lut_initialized = 1;
}

const struct UnpackEntry* GetLUT_FNHN(void) { init_luts(); return fnhn_lut; }
const struct UnpackEntry* GetLUT_FNLN(void) { init_luts(); return fnln_lut; }
const struct UnpackEntry* GetLUT_BVF(void) { init_luts(); return bvf_lut; }

bool save_hotstart_state(const struct HotStartNavState *st) {
    int fd = open("/sys/class/rtc/rtc0/device/userram", O_WRONLY);
    if (fd < 0) return false;
    ssize_t w = pwrite(fd, st, sizeof(*st), 0);
    close(fd);
    return w == sizeof(*st);
}

bool load_hotstart_state(struct HotStartNavState *st) {
    int fd = open("/sys/class/rtc/rtc0/device/userram", O_RDONLY);
    if (fd < 0) return false;
    ssize_t r = pread(fd, st, sizeof(*st), 0);
    close(fd);
    return (r == sizeof(*st) && st->magic == 0x484F5453);
}