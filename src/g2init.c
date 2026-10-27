#include "g2init.h"
#include <stdint.h>
#include <string.h>

static const uint16_t GPSDelays[37] __attribute__((unused)) = {
    5, 6, 7, 8, 17, 18, 139, 140, 141, 251, 252,
    254, 255, 256, 257, 258, 469, 470, 471, 472, 473, 474, 509, 512, 513, 514,
    515, 516, 859, 860, 861, 862, 863, 950, 947, 948, 950
};

static const uint16_t GPSF10[37] = {
    01440, 01620, 01710, 01744, 01133, 01455,
    01131, 01454, 01626, 01504, 01642, 01750, 01764, 01772, 01775, 01776,
    01156, 01467, 01633, 01715, 01746, 01763, 01063, 01706, 01743, 01761, 01770,
    01774, 01127, 01453, 01625, 01712, 01745, 01713, 01134, 01456, 01713
};

static const uint16_t SBASDelays[39] __attribute__((unused)) = {
    145, 175, 52, 21, 237, 235, 886, 657, 634,
    762, 355, 1012, 176, 603, 130, 359, 595, 68, 386, 797, 456, 499, 883, 307,
    127, 211, 121, 118, 163, 628, 853, 484, 289, 811, 202, 1021, 463, 568, 904
};

static const uint16_t SBASF10[39] = {
    00671, 00536, 01510, 01545, 00160, 00701,
    00013, 01060, 00245, 00527, 01436, 01226, 01257, 00046, 01071, 00561,
    01037, 00770, 01327, 01472, 00124, 00366, 00133, 00465, 00717, 00217,
    01742, 01422, 01442, 00523, 00736, 01635, 00136, 00273, 01026, 00003
};

#define TAP1    0x0200
#define TAP2    0x0100
#define TAP3    0x0080
#define TAP6    0x0010
#define TAP8    0x0004
#define TAP9    0x0002
#define TAP10   0x0001

static inline uint16_t flip_bits(uint16_t number) {
    return ((number & 0x0001) << 9) | ((number & 0x0002) << 7) | ((number & 0x0004) << 5)
         | ((number & 0x0008) << 3) | ((number & 0x0010) << 1) | ((number & 0x0020) >> 1)
         | ((number & 0x0040) >> 3) | ((number & 0x0080) >> 5) | ((number & 0x0100) >> 7)
         | ((number & 0x0200) >> 9);
}

void g2init(g2init_t *ctx, uint8_t prn) {
    ctx->prn = prn;

    uint16_t G1 = 0x03FF;
    uint16_t G2 = 0x0000;

    if (prn < 40 && prn > 0) {
        G2 = flip_bits(GPSF10[prn - 1] ^ 0x3FF);
    } else if (prn >= 120 && prn <= 158) {
        G2 = flip_bits(SBASF10[prn - 120] ^ 0x3FF);
    }

    for (uint16_t idx = 0; idx < 1023; idx++) {
        ctx->G1[idx] = G1;
        ctx->G2[idx] = G2;

        uint8_t chip = ((G1 & TAP10) ^ (G2 & TAP10)) ? 1 : 0;
        ctx->CACODE[idx] = chip;
        ctx->CODE[idx]   = (chip == 1) ? 1 : -1;

        uint16_t g1_fb = ((G1 & TAP3) >> 7) ^ (G1 & TAP10);
        G1 = (G1 >> 1) | (g1_fb << 9);

        uint16_t g2_fb = ((G2 & TAP2) >> 8) ^ ((G2 & TAP3) >> 7) ^ ((G2 & TAP6) >> 4) ^
                        ((G2 & TAP8) >> 2) ^ ((G2 & TAP9) >> 1) ^ (G2 & TAP10);
        G2 = (G2 >> 1) | (g2_fb << 9);
    }

    // Populate standard F10 chips and inverse
    ctx->F10 = (ctx->CACODE[0] << 9) | (ctx->CACODE[1] << 8) | (ctx->CACODE[2] << 7) |
               (ctx->CACODE[3] << 6) | (ctx->CACODE[4] << 5) | (ctx->CACODE[5] << 4) |
               (ctx->CACODE[6] << 3) | (ctx->CACODE[7] << 2) | (ctx->CACODE[8] << 1) | ctx->CACODE[9];

    ctx->F10I = (ctx->CACODE[0] << 0) | (ctx->CACODE[1] << 1) | (ctx->CACODE[2] << 2) |
                (ctx->CACODE[3] << 3) | (ctx->CACODE[4] << 4) | (ctx->CACODE[5] << 5) |
                (ctx->CACODE[6] << 6) | (ctx->CACODE[7] << 7) | (ctx->CACODE[8] << 8) | (ctx->CACODE[9] << 9);
}