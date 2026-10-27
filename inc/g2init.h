#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t  CACODE[1023];
    int8_t   CODE[1023];
    uint16_t G2[1023];
    uint16_t G1[1023];
    uint16_t F10;
    uint16_t F10I;
    uint8_t  prn;
} g2init_t;

// Precomputes the full 1023-chip C/A sequence and all G1/G2 LFSR seed states for the given PRN
void g2init(g2init_t *ctx, uint8_t prn);

#ifdef __cplusplus
}
#endif