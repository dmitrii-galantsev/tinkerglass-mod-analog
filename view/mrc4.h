// SPDX-License-Identifier: AGPL-3.0-or-later
/* Four antennas into one phase stream (IQP_FMT_IQ8X4 frames: each sample [I0 Q0 I1 Q1 I2 Q2 I3 Q3] as int8, as the
 * radio's dump engine writes them for three or four antennas), with the weights of hook/cp_mrc4.h. */
#ifndef ANALOG_MRC4_H
#define ANALOG_MRC4_H
#include <stdint.h>
#include "../hook/cp_mrc4.h"

typedef struct {
    cp_mrc4_t w;
    float p[4];                 /* each antenna's power, for the HUD */
    int dc;                     /* the samples' bias, -dc/4 in I and Q (the dump's >> 4, and at 20 MHz the averaging, round down) */
} mrc4_t;

void mrc4_reset(mrc4_t *m);
/* s: n samples of 8 bytes; phase bytes (as IQP_FMT_PHASE8) into ph */
void mrc4_phase(mrc4_t *m, const int8_t *s, int n, const uint8_t *lut, uint8_t *ph);
/* the same combined samples as I and Q (for iqlp.h), before their phase is taken */
void mrc4_iq(mrc4_t *m, const int8_t *s, int n, int16_t *yi, int16_t *yq);
#endif
