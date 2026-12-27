// SPDX-License-Identifier: AGPL-3.0-or-later
/* A low-pass on a combined complex stream before its phase is taken (setting channel_filter). The picture's FM fills
 * about +-5 MHz of the 15.36 MS/s stream; the noise beyond it goes into the phase too, and with it clicks. Any combiner
 * can feed it: it writes I and Q as int16 into iqlp_i/iqlp_q, and gets IQP_FMT_PHASE8 bytes 3 samples late. */
#ifndef ANALOG_IQLP_H
#define ANALOG_IQLP_H
#include <stdint.h>

#define IQLP_MAX 8192           /* samples a call */
#define IQLP_HIST 80            /* the previous call's last ones, before them: the filter needs 6, follow.c the rest */
typedef struct { int16_t i[IQLP_HIST + IQLP_MAX], q[IQLP_HIST + IQLP_MAX]; int have; } iqlp_t;

void iqlp_reset(iqlp_t *s);
static inline int16_t *iqlp_i(iqlp_t *s) { return s->i + IQLP_HIST; }
static inline int16_t *iqlp_q(iqlp_t *s) { return s->q + IQLP_HIST; }
/* the n samples written there (n <= IQLP_MAX) into n phase bytes, each that of the sample 3 before */
void iqlp_phase(iqlp_t *s, int n, const uint8_t *lut, uint8_t *ph);
/* n samples of [I Q] int8 (IQP_FMT_IQ8_MRC4) into them, scaled up to the filter's 16 bits;
 * `up`: how many bits finer they are, which may change from call to call */
void iqlp_load8(iqlp_t *s, const int8_t *iq, int n, int up);
/* their phase bytes without the filter, so not late */
void iqlp_bare(const iqlp_t *s, int n, const uint8_t *lut, uint8_t *ph);
/* The same a part at a time, so that the first bytes of a block can be handed on while the rest is made: samples
 * [from, to) of the n written, into ph[from .. to) (the same bytes, wherever the parts begin). After the last part of
 * iqlp_phase_part: iqlp_kept(n), which keeps the block's end for the next one's beginning. */
void iqlp_phase_part(iqlp_t *s, int from, int to, const uint8_t *lut, uint8_t *ph);
void iqlp_bare_part(const iqlp_t *s, int from, int to, const uint8_t *lut, uint8_t *ph);
void iqlp_kept(iqlp_t *s, int n);
/* For follow.c: the same bytes `late` samples later (3 + late <= IQLP_HIST - 3), once iqlp_begin has seen the block's first
 * sample. Neither changes the state */
void iqlp_begin(iqlp_t *s);
void iqlp_late_part(const iqlp_t *s, int from, int to, int late, const uint8_t *lut, uint8_t *ph);
/* Adds the power of the 8 samples from `at` (-IQLP_HIST + 3 or later), and that of what the filter takes away of them */
void iqlp_meter(const iqlp_t *s, int at, uint64_t *all, uint64_t *taken);
void iqlp_bare_late_part(const iqlp_t *s, int from, int to, int late, const uint8_t *lut, uint8_t *ph);
#endif
