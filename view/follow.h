// SPDX-License-Identifier: AGPL-3.0-or-later
/* The carrier follower for a weak signal (setting weak_recovery): between a combined stream's channel filter (iqlp.h)
 * and the decoder, instead of the filter's phase. The idea is from fpvDROID by Auburn, written anew.
 *
 * Noise makes clicks when it is as strong as the carrier in the band the phase is taken in, and the picture's FM needs
 * a wide band only because the carrier moves. So: measure where the carrier is over 2 us, turn the samples back by it, and
 * what is left fits a band a third as wide; take the phase there, and add the turn again. FOLLOW.md: how, and how much.
 *
 * In place of iqlp_phase_part/iqlp_bare_part and iqlp_kept, on the same iqlp_t. The bytes come FOLLOW_LATE samples late
 * whether it follows or not, and are the filter's own, unchanged, while it does not: at a strong signal, and where there
 * is no carrier. Wherever the blocks and the parts begin, the bytes are the same. */
#ifndef ANALOG_FOLLOW_H
#define ANALOG_FOLLOW_H
#include "iqlp.h"

#define FOLLOW_LATE 28          /* samples, 1.8 us; the channel filter's 3 are among them */
#define FOLLOW_SPAN 2048        /* samples: how often it decides */
#define FOLLOW_CELL 8           /* samples to a measured frequency */

/* C/N as follow_t has it: 1/256 of a doubling in 10 MHz, so 85 to a dB */
#define FOLLOW_DB(db) ((int)((db) * 85.04))
#define FOLLOW_NONE (-32768)    /* nothing measured yet */

typedef struct {
#define FOLLOW_ROOM 80                 /* past the last sample, for vectors */
    /* these, as iqlp_t's, with IQLP_HIST samples of the block before in front */
    int8_t i[IQLP_HIST + IQLP_MAX + FOLLOW_ROOM], q[IQLP_HIST + IQLP_MAX + FOLLOW_ROOM];      /* the samples in 8 bits */
    int8_t wi[IQLP_HIST + IQLP_MAX + FOLLOW_ROOM], wq[IQLP_HIST + IQLP_MAX + FOLLOW_ROOM];    /* turned back */
    uint8_t turn[IQLP_HIST + IQLP_MAX + FOLLOW_ROOM];                                /* by this, 256 to a turn */
    int next;                   /* the next cell's first sample, from the block's first */
    int16_t ci[3], cq[3];       /* the last cells' products */
    int16_t c1i[3], c1q[3];     /* and at lag 1, beside lag 2 */
    int16_t freq;               /* where the last turned cell ended: 512 to a turn a sample */
    uint16_t theta;             /* and its turn, 65536 to one */
    unsigned pos;               /* the block's first sample in its FOLLOW_SPAN */
    /* the decision, for a whole FOLLOW_SPAN */
    int go;                     /* follow */
    int primed;                 /* i ... theta hold the samples before */
    int lag, shift, taps;
    int cn, slow;               /* C/N, and its mean over 7 ms */
    int weak, lost;             /* not a strong signal; no carrier */
    int burst;                  /* spans far over the signal's power so far */
    int dropped;                /* spans for which it still counts as gone at once */
    uint64_t all, taken;         /* this FOLLOW_SPAN's power, and what the channel filter took of it */
    unsigned groups;
    int64_t s_all, s_taken, m_all, m_taken;     /* a sample's, the mean of about 2 spans and of 8 */
} follow_t;

void follow_reset(follow_t *f);                 /* another stream */
/* Samples are missing before the next block (iqlp_reset goes with it): what was measured stays */
void follow_gap(follow_t *f);
/* Samples [from, to) of those written to s; `filter`: the channel filter where it does not follow, else the bare phase */
void follow_part(follow_t *f, iqlp_t *s, int from, int to, int filter, const uint8_t *lut, uint8_t *ph);
void follow_kept(follow_t *f, iqlp_t *s, int n);
/* The sync tip's noise a phase step would have at this C/N without the follower, in 1/65536 turn a sample; 0 while it does
 * not follow. The decoder judges the signal by that noise (weak_picture), and the follower takes it away. */
int follow_noise(const follow_t *f);
#endif
