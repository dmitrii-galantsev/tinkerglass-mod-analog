// SPDX-License-Identifier: AGPL-3.0-or-later
/* The goggles' two antennas in the headband. The radio has four receivers for six antennas: two belong to the crossed pair
 * in the middle, and each of the other two has a switch between a fold-out antenna and one in the headband. Stock picks with
 * them for O4; analog left them on the fold-outs. The hook (hook.c) looks at the antenna not in use for 70 us inside the
 * vertical blanking, one side a field, and keeps the one that makes the sum of all four receivers larger.
 * Pure: shared by the hook (integers only, no 64-bit division), the goggles and test/headband_test.c. */
#ifndef ANALOG_HEADBAND_H
#define ANALOG_HEADBAND_H
#ifndef IQP_NO_STDINT
#include <stdint.h>
#endif

#ifndef HB_FN                   /* the hook has little room: one copy of each */
#define HB_FN static inline
#endif

#define HB_SIDES   2
#define HB_LANE(s) (2 + (s))    /* the receiver behind a switch: A2 left, A3 right (iq_pack.h's lanes) */

/* ---- The blanking ----
 * The goggles know where the fields are, the hook has the switch: each stream request carries the start of a field (its
 * line 0, the decoder's) as a sample position of the stream, and the field's length. A request is up to 100 ms old when
 * the last of its fields comes: 6 times half a unit of the length is 3 us. */
#define HB_LINE    976u         /* samples */
#define HB_OPEN    (4u * HB_LINE)       /* a look begins from here, the broad pulses over ... */
#define HB_CLOSE   (10u * HB_LINE)      /* ... to here. The first line drawn is 20 (NTSC) or 23 (PAL). A look and what follows from it
                                         * take HB_LASTS, and after a change the combining has its new weights within a block, 4
                                         * lines (cp_mrc4.h) */
#define HB_LASTS   4000u        /* samples at most: 1645 and 2331 (measured on 2300 looks, 2026-12-14) */
#define HB_NONE    0u           /* length: the fields are not known, no looks */
#define HB_HOME    1u           /* the fields will not be known: back on the fold-outs, or the last choice would stay for good */
#define HB_FREE    0xffffu      /* no picture to spoil: a look every HB_FREE_N samples, so that one may come back */
#define HB_FREE_N  256000u
#define HB_NEVER   0xffffffffu

/* In the request: the length in 16 samples above the frame count (a0), the position in 16 samples above the mask (a1) */
static inline uint32_t hb_a0(uint32_t frames, uint32_t len16) { return (frames & 0xffffu) | len16 << 16; }
static inline uint32_t hb_a1(uint32_t mask, uint32_t at) { return (mask & 0xffu) | (at >> 4) << 8; }
/* The position nearest to `now` that a1 means (it carries 28 bits of it: 17 s) */
static inline uint32_t hb_at(uint32_t a1, uint32_t now)
{
    return now + (uint32_t)((int32_t)((((a1 >> 8) << 4) - now) << 4) >> 4);
}

/* Samples until `next`, the first position a look may have again; 0: it has passed. After 140 s without a look it seems to
 * lie ahead once more: no look is ever put off by so much */
static inline uint32_t hb_later(uint32_t next, uint32_t now) { return next - now <= 2u * HB_FREE_N ? next - now : 0u; }

/* Samples from `now` until the next look may begin, and in *room how many are left then. HB_NEVER: not known */
HB_FN uint32_t hb_wait(uint32_t now, uint32_t at, uint32_t len16, uint32_t *room)
{
    *room = HB_CLOSE - HB_OPEN;
    if (len16 == HB_FREE) return 0u;
    const uint32_t len = len16 << 4;
    if (len < 200000u) return HB_NEVER;
    int32_t d = (int32_t)(now - at);
    if (d < -2 * (int32_t)len || d > 32 * (int32_t)len) return HB_NEVER;    /* half a second without news */
    while (d >= (int32_t)HB_CLOSE) d -= (int32_t)len;
    if (d < (int32_t)HB_OPEN) return (uint32_t)((int32_t)HB_OPEN - d);
    *room = HB_CLOSE - (uint32_t)d;
    return 0u;
}

/* Core cycles in so many samples (under 1.5 million), `ms` of them in a millisecond (15360 samples) */
static inline uint32_t hb_cycles(uint32_t samples, uint32_t ms) { return (samples >> 4) * (ms >> 4) / 60u; }

/* ---- A look ---- */
#define HB_SETTLE  320u         /* samples after the switch that do not count: 1 us to go over, 10 to 20 until level and phase
                                 * stand (measured 2026-12-14) */
#define HB_TAKE    768u         /* and that do: 50 us */
#define HB_STEP    4u           /* every so many */

/* The four receivers over HB_TAKE samples against one of them: power, and the product with the reference */
typedef struct { int32_t p[4], re[4], im[4]; } hb_sum_t;

static inline void hb_sample(hb_sum_t *s, uint32_t w01, uint32_t w23, int ref)
{
    const uint32_t w[2] = { w01, w23 };
    const uint32_t r = w[ref >> 1] >> (16 * (ref & 1));
    const int32_t ri = (int8_t)r, rq = (int8_t)(r >> 8);
    for (int a = 0; a < 4; a++) {
        const uint32_t x = w[a >> 1] >> (16 * (a & 1));
        const int32_t i = (int8_t)x, q = (int8_t)(x >> 8);
        s->p[a] += i * i + q * q;
        s->re[a] += i * ri + q * rq;
        s->im[a] += q * ri - i * rq;
    }
}

/* The reference: the strongest receiver other than the one looked at */
static inline int hb_ref(const volatile uint32_t p[4], int side)
{
    int r = 0;
    for (int a = 1; a < 4; a++) if (a != HB_LANE(side) && p[a] > p[r]) r = a;
    return r;
}

/* The part of an antenna's power that is the transmitter's: what it has in common with the reference. Noise of its own, or
 * of something near the goggles, does not count for it: noise alone has 1/192 of its power in common with anything
 * by chance (so many samples), six times that is taken off. Values under 2^15. */
HB_FN int32_t hb_signal(const hb_sum_t *s, int a, int ref, uint32_t sh)
{
    const int32_t re = s->re[a] >> sh, im = s->im[a] >> sh, p = s->p[ref] >> sh;
    const int32_t x = p > 0 ? (int32_t)((uint32_t)(re * re + im * im) / (uint32_t)p) - (s->p[a] >> sh >> 5) : 0;
    return x > 0 ? x : 0;
}

#define HB_ONE     4096
/* What the other antenna would do to the sum of the four receivers: (other - present) / the larger of the two sums, in
 * 1 / HB_ONE. The same size with the two in each other's place. 0 as well when nothing is common to the receivers: noise. */
HB_FN int32_t hb_gain(const hb_sum_t *now, const hb_sum_t *other, int side, int ref)
{
    uint32_t sh = 0u;
    int32_t top = 1, others = 0;
    for (int a = 0; a < 4; a++) { if (now->p[a] > top) top = now->p[a]; if (other->p[a] > top) top = other->p[a]; }
    while (top >> sh > 32767) sh++;
    for (int a = 0; a < 4; a++) if (a != HB_LANE(side) && a != ref) others += hb_signal(now, a, ref, sh);
    const int32_t x = hb_signal(now, HB_LANE(side), ref, sh), y = hb_signal(other, HB_LANE(side), ref, sh), m = x > y ? x : y;
    const int32_t own = now->p[ref] >> sh;
    if ((others + m) * 8 <= own) return 0;
    return (y - x) * HB_ONE / (own + others + m);
}

/* ---- The choice ----
 * The average of the last 8 looks (a quarter of a second; of a new antenna from its 4th on) decides, so that a fade of a moving quad does not, and from 5 % of the
 * whole signal on: an antenna that adds nothing to it is not worth a change. Simulated with fading at 10 m/s and antennas
 * 6 dB apart: 1.2 to 1.3 dB more in the weakest tenth of the time, of 1.8 to 2.0 with a perfect choice; a first flight had 0.14 dB. */
#define HB_AVG     3            /* 2^3 looks */
#define HB_CHANGE  205          /* of HB_ONE */

typedef struct { int32_t avg[HB_SIDES]; uint8_t n[HB_SIDES], on[HB_SIDES]; } hb_t;     /* on: the headband's is in use */

/* The switch was found where it was not left (a new receive window puts both on the fold-outs) */
static inline void hb_found(hb_t *h, int side, uint32_t on)
{
    if (h->on[side] == on) return;
    h->on[side] = (uint8_t)on; h->avg[side] = 0; h->n[side] = 0;
}

/* A look's hb_gain. Returns 1: change over, already in h->on */
static inline int hb_look(hb_t *h, int side, int32_t gain)
{
    int32_t *const avg = &h->avg[side];
    if (h->n[side] < (1 << HB_AVG)) h->n[side]++;
    *avg += (gain - *avg) / h->n[side];
    if (h->n[side] < (1 << (HB_AVG - 1)) || *avg <= HB_CHANGE) return 0;
    h->on[side] ^= 1u;
    *avg = -*avg;
    return 1;
}

/* ---- What a look and a change mean for the weights ----
 * A frame with samples of a look in it leaves them alone, the frame of a change and the one after it take fresh ones */
enum { HB_SMOOTH, HB_KEEP, HB_FRESH };          /* cp_mrc4.h's CP_W_* */
#define HB_SLACK   512u         /* samples: the cycle counter against the ring, over a field */
typedef struct { uint32_t from, to, fresh_from, fresh; } hb_marks_t;    /* stream positions; fresh: a change is marked */

/* For the `n` samples from `pos` on; called once a frame, in order */
static inline uint32_t hb_how(hb_marks_t *m, uint32_t pos, uint32_t n)
{
    const uint32_t end = pos + n;
    if (m->fresh && (int32_t)(end - m->fresh_from) > 0) {
        if ((int32_t)(pos - m->fresh_from) >= 0) m->fresh = 0u;
        return HB_FRESH;
    }
    return (int32_t)(end - m->from) > 0 && (int32_t)(m->to - pos) > 0 ? HB_KEEP : HB_SMOOTH;
}

/* ---- The report ---- in the top bytes of an IQP_FMT_IQ8_MRC4 frame's second and third word (iq_pack.h) */
/* used: at the look the headband's was in use at that side; gain: of hb_gain, in 1 / 128. Both from before any change it led to */
typedef struct { uint8_t on[HB_SIDES], looked, side, used; int gain; } hb_report_t;
static inline uint32_t hb_word1(const hb_t *h, int looked, int side, int used)
{
    return (uint32_t)(h->on[0] | h->on[1] << 1 | (looked ? 4 : 0) | side << 3 | used << 4) << 24;
}
static inline uint32_t hb_word2(int32_t gain)
{
    const int32_t g = gain / (HB_ONE / 128);
    return (uint32_t)((g > 127 ? 127 : g < -127 ? -127 : g) & 0xff) << 24;
}
static inline hb_report_t hb_report(uint32_t w1, uint32_t w2)
{
    const uint32_t b = w1 >> 24;
    return (hb_report_t){ { (uint8_t)(b & 1u), (uint8_t)(b >> 1 & 1u) }, (uint8_t)(b >> 2 & 1u), (uint8_t)(b >> 3 & 1u), (uint8_t)(b >> 4 & 1u), (int8_t)(w2 >> 24) };
}
#endif
