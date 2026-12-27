// SPDX-License-Identifier: AGPL-3.0-or-later
#include "follow.h"
#include "phase16.h"
#include <string.h>

#if defined(__aarch64__) && !defined(CVBS_NO_NEON)
#define NEON 1
#endif

enum { CELL = FOLLOW_CELL, SPAN = FOLLOW_SPAN, BATCH = 64 /* cells */ };
#define AT IQLP_HIST            /* the block's first sample in the buffers */

/* What is left of the stream once turned back goes through c[0] x[0] + c[1] x[+-1] + c[2] x[+-2] + c[3] x[+-4], in 1/128:
 * a low-pass of 1.3 MHz at 5 dB, 2 at 9, with the NTSC colour carrier's band (3.6 MHz) lifted by
 * less the weaker the signal. Longer and steeper filters take fewer sparks and more of the OSD: a letter's edge that
 * does not get through turns the phase over. */
static const int8_t TAPS[6][4] = {
    { 48, 28, 4, 8 }, { 52, 28, 2, 8 }, { 56, 29, 0, 7 }, { 60, 30, -3, 7 }, { 62, 31, -5, 7 },
    { 0 },                      /* no row: left_phase loads 8 bytes */
};
#define TAPS_FROM 5             /* dB */

/* Follow below 7 dB. From there up the plain phase has few clicks left to lose and the narrow filter only takes from the picture:
 * against a known one, with the air's own noise and Wi-Fi, 3 dB over the edge OSD letters keep 64 to 67 % of their contrast, not 58 to 60 */
#define WEAK_IN FOLLOW_DB(7)
#define WEAK_OUT FOLLOW_DB(9)
#define CLICKS_FROM FOLLOW_DB(13)       /* the plain phase has clicks from here down */
#define LOST_IN FOLLOW_DB(-4)   /* no carrier: following noise draws blobs that no later stage knows for noise */
#define LOST_OUT FOLLOW_DB(-2.5)
#define DROP_FROM FOLLOW_DB(4)  /* gone from this much */
#define DROP_TO FOLLOW_DB(-2)   /* to this, at once */
/* A Wi-Fi beacon of 0.4 ms at 100 times the picture's power stayed in the means for 75 lines, which were not followed: what comes
 * at once with over 4 times the power is left out of them. For so long at most: then it is the signal */
#define BURST_SPANS 48
#define DROP_SPANS 16           /* until m_all and m_taken know that it is lost: f->slow falls below DROP_FROM before */
#define LAG2_IN FOLLOW_DB(3)    /* the mean C/N below which products 2 samples apart measure better than 1 apart */
#define LAG2_OUT FOLLOW_DB(4)

/* e^(-j 2 pi k / 64) in 1/127: cos, and sin a quarter on */
static const int8_t COS[64] = {
    127, 126, 125, 122, 117, 112, 106, 98, 90, 81, 71, 60, 49, 37, 25, 12, 0, -12, -25, -37, -49, -60, -71, -81, -90, -98, -106, -112, -117, -122, -125, -126,
    -127, -126, -125, -122, -117, -112, -106, -98, -90, -81, -71, -60, -49, -37, -25, -12, 0, 12, 25, 37, 49, 60, 71, 81, 90, 98, 106, 112, 117, 122, 125, 126,
};

static inline int sat8(int v) { return v > 127 ? 127 : v < -128 ? -128 : v; }

/* log2 in 1/256, to 0.01 */
static int lg(uint64_t v)
{
    if (!v) return 0;
    const int e = 63 - __builtin_clzll(v), f = (int)((e >= 8 ? v >> (e - 8) : v << (8 - e)) & 255);
    return e * 256 + f + f * (256 - f) * 88 / 65536;
}

/* ---- the kernels, each with NEON and in C: the same bytes. NEON makes some values past the n asked for; the buffers
 * have room, and the next call writes over them. */

/* n samples into 8 bits */
static void narrow(const int16_t *x, int8_t *y, int n, int shift)
{
    int k = 0;
#ifdef NEON
    const int16x8_t by = vdupq_n_s16((int16_t)-shift);
    for (; k + 32 <= n; k += 32) {      /* two at once: one waits for itself on this core */
        const int16x8_t a = vrshlq_s16(vld1q_s16(x + k), by), b = vrshlq_s16(vld1q_s16(x + k + 8), by), c = vrshlq_s16(vld1q_s16(x + k + 16), by), d = vrshlq_s16(vld1q_s16(x + k + 24), by);
        const int8x8_t e = vqmovn_s16(a), f = vqmovn_s16(c);
        vst1q_s8(y + k, vqmovn_high_s16(e, b)); vst1q_s8(y + k + 16, vqmovn_high_s16(f, d));
    }
    for (; k + 8 <= n; k += 8) vst1_s8(y + k, vqmovn_s16(vrshlq_s16(vld1q_s16(x + k), by)));
#endif
    for (; k < n; k++) y[k] = (int8_t)sat8((x[k] + (1 << shift >> 1)) >> shift);
}

/* For n cells from z: the sum of z[m + ahead] conj z[m - 1] over each one's 8 samples, / 16 */
static inline __attribute__((always_inline)) void products(const int8_t *i, const int8_t *q, int ahead, int n, int16_t *ci, int16_t *cq)
{
#ifdef NEON
    int8x16_t ip = vld1q_dup_s8(i - 1), qp = vld1q_dup_s8(q - 1), ix = vld1q_s8(i), qx = vld1q_s8(q);
    for (int c = 0; c < n; c += 4) {
        int32x4_t r[2], m[2];
#define TWO(h) do { \
            i += 16; q += 16; \
            const int8x16_t in = vld1q_s8(i), qn = vld1q_s8(q); \
            const int8x16_t ia = ahead ? vextq_s8(ix, in, 1) : ix, qa = ahead ? vextq_s8(qx, qn, 1) : qx, ib = vextq_s8(ip, ix, 15), qb = vextq_s8(qp, qx, 15); \
            const int16x8_t r0 = vmlal_s8(vmull_s8(vget_low_s8(ia), vget_low_s8(ib)), vget_low_s8(qa), vget_low_s8(qb)); \
            const int16x8_t r1 = vmlal_high_s8(vmull_high_s8(ia, ib), qa, qb); \
            const int16x8_t m0 = vmlsl_s8(vmull_s8(vget_low_s8(qa), vget_low_s8(ib)), vget_low_s8(ia), vget_low_s8(qb)); \
            const int16x8_t m1 = vmlsl_high_s8(vmull_high_s8(qa, ib), ia, qb); \
            r[h] = vpaddq_s32(vpaddlq_s16(r0), vpaddlq_s16(r1)); m[h] = vpaddq_s32(vpaddlq_s16(m0), vpaddlq_s16(m1)); \
            ip = ix; qp = qx; ix = in; qx = qn; } while (0)
        TWO(0); TWO(1);
#undef TWO
        vst1_s16(ci + c, vshrn_n_s32(vpaddq_s32(r[0], r[1]), 4)); vst1_s16(cq + c, vshrn_n_s32(vpaddq_s32(m[0], m[1]), 4));
    }
#else
    for (int c = 0; c < n; c++, i += CELL, q += CELL) {
        int32_t re = 0, im = 0;
        for (int m = 0; m < CELL; m++) {
            re += (int16_t)(i[m + ahead] * i[m - 1] + q[m + ahead] * q[m - 1]);
            im += (int16_t)(q[m + ahead] * i[m - 1] - i[m + ahead] * q[m - 1]);
        }
        ci[c] = (int16_t)(re >> 4); cq[c] = (int16_t)(im >> 4);
    }
#endif
}

/* The angle of the mean of four cells in a row, 256 to a turn; n of them */
static void angles(const int16_t *ci, const int16_t *cq, int n, const uint8_t *lut, uint8_t *a)
{
#ifdef NEON
#define BOX(c, j) vhaddq_s16(vhaddq_s16(vld1q_s16(c + (j)), vld1q_s16(c + (j) + 1)), vhaddq_s16(vld1q_s16(c + (j) + 2), vld1q_s16(c + (j) + 3)))
    for (int j = 0; j < n; j += 16) phase16(BOX(ci, j), BOX(cq, j), BOX(ci, j + 8), BOX(cq, j + 8), lut, a + j);
#undef BOX
#else
    for (int j = 0; j < n; j++) {
        const int re = ((ci[j] + ci[j + 1]) >> 1) + ((ci[j + 2] + ci[j + 3]) >> 1), im = ((cq[j] + cq[j + 1]) >> 1) + ((cq[j + 2] + cq[j + 3]) >> 1);
        a[j] = phase_of(re >> 1, im >> 1, lut);
    }
#endif
}

/* 512 to a turn a sample, from the angle over one sample and that over two. The second knows it to half a turn a sample
 * only: the one next to what the first says. a, a: the first alone */
static void frequencies(const uint8_t *a, const uint8_t *b, int n, int16_t *freq)
{
#ifdef NEON
    for (int c = 0; c < n; c += 8) {
        const uint8x8_t x = vld1_u8(a + c), one = vshl_n_u8(x, 1);
        const int16x8_t f = vshll_n_s8(vreinterpret_s8_u8(x), 1);
        vst1q_s16(freq + c, a == b ? f : vaddw_s8(f, vreinterpret_s8_u8(vsub_u8(vld1_u8(b + c), one))));
    }
#else
    for (int c = 0; c < n; c++) { const int one = 2 * (int8_t)a[c]; freq[c] = (int16_t)(a == b ? one : one + (int8_t)(uint8_t)(b[c] - one)); }
#endif
}

/* From the frequencies at the borders of n cells, freq[0 .. n], how each bends, and the turn at each border */
static void turns(const int16_t *freq, int n, int16_t *bend, uint16_t *theta)
{
#ifdef NEON
    const int16x8_t z = vdupq_n_s16(0);
    int16x8_t t = vdupq_n_s16((int16_t)theta[0]);
    for (int c = 0; c < n; c += 8) {
        const int16x8_t f = vld1q_s16(freq + c), d = vshrq_n_s16(vshlq_n_s16(vsubq_s16(vld1q_s16(freq + c + 1), f), 7), 7);
        vst1q_s16(bend + c, d);
        int16x8_t s = vaddq_s16(vshlq_n_s16(f, 10), vshlq_n_s16(d, 9));
        s = vaddq_s16(s, vextq_s16(z, s, 7)); s = vaddq_s16(s, vextq_s16(z, s, 6)); s = vaddq_s16(s, vextq_s16(z, s, 4));
        s = vaddq_s16(s, t);
        vst1q_s16((int16_t *)theta + c + 1, s);
        t = vdupq_laneq_s16(s, 7);
    }
#else
    for (int c = 0; c < n; c++) {
        const int d = ((freq[c + 1] - freq[c] + 256) & 511) - 256;
        bend[c] = (int16_t)d;
        theta[c + 1] = (uint16_t)(theta[c] + 1024 * freq[c] + 512 * d);
    }
#endif
}

/* n cells of z turned back. From cell to cell the frequency goes in a straight line, so the turn in a parabola:
 * theta[c] + 128 freq[c] k + 8 bend[c] k^2. It is used in steps of 1/64 turn, and `turn` keeps what was used, so that the
 * steps go in and out alike. */
static void back(const int8_t *i, const int8_t *q, int n, const uint16_t *theta, const int16_t *freq, const int16_t *bend, int8_t *wi, int8_t *wq, uint8_t *turn)
{
#ifdef NEON
    static const int16_t K1[8] = { 0, 128, 256, 384, 512, 640, 768, 896 }, K2[8] = { 0, 8, 32, 72, 128, 200, 288, 392 };
    const int16x8_t k1 = vld1q_s16(K1), k2 = vld1q_s16(K2);
    const int8x16x4_t cs = vld1q_s8_x4(COS);
    const uint8x16_t top = vdupq_n_u8(0xfc);
    for (int c = 0; c < n; c += 8, i += 64, q += 64, wi += 64, wq += 64, turn += 64) {
        const int16x8_t th = vld1q_s16((const int16_t *)theta + c), fr = vld1q_s16(freq + c), be = vld1q_s16(bend + c);
#define TURN(c) vreinterpretq_u8_s16(vmlaq_laneq_s16(vmlaq_laneq_s16(vdupq_laneq_s16(th, c), k1, fr, c), k2, be, c))
#define TWO(h) do { \
        const uint8x16_t t = vandq_u8(vuzp2q_u8(TURN(2 * h), TURN(2 * h + 1)), top); \
        vst1q_u8(turn + 16 * h, t); \
        const int8x16_t co = vqtbl4q_s8(cs, vshrq_n_u8(t, 2)), si = vqtbl4q_s8(cs, vshrq_n_u8(vaddq_u8(t, vdupq_n_u8(192)), 2)); \
        const int8x16_t x = vld1q_s8(i + 16 * h), y = vld1q_s8(q + 16 * h); \
        const int16x8_t a0 = vmlal_s8(vmull_s8(vget_low_s8(x), vget_low_s8(co)), vget_low_s8(y), vget_low_s8(si)); \
        const int16x8_t a1 = vmlal_high_s8(vmull_high_s8(x, co), y, si); \
        const int16x8_t b0 = vmlsl_s8(vmull_s8(vget_low_s8(y), vget_low_s8(co)), vget_low_s8(x), vget_low_s8(si)); \
        const int16x8_t b1 = vmlsl_high_s8(vmull_high_s8(y, co), x, si); \
        vst1q_s8(wi + 16 * h, vqrshrn_high_n_s16(vqrshrn_n_s16(a0, 7), a1, 7)); \
        vst1q_s8(wq + 16 * h, vqrshrn_high_n_s16(vqrshrn_n_s16(b0, 7), b1, 7)); } while (0)
        TWO(0); TWO(1); TWO(2); TWO(3);
#undef TWO
#undef TURN
    }
#else
    for (int c = 0; c < n; c++) for (int k = 0; k < CELL; k++) {
        const int m = CELL * c + k;
        const uint8_t t = (uint8_t)((uint16_t)(theta[c] + 128 * freq[c] * k + 8 * bend[c] * k * k) >> 8);
        const int co = COS[t >> 2], si = COS[((t >> 2) + 48) & 63];
        turn[m] = t & 0xfc;
        wi[m] = (int8_t)sat8((i[m] * co + q[m] * si + 64) >> 7);
        wq[m] = (int8_t)sat8((q[m] * co - i[m] * si + 64) >> 7);
    }
#endif
}

/* n phases: that of what is left, filtered, and the turn */
static void left_phase(const int8_t *wi, const int8_t *wq, const uint8_t *turn, int n, const int8_t *c, const uint8_t *lut, uint8_t *ph)
{
#ifdef NEON
    const int16x8_t k = vmovl_s8(vld1_s8(c));       /* c[4 .. 7] are the next row's, unused */
    int8x16_t ia = vld1q_s8(wi - 16), ib = vld1q_s8(wi), qa = vld1q_s8(wq - 16), qb = vld1q_s8(wq);
#define LEFT(y0, y1, a, b, c) \
        const int8x16_t c = vld1q_s8(w + 16); \
        int16x8_t y0 = vmulq_laneq_s16(vmovl_s8(vget_low_s8(b)), k, 0), y1 = vmulq_laneq_s16(vmovl_high_s8(b), k, 0); \
        { const int8x16_t l = vextq_s8(a, b, 15), r = vextq_s8(b, c, 1); y0 = vmlaq_laneq_s16(y0, vaddl_s8(vget_low_s8(l), vget_low_s8(r)), k, 1); y1 = vmlaq_laneq_s16(y1, vaddl_high_s8(l, r), k, 1); } \
        { const int8x16_t l = vextq_s8(a, b, 14), r = vextq_s8(b, c, 2); y0 = vmlaq_laneq_s16(y0, vaddl_s8(vget_low_s8(l), vget_low_s8(r)), k, 2); y1 = vmlaq_laneq_s16(y1, vaddl_high_s8(l, r), k, 2); } \
        { const int8x16_t l = vextq_s8(a, b, 12), r = vextq_s8(b, c, 4); y0 = vmlaq_laneq_s16(y0, vaddl_s8(vget_low_s8(l), vget_low_s8(r)), k, 3); y1 = vmlaq_laneq_s16(y1, vaddl_high_s8(l, r), k, 3); }
    for (int at = 0; at < n; at += 16) {
        uint8_t t[16];
        const int8_t *w = wi + at;
        LEFT(i0, i1, ia, ib, ic)
        w = wq + at;
        LEFT(q0, q1, qa, qb, qc)
        phase16(i0, q0, i1, q1, lut, t);
        vst1q_u8(t, vaddq_u8(vld1q_u8(t), vld1q_u8(turn + at)));
        if (n - at >= 16) vst1q_u8(ph + at, vld1q_u8(t)); else memcpy(ph + at, t, (size_t)(n - at));
        ia = ib; ib = ic; qa = qb; qb = qc;
    }
#undef LEFT
#else
    for (int k = 0; k < n; k++) {
        int y[2];
        for (int j = 0; j < 2; j++) { const int8_t *w = (j ? wq : wi) + k; y[j] = c[0] * w[0] + c[1] * (w[-1] + w[1]) + c[2] * (w[-2] + w[2]) + c[3] * (w[-4] + w[4]); }
        ph[k] = (uint8_t)(phase_of(y[0], y[1], lut) + turn[k]);
    }
#endif
}

/* ---- */

void follow_reset(follow_t *f)
{
    memset(f, 0, sizeof *f);
    f->cn = FOLLOW_NONE;
}

void follow_gap(follow_t *f) { f->primed = 0; f->pos = 0; f->all = f->taken = 0; f->groups = 0; }

/* n cells from f->next: their products, and two cells behind them, the samples turned back */
static void cells(follow_t *f, const iqlp_t *s, int n, const uint8_t *lut)
{
    int16_t ci[3 + BATCH + 16], cq[3 + BATCH + 16], freq[1 + BATCH + 16], bend[BATCH + 8];
    uint16_t theta[BATCH + 9];
    uint8_t a[BATCH + 16], b[BATCH + 16];
    const int at = AT + f->next;
    narrow(s->i + at + 1, f->i + at + 1, CELL * n, f->shift);
    narrow(s->q + at + 1, f->q + at + 1, CELL * n, f->shift);
    memcpy(ci, f->c1i, sizeof f->c1i); memcpy(cq, f->c1q, sizeof f->c1q);
    products(f->i + at, f->q + at, 0, n, ci + 3, cq + 3);
    angles(ci, cq, n, lut, a);
    memcpy(f->c1i, ci + n, sizeof f->c1i); memcpy(f->c1q, cq + n, sizeof f->c1q);
    freq[0] = f->freq;
    if (f->lag == 1) frequencies(a, a, n, freq + 1);
    else {
        memcpy(ci, f->ci, sizeof f->ci); memcpy(cq, f->cq, sizeof f->cq);
        products(f->i + at, f->q + at, 1, n, ci + 3, cq + 3);
        angles(ci, cq, n, lut, b);
        memcpy(f->ci, ci + n, sizeof f->ci); memcpy(f->cq, cq + n, sizeof f->cq);
        frequencies(a, b, n, freq + 1);
    }
    theta[0] = f->theta;
    turns(freq, n, bend, theta);
    f->theta = theta[n];
    f->freq = freq[n];
    const int w = at - 2 * CELL;
    back(f->i + w, f->q + w, n, theta, freq, bend, f->wi + w, f->wq + w, f->turn + w);
    f->next += CELL * n;
}

/* Output k is about to be the first one followed: from the cells its filter and their boxes need */
static void prime(follow_t *f, const iqlp_t *s, int k)
{
    const int first = k - FOLLOW_LATE - 4;
    f->next = first - (int)((f->pos + (unsigned)(first + SPAN)) % CELL) - 2 * CELL;
    memset(f->ci, 0, sizeof f->ci); memset(f->cq, 0, sizeof f->cq); memset(f->c1i, 0, sizeof f->c1i); memset(f->c1q, 0, sizeof f->c1q);
    narrow(s->i + AT + f->next - 1, f->i + AT + f->next - 1, 2, f->shift);
    narrow(s->q + AT + f->next - 1, f->q + AT + f->next - 1, 2, f->shift);
    memset(f->i + AT + f->next - 2 * CELL, 0, 2 * CELL - 1); memset(f->q + AT + f->next - 2 * CELL, 0, 2 * CELL - 1);
    f->freq = 0; f->theta = 0;
    f->primed = 1;
}

/* C/N from a sample's mean power and what the channel filter takes of it (in 1/16). The noise lies flat over the whole
 * stream, and the filter takes away the band the picture does not use: 0.1244 of the noise, and none of the carrier. */
static int ratio(int64_t all, int64_t taken)
{
    const int64_t noise = taken * 8041 / 16000, carrier = all - noise, in10 = noise * 10 / 15;
    const int cn = lg((uint64_t)(carrier < 1 ? 1 : carrier)) - lg((uint64_t)(in10 < 1 ? 1 : in10)) + 9;       /* 9: 15 for 15.36 */
    return cn < FOLLOW_DB(-10) ? FOLLOW_DB(-10) : cn;
}

/* A FOLLOW_SPAN is measured */
static void decide(follow_t *f)
{
    if (!f->groups) return;
    const int64_t n = 8 * (int64_t)f->groups, all = (int64_t)f->all / n, taken = (int64_t)f->taken * 16 / n;
    if (f->cn != FOLLOW_NONE && all > 4 * f->s_all) {
        if (f->burst++ < BURST_SPANS) { f->all = f->taken = 0; f->groups = 0; f->go = 0; return; }
        f->cn = FOLLOW_NONE;
    }
    f->burst = 0;
    const int first = f->cn == FOLLOW_NONE, by = first ? 1 : f->weak ? 2 : 8, by8 = first ? 1 : 8;
    f->s_all += (all - f->s_all) / by; f->s_taken += (taken - f->s_taken) / by;
    f->m_all += (all - f->m_all) / by8; f->m_taken += (taken - f->m_taken) / by8;
    f->all = f->taken = 0; f->groups = 0;
    const int cn = f->cn = ratio(f->s_all, f->s_taken);
    if (first) f->slow = 64 * cn; else f->slow += cn - f->slow / 64;
    f->weak = cn < (f->weak ? WEAK_OUT : WEAK_IN);
    f->lost = ratio(f->m_all, f->m_taken) < (f->lost ? LOST_OUT : LOST_IN);
    /* A burst on the air takes the carrier away from one moment to the next, and the noise stays as it was: seen in this
     * span's power alone, before the means have followed */
    const int dropped = f->slow / 64 > DROP_FROM && ratio(all, f->s_taken) < DROP_TO;
    if (dropped) f->dropped = DROP_SPANS;
    else if (f->dropped) f->dropped = ratio(all, f->s_taken) < DROP_TO ? f->dropped - 1 : 0;
    f->go = f->weak && !f->lost && !f->dropped;
    const int lag = f->slow / 64 < (f->lag == 2 ? LAG2_OUT : LAG2_IN) ? 2 : 1;
    const int over = lg((uint64_t)(f->s_all < 1 ? 1 : f->s_all)) - 512 * f->shift - 10 * 256;      /* 22 to 45 in each of I and Q */
    int shift = f->shift;
    if (over < -128 || over >= 640) { shift += over >= 0 ? over / 512 : -((511 - over) / 512); if (shift < 0) shift = 0; }
    if (lag != f->lag || shift != f->shift) f->primed = 0;
    f->lag = lag; f->shift = shift;
    const int t = (cn - FOLLOW_DB(TAPS_FROM - 0.5)) / FOLLOW_DB(1);
    f->taps = t < 0 ? 0 : t > 4 ? 4 : t;
}

void follow_part(follow_t *f, iqlp_t *s, int from, int to, int filter, const uint8_t *lut, uint8_t *ph)
{
    if (to <= from) return;
    iqlp_begin(s);
    for (int k = from, e; k < to; k = e) {
        const unsigned in = (f->pos + (unsigned)k) % SPAN;
        e = to - k > SPAN - (int)in ? k + SPAN - (int)in : to;
        /* a group of 8 samples in 128, in 256 at a strong signal: the last of the samples its filter needs is at k */
        const int step = f->weak ? 128 : 256;
        for (int m = k + (int)((unsigned)step - 1 - (in + (unsigned)step - 1) % (unsigned)step); m < e; m += step) { iqlp_meter(s, m - 10, &f->all, &f->taken); f->groups++; }
        if (f->go) {
            if (!f->primed) prime(f, s, k);
            for (int n; (n = (e - 1 - f->next) / CELL) > 0;) cells(f, s, n < BATCH ? n : BATCH, lut);
            const int w = AT + k - FOLLOW_LATE;
            left_phase(f->wi + w, f->wq + w, f->turn + w, e - k, TAPS[f->taps], lut, ph + k);
        } else {
            f->primed = 0;
            if (filter) iqlp_late_part(s, k, e, FOLLOW_LATE - 3, lut, ph); else iqlp_bare_late_part(s, k, e, FOLLOW_LATE, lut, ph);
        }
        if (in + (unsigned)(e - k) == SPAN) decide(f);
    }
}

void follow_kept(follow_t *f, iqlp_t *s, int n)
{
    if (n <= 0) return;
    iqlp_kept(s, n);
    if (f->primed) {
        memmove(f->i, f->i + n, IQLP_HIST + 1); memmove(f->q, f->q + n, IQLP_HIST + 1);
        memmove(f->wi, f->wi + n, IQLP_HIST); memmove(f->wq, f->wq + n, IQLP_HIST); memmove(f->turn, f->turn + n, IQLP_HIST);
        f->next -= n;
    }
    f->pos = (f->pos + (unsigned)n) % SPAN;
}

int follow_noise(const follow_t *f)
{
    if (!f->go) return 0;
    /* 0.235 sqrt(N / C) rad, and below 13 dB, where clicks come on top, a third as much again in dB for each dB: fitted to
     * what the decoder measures on the sync tips of the same recordings without the follower */
    const int cn = f->cn < CLICKS_FROM ? f->cn - (CLICKS_FROM - f->cn) / 3 : f->cn;
    const int half = cn + 5 * 512, e = half / 512, r = half % 512;       /* half > 0: cn is over LOST_IN - 1 dB while it follows */
    return (int)((2451ull * 32u * (unsigned)(65536 - 64 * r - (512 - r) * r / 24) >> 16) >> e);
}
