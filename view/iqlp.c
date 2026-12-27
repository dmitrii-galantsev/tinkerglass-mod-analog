// SPDX-License-Identifier: AGPL-3.0-or-later
#include "iqlp.h"
#include "phase16.h"
#include <string.h>

/* 7 taps, a Hamming-windowed sinc at 6 MHz: in the picture flat to 3.6 MHz and 0.82 at 4.2 MHz. Q15, the side taps
 * doubled because they take halving sums of a pair. On recordings of a weak link with four antennas: about 1 dB on top
 * of the click filter, ~0.3 dB of it what the plain loss above 4 MHz would give (FM-CLICKS.md). */
static const int16_t TAP[4] = { 25541, 2 * 5712, 2 * -2756, 2 * 657 };

void iqlp_reset(iqlp_t *s) { s->have = 0; }

static inline int32_t sat16(int32_t v) { return v > 32767 ? 32767 : v < -32768 ? -32768 : v; }
static inline int32_t rdmulh(int32_t a, int32_t b) { return sat16((2 * a * b + 0x8000) >> 16); }   /* SQRDMULH */

/* x[-3 .. 3] into one output, exactly as the vector code */
static inline int32_t fir(const int16_t *x)
{
    int32_t y = rdmulh(x[0], TAP[0]);
    for (int j = 1; j < 4; j++) y = sat16(y + rdmulh((x[-j] + x[j]) >> 1, TAP[j]));
    return y;
}

#if defined(__aarch64__) && !defined(CVBS_NO_NEON)
#include <arm_neon.h>
static inline int16x8_t fir8(const int16_t *x)
{
    /* SQRDMLAH would save the adds, but it is ARMv8.1 and the build targets ARMv8.0 */
    int16x8_t y = vqrdmulhq_n_s16(vld1q_s16(x), TAP[0]);
    y = vqaddq_s16(y, vqrdmulhq_n_s16(vhaddq_s16(vld1q_s16(x - 1), vld1q_s16(x + 1)), TAP[1]));
    y = vqaddq_s16(y, vqrdmulhq_n_s16(vhaddq_s16(vld1q_s16(x - 2), vld1q_s16(x + 2)), TAP[2]));
    y = vqaddq_s16(y, vqrdmulhq_n_s16(vhaddq_s16(vld1q_s16(x - 3), vld1q_s16(x + 3)), TAP[3]));
    return y;
}
#endif

void iqlp_phase_part(iqlp_t *s, int from, int to, const uint8_t *lut, uint8_t *ph)
{
    if (to <= from) return;
    iqlp_begin(s);
    iqlp_late_part(s, from, to, 0, lut, ph);
}

void iqlp_begin(iqlp_t *s)
{
    if (!s->have) {             /* the stream begins: as if its first sample had come before */
        for (int k = 0; k < IQLP_HIST; k++) { s->i[k] = s->i[IQLP_HIST]; s->q[k] = s->q[IQLP_HIST]; }
        s->have = 1;
    }
}

void iqlp_late_part(const iqlp_t *s, int from, int to, int late, const uint8_t *lut, uint8_t *ph)
{
    /* output k: sample k - 3 - late, from the 3 on either side of it */
    const int16_t *xi = s->i + IQLP_HIST - 3 - late, *xq = s->q + IQLP_HIST - 3 - late;
    int k = from;
#if defined(__aarch64__) && !defined(CVBS_NO_NEON)
    for (; k + 16 <= to; k += 16) phase16(fir8(xi + k), fir8(xq + k), fir8(xi + k + 8), fir8(xq + k + 8), lut, ph + k);
#endif
    for (; k < to; k++) ph[k] = phase_of(fir(xi + k), fir(xq + k), lut);
}

void iqlp_meter(const iqlp_t *s, int at, uint64_t *all, uint64_t *taken)
{
    const int16_t *i = s->i + IQLP_HIST + at, *q = s->q + IQLP_HIST + at;
#if defined(__aarch64__) && !defined(CVBS_NO_NEON)
    const int16x8_t x = vld1q_s16(i), y = vld1q_s16(q), a = vqsubq_s16(x, fir8(i)), b = vqsubq_s16(y, fir8(q));
#define POWER(x, y) vaddvq_u64(vpadalq_u32(vpaddlq_u32(vreinterpretq_u32_s32(vmlal_s16(vmull_s16(vget_low_s16(x), vget_low_s16(x)), vget_low_s16(y), vget_low_s16(y)))), \
                                           vreinterpretq_u32_s32(vmlal_high_s16(vmull_high_s16(x, x), y, y))))
    *all += POWER(x, y); *taken += POWER(a, b);
#undef POWER
#else
    for (int k = 0; k < 8; k++) {
        const int64_t a = sat16(i[k] - fir(i + k)), b = sat16(q[k] - fir(q + k));
        *all += (uint64_t)((int64_t)i[k] * i[k] + (int64_t)q[k] * q[k]);
        *taken += (uint64_t)(a * a + b * b);
    }
#endif
}

void iqlp_kept(iqlp_t *s, int n)
{
    if (n <= 0) return;
    memmove(s->i, s->i + n, IQLP_HIST * sizeof *s->i);
    memmove(s->q, s->q + n, IQLP_HIST * sizeof *s->q);
}

void iqlp_phase(iqlp_t *s, int n, const uint8_t *lut, uint8_t *ph)
{
    iqlp_phase_part(s, 0, n, lut, ph);
    iqlp_kept(s, n);
}

void iqlp_load8(iqlp_t *s, const int8_t *iq, int n, int up)
{
    int16_t *i = iqlp_i(s), *q = iqlp_q(s);
    int k = 0;
#if defined(__aarch64__) && !defined(CVBS_NO_NEON)
    const int16x8_t by = vdupq_n_s16((int16_t)(7 - up));
    for (; k + 16 <= n; k += 16) {
        const int8x16x2_t v = vld2q_s8(iq + 2 * k);
        vst1q_s16(i + k, vshlq_s16(vmovl_s8(vget_low_s8(v.val[0])), by)); vst1q_s16(i + k + 8, vshlq_s16(vmovl_high_s8(v.val[0]), by));
        vst1q_s16(q + k, vshlq_s16(vmovl_s8(vget_low_s8(v.val[1])), by)); vst1q_s16(q + k + 8, vshlq_s16(vmovl_high_s8(v.val[1]), by));
    }
#endif
    for (; k < n; k++) { i[k] = (int16_t)(iq[2 * k] * (128 >> up)); q[k] = (int16_t)(iq[2 * k + 1] * (128 >> up)); }
}

void iqlp_bare_part(const iqlp_t *s, int from, int to, const uint8_t *lut, uint8_t *ph) { iqlp_bare_late_part(s, from, to, 0, lut, ph); }

void iqlp_bare_late_part(const iqlp_t *s, int from, int to, int late, const uint8_t *lut, uint8_t *ph)
{
    const int16_t *i = s->i + IQLP_HIST - late, *q = s->q + IQLP_HIST - late;
    int k = from;
#if defined(__aarch64__) && !defined(CVBS_NO_NEON)
    for (; k + 16 <= to; k += 16) phase16(vld1q_s16(i + k), vld1q_s16(q + k), vld1q_s16(i + k + 8), vld1q_s16(q + k + 8), lut, ph + k);
#endif
    for (; k < to; k++) ph[k] = phase_of(i[k], q[k], lut);
}

void iqlp_bare(const iqlp_t *s, int n, const uint8_t *lut, uint8_t *ph) { iqlp_bare_part(s, 0, n, lut, ph); }
