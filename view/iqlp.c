// SPDX-License-Identifier: AGPL-3.0-or-later
#include "iqlp.h"
#include "iq_pack.h"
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

static inline uint8_t phase_of(int32_t yi, int32_t yq, const uint8_t *lut)
{
    const int32_t sg = yq < 0 ? -1 : 0;
    const int32_t fi = yi ^ sg, fq = yq ^ sg;
    const uint32_t big = (uint32_t)(fi < 0 ? -fi : fi) | (uint32_t)fq;
    uint32_t sh = 0;
    if (big > 63u) sh = 32u - (uint32_t)__builtin_clz(big) - 6u;
    /* not iqp_phase_byte: at -32768 the shift is 10, and I's sign would come from the half word above it */
    return (uint8_t)(lut[((uint32_t)(fi >> sh) & 127u) << 6 | ((uint32_t)(fq >> sh) & 63u)] ^ ((uint32_t)sg & 128u));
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
/* 16 phase bytes, as phase_of forms them, for the filtered (or bare) I and Q of samples 0-7 and 8-15. The table index
 * takes SLI (the bits above its 13 dropped by the gather); the 16 table loads go into two general registers, not into
 * vector lanes: an LD1 to a lane waits for the one before it, and the A55 is in order (llvm-mca, cortex-a55: 14 cycles
 * a sample for the old 8 a turn with lane loads, 9 for this). */
static inline uint16x8_t index8(int16x8_t yi, int16x8_t yq, int16x8_t sg)
{
    const int16x8_t fi = veorq_s16(yi, sg), fq = veorq_s16(yq, sg);
    const uint16x8_t big = vorrq_u16(vreinterpretq_u16_s16(vabsq_s16(fi)), vreinterpretq_u16_s16(fq));
    const int16x8_t sh = vminq_s16(vsubq_s16(vreinterpretq_s16_u16(vclzq_u16(big)), vdupq_n_s16(10)), vdupq_n_s16(0));
    return vsliq_n_u16(vreinterpretq_u16_s16(vshlq_s16(fq, sh)), vreinterpretq_u16_s16(vshlq_s16(fi, sh)), 6);
}
static inline uint64_t gather8(uint64x2_t idx, const uint8_t *lut)
{
    const uint64_t w = vgetq_lane_u64(idx, 0), z = vgetq_lane_u64(idx, 1);
    uint64_t r = (uint64_t)lut[w & 0x1fff] | (uint64_t)lut[(w >> 16) & 0x1fff] << 8 | (uint64_t)lut[(w >> 32) & 0x1fff] << 16
               | (uint64_t)lut[(w >> 48) & 0x1fff] << 24 | (uint64_t)lut[z & 0x1fff] << 32 | (uint64_t)lut[(z >> 16) & 0x1fff] << 40
               | (uint64_t)lut[(z >> 32) & 0x1fff] << 48 | (uint64_t)lut[(z >> 48) & 0x1fff] << 56;
    __asm__("" : "+r"(r));      /* else clang turns it back into lane loads */
    return r;
}
static inline void phase16(int16x8_t i0, int16x8_t q0, int16x8_t i1, int16x8_t q1, const uint8_t *lut, uint8_t *ph)
{
    const int16x8_t s0 = vshrq_n_s16(q0, 15), s1 = vshrq_n_s16(q1, 15);
    const uint64x2_t a = vreinterpretq_u64_u16(index8(i0, q0, s0)), b = vreinterpretq_u64_u16(index8(i1, q1, s1));
    const uint64x2_t neg = vreinterpretq_u64_u8(vandq_u8(vreinterpretq_u8_s8(vcombine_s8(vshrn_n_s16(s0, 8), vshrn_n_s16(s1, 8))), vdupq_n_u8(128)));
    const uint64_t lo = gather8(a, lut) ^ vgetq_lane_u64(neg, 0), hi = gather8(b, lut) ^ vgetq_lane_u64(neg, 1);
    memcpy(ph, &lo, 8);
    memcpy(ph + 8, &hi, 8);
}
#endif

void iqlp_phase_part(iqlp_t *s, int from, int to, const uint8_t *lut, uint8_t *ph)
{
    if (to <= from) return;
    if (!s->have) {             /* the stream begins: as if its first sample had come before */
        for (int k = 0; k < 8; k++) { s->i[k] = s->i[8]; s->q[k] = s->q[8]; }
        s->have = 1;
    }
    /* output k: sample k - 3, which is at [k + 5], from [k + 2 .. k + 8] */
    const int16_t *xi = s->i + 5, *xq = s->q + 5;
    int k = from;
#if defined(__aarch64__) && !defined(CVBS_NO_NEON)
    for (; k + 16 <= to; k += 16) phase16(fir8(xi + k), fir8(xq + k), fir8(xi + k + 8), fir8(xq + k + 8), lut, ph + k);
#endif
    for (; k < to; k++) ph[k] = phase_of(fir(xi + k), fir(xq + k), lut);
}

void iqlp_kept(iqlp_t *s, int n)
{
    if (n <= 0) return;
    memmove(s->i, s->i + n, 8 * sizeof *s->i);
    memmove(s->q, s->q + n, 8 * sizeof *s->q);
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

void iqlp_bare_part(const iqlp_t *s, int from, int to, const uint8_t *lut, uint8_t *ph)
{
    const int16_t *i = s->i + 8, *q = s->q + 8;
    int k = from;
#if defined(__aarch64__) && !defined(CVBS_NO_NEON)
    for (; k + 16 <= to; k += 16) phase16(vld1q_s16(i + k), vld1q_s16(q + k), vld1q_s16(i + k + 8), vld1q_s16(q + k + 8), lut, ph + k);
#endif
    for (; k < to; k++) ph[k] = phase_of(i[k], q[k], lut);
}

void iqlp_bare(const iqlp_t *s, int n, const uint8_t *lut, uint8_t *ph) { iqlp_bare_part(s, 0, n, lut, ph); }
