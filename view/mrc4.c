// SPDX-License-Identifier: AGPL-3.0-or-later
#include "mrc4.h"
#include "iq_pack.h"
#include <string.h>

void mrc4_reset(mrc4_t *m) { memset(m, 0, sizeof *m); cp_mrc4_reset(&m->w); }

static inline uint8_t phase_of(int32_t yi, int32_t yq, const uint8_t *lut)
{
    const int32_t sg = yq < 0 ? -1 : 0;           /* as the table's fold: ~I, ~Q for Q < 0 */
    const int32_t fi = yi ^ sg, fq = yq ^ sg;
    uint32_t big = (uint32_t)(fi < 0 ? -fi : fi) | (uint32_t)fq;
    uint32_t sh = 0;
    if (big > 63u) sh = 32u - (uint32_t)__builtin_clz(big) - 6u;   /* the table takes |I|, |Q| < 64: the phase kept */
    if (yi > 32767) yi = 32767;
    if (yi < -32768) yi = -32768;
    if (yq > 32767) yq = 32767;
    if (yq < -32768) yq = -32768;
    return (uint8_t)iqp_phase_byte(((uint32_t)yi & 0xffffu) | ((uint32_t)yq << 16), sh, lut);
}

/* The combined sample y = sum of W_a x_a with 8-bit weights (sum of |W| at most 255, so y fits 16 bits with no
 * saturation), then its phase byte from the table. On the goggles 16-bit weights and a 32-bit sum took 18 ns a sample
 * (2026-12-10); 8-bit weights lose a few hundredths of a dB (mrc4_test) and the MACs take 8 samples an instruction. */
static inline uint8_t phase16(int32_t yi, int32_t yq, const uint8_t *lut) { return phase_of(yi, yq, lut); }
#if defined(__aarch64__)
#include <arm_neon.h>
static void combine(const int8_t *s, int n, const int8_t W[8], const int16_t b[2], const uint8_t *lut, uint8_t *ph)
{
    int k = 0;
    int8x8_t wr[4], wi[4];
    for (int a = 0; a < 4; a++) { wr[a] = vdup_n_s8(W[2 * a]); wi[a] = vdup_n_s8(W[2 * a + 1]); }
    for (; k + 8 <= n; k += 8) {
        const int16x8x4_t v = vld4q_s16((const int16_t *)(const void *)(s + 8 * k));
        int16x8_t yi = vdupq_n_s16(b[0]), yq = vdupq_n_s16(b[1]);
        for (int a = 0; a < 4; a++) {
            const int8x8_t I = vmovn_s16(v.val[a]), Q = vshrn_n_s16(v.val[a], 8);
            yi = vmlal_s8(yi, I, wr[a]); yi = vmlsl_s8(yi, Q, wi[a]);
            yq = vmlal_s8(yq, Q, wr[a]); yq = vmlal_s8(yq, I, wi[a]);
        }
        /* the table's index as iqp_phase_byte forms it, with the shift that brings |I|, |Q| under 64 */
        const int16x8_t sg = vshrq_n_s16(yq, 15);
        const int16x8_t fi = veorq_s16(yi, sg), fq = veorq_s16(yq, sg);
        const uint16x8_t big = vorrq_u16(vreinterpretq_u16_s16(vabsq_s16(fi)), vreinterpretq_u16_s16(fq));
        const int16x8_t sh = vnegq_s16(vmaxq_s16(vsubq_s16(vdupq_n_s16(10), vreinterpretq_s16_u16(vclzq_u16(big))), vdupq_n_s16(0)));
        const uint16x8_t ri = vreinterpretq_u16_s16(vshlq_s16(fi, sh)), rq = vreinterpretq_u16_s16(vshlq_s16(fq, sh));
        const uint16x8_t idx = vorrq_u16(vshlq_n_u16(vandq_u16(ri, vdupq_n_u16(127)), 6), vandq_u16(rq, vdupq_n_u16(63)));
        const uint8x8_t neg = vmovn_u16(vandq_u16(vreinterpretq_u16_s16(sg), vdupq_n_u16(128)));
        /* lane by lane into general registers: a store and reloads of it stalled the core */
        uint8x8_t out = vdup_n_u8(0);
        out = vset_lane_u8(lut[vgetq_lane_u16(idx, 0)], out, 0); out = vset_lane_u8(lut[vgetq_lane_u16(idx, 1)], out, 1);
        out = vset_lane_u8(lut[vgetq_lane_u16(idx, 2)], out, 2); out = vset_lane_u8(lut[vgetq_lane_u16(idx, 3)], out, 3);
        out = vset_lane_u8(lut[vgetq_lane_u16(idx, 4)], out, 4); out = vset_lane_u8(lut[vgetq_lane_u16(idx, 5)], out, 5);
        out = vset_lane_u8(lut[vgetq_lane_u16(idx, 6)], out, 6); out = vset_lane_u8(lut[vgetq_lane_u16(idx, 7)], out, 7);
        vst1_u8(ph + k, veor_u8(out, neg));
    }
    for (; k < n; k++) {
        const int8_t *x = s + 8 * k;
        int32_t yi = b[0], yq = b[1];
        for (int a = 0; a < 4; a++) { yi += W[2 * a] * x[2 * a] - W[2 * a + 1] * x[2 * a + 1]; yq += W[2 * a] * x[2 * a + 1] + W[2 * a + 1] * x[2 * a]; }
        ph[k] = phase16(yi, yq, lut);
    }
}
#else
static void combine(const int8_t *s, int n, const int8_t W[8], const int16_t b[2], const uint8_t *lut, uint8_t *ph)
{
    for (int k = 0; k < n; k++) {
        const int8_t *x = s + 8 * k;
        int32_t yi = b[0], yq = b[1];
        for (int a = 0; a < 4; a++) { yi += W[2 * a] * x[2 * a] - W[2 * a + 1] * x[2 * a + 1]; yq += W[2 * a] * x[2 * a + 1] + W[2 * a + 1] * x[2 * a]; }
        ph[k] = phase16(yi, yq, lut);
    }
}
#endif

/* The weights of a frame, as the radio's second core has them, and the bias undone where it is free: y starts at the sum of
 * W (dc/4 + j dc/4), and |y| stays within 16 bits */
static void weights(mrc4_t *m, const int8_t *s, int n, int8_t W[8], int16_t b[2])
{
    if (n >= 512 || !m->w.have)
        cp_mrc4_weights(&m->w, (const uint32_t *)(const void *)s, (uint32_t)(n < (int)CP_W_BLOCK ? n : (int)CP_W_BLOCK), 2u, (uint32_t)m->dc);
    memcpy(W, m->w.W, 8);
    for (int j = 0; j < 2; j++) b[j] = (int16_t)m->w.b[j];
    for (int a = 0; a < 4; a++) m->p[a] = (float)m->w.p[a];
}

void mrc4_phase(mrc4_t *m, const int8_t *s, int n, const uint8_t *lut, uint8_t *ph)
{
    if (n <= 0) return;
    int8_t W[8]; int16_t b[2];
    weights(m, s, n, W, b);
    combine(s, n, W, b, lut, ph);
}

void mrc4_iq(mrc4_t *m, const int8_t *s, int n, int16_t *yi, int16_t *yq)
{
    if (n <= 0) return;
    int8_t W[8]; int16_t b[2];
    weights(m, s, n, W, b);
    int k = 0;
#if defined(__aarch64__)
    int8x8_t wr[4], wi[4];
    for (int a = 0; a < 4; a++) { wr[a] = vdup_n_s8(W[2 * a]); wi[a] = vdup_n_s8(W[2 * a + 1]); }
    for (; k + 8 <= n; k += 8) {
        const int16x8x4_t v = vld4q_s16((const int16_t *)(const void *)(s + 8 * k));
        int16x8_t i = vdupq_n_s16(b[0]), q = vdupq_n_s16(b[1]);
        for (int a = 0; a < 4; a++) {
            const int8x8_t I = vmovn_s16(v.val[a]), Q = vshrn_n_s16(v.val[a], 8);
            i = vmlal_s8(i, I, wr[a]); i = vmlsl_s8(i, Q, wi[a]);
            q = vmlal_s8(q, Q, wr[a]); q = vmlal_s8(q, I, wi[a]);
        }
        vst1q_s16(yi + k, i); vst1q_s16(yq + k, q);
    }
#endif
    for (; k < n; k++) {
        const int8_t *x = s + 8 * k;
        int32_t i = b[0], q = b[1];
        for (int a = 0; a < 4; a++) { i += W[2 * a] * x[2 * a] - W[2 * a + 1] * x[2 * a + 1]; q += W[2 * a] * x[2 * a + 1] + W[2 * a + 1] * x[2 * a]; }
        yi[k] = (int16_t)i; yq[k] = (int16_t)q;
    }
}
