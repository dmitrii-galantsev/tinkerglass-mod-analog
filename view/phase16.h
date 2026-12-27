// SPDX-License-Identifier: AGPL-3.0-or-later
/* I and Q as int16 into IQP_FMT_PHASE8 bytes by iq_pack.h's table, one at a time or 16 with NEON: the same bytes. */
#ifndef ANALOG_PHASE16_H
#define ANALOG_PHASE16_H
#include <stdint.h>
#include <string.h>
#include "iq_pack.h"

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
#endif
