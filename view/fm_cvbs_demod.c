// SPDX-License-Identifier: MIT
// Copyright (c) 2026 LAP87 and contributors (https://github.com/LAP87/OpenDJI, sdr/)
/*
 * fm_cvbs_demod.c — Real-time Analog FPV (NTSC / PAL) FM-CVBS demodulator
 *
 * Self-contained C for GCC / Clang: tables are built at init, so it compiles on a
 * host and into the goggles' aarch64 binaries.
 *
 * The data path is 16-bit fixed point. The discriminator output is Q13 radians per
 * sample (int16), and everything after it stays in int16 until the pixel pack:
 * on the in-order Cortex-A53/A55 a 128-bit NEON operation costs two cycles whatever
 * the lane width, so eight int16 lanes do twice the work of four float lanes. A live
 * picture grade (fm_cvbs_grade_set) widens luma to int32; its legacy tone curve uses float,
 * while the film look stays in fixed point.
 *
 * Every kernel exists twice: a plain C reference (any host; this is what the x86
 * test suite runs) and a NEON version for AArch64 with the same arithmetic
 * (rounding, saturation, even the reciprocal estimate). -DCVBS_NO_NEON selects the
 * reference on AArch64 as well, which is how the two are compared.
 *
 *   front end   int16 I/Q -> widening multiplies -> atan2 -> Q13 video
 *   sync        video averaged over `dec` samples, 450 kHz low-pass, slicer, flywheel
 *   per line    luma FIR (video low-pass * subcarrier comb, one symmetric filter)
 *               chroma band-pass decimating by 4, rotation by the subcarrier LO and
 *               the burst phase, straight to R/G/B color offsets
 *               resampling to 640 pixels by table lookup, saturating pack to ARGB
 *
 * PAL color follows ITU-R BT.470: the burst's V component carries the sign of the
 * V switch; burst phases of consecutive lines are compared in the frame of a
 * free-running subcarrier oscillator, so it works with a real (continuous) subcarrier.
 *
 * Acknowledgement: automatic color control from the burst amplitude, a zero-phase
 * chroma low-pass, PAL delay-line averaging, sync-height smoothing and the strided
 * input API were also proposed by FelipeCris in LAP87/OpenDJI PR #6; they are
 * re-implemented here.
 */

#include "fm_cvbs_demod.h"
#include <math.h>
#include <string.h>

#if defined(__aarch64__) && !defined(CVBS_NO_NEON)
#include <arm_neon.h>
#define CVBS_NEON 1
#else
#define CVBS_NEON 0
#endif

#define PI_F          3.14159265358979323846f
#define TWO_PI_F      6.28318530717958647692f
#define HALF_PI_F     1.57079632679489661923f
#define INV_SQRT2_F   0.70710678118654752440f
#define Q13_F         8192.0f

/* Delay (microseconds) from the true H-sync falling edge to the slicer's interpolated
 * threshold crossing on the low-passed sync signal. */
#ifndef CVBS_SYNC_DELAY_US
#define CVBS_SYNC_DELAY_US 0.395
#endif
/* Video low-pass [a, 1-2a, a] folded into the luma FIR: side tap at >= 12 MSPS / below */
#ifndef CVBS_FIR_A_HI
#define CVBS_FIR_A_HI 0.16
#endif
#ifndef CVBS_FIR_A_LO
#define CVBS_FIR_A_LO 0.10
#endif

#define LEVEL_KNOWN 1000 /* clean lines after which the sync height is known */
#define LEVEL_LINES 16000 /* ... and which it is the mean of: 1 s */
#define STD_FIELDS 4    /* fields before the other standard is believed */
#define CVBS_BLOCK 256   /* samples per front-end block, multiple of 16 */

/* Color killer: burst amplitude floor (of nominal), the agreement of two lines' bursts
 * (|A + A'|^2 / 2(|A|^2 + |A'|^2): 1 for equal phase, 0.5 for unrelated) and the votes it takes. */
#define BURST_MIN_REL   0.2f
#define BURST_COHERENT  0.8f
#define BURST_VOTES     3
#define BURST_VOTE_MAX  8

/* atan(a) ~ a * (K0 + K1 a^2) on [0, 1]: max error 5e-3 rad (0.25% of a 2 rad video
 * swing); with CVBS_ATAN_TERMS=3, 6e-4 rad. */
#ifndef CVBS_ATAN_TERMS
#define CVBS_ATAN_TERMS 2
#endif
#if CVBS_ATAN_TERMS == 3
#define ATAN_K0  0.995280233f
#define ATAN_K1 -0.28825209f
#define ATAN_K2  0.0788875993f
#else
#define ATAN_K0  0.972090389f
#define ATAN_K1 -0.191303567f
#endif

/* ---- Fixed-point primitives; each one is the scalar twin of a NEON instruction ---- */
static inline int32_t sat16(int32_t v)  { return v > 32767 ? 32767 : (v < -32768 ? -32768 : v); }
static inline int32_t qadd16(int32_t a, int32_t b) { return sat16(a + b); }                     /* SQADD    */
static inline int32_t qsub16(int32_t a, int32_t b) { return sat16(a - b); }                     /* SQSUB    */
static inline int32_t hadd16(int32_t a, int32_t b) { return (a + b) >> 1; }                     /* SHADD    */
static inline int32_t hsub16(int32_t a, int32_t b) { return (a - b) >> 1; }                     /* SHSUB    */
static inline int32_t q15mul(int32_t a, int32_t b) { return sat16((a * b + 0x4000) >> 15); }    /* SQRDMULH */
static inline int32_t qshl16(int32_t a, int n)     { return sat16(a * (1 << n)); }              /* SQSHL    */
static inline uint32_t narrow_u8(int32_t v)                                                     /* SQRSHRUN #6 */
{
    v = (v + 32) >> 6;
    return (uint32_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
}

static inline int32_t rnd_d(double v) { return (int32_t)(v < 0.0 ? v - 0.5 : v + 0.5); }
static inline int16_t q15_d(double v)
{
    int32_t q = rnd_d(v * 32768.0);
    return (int16_t)(q > 32767 ? 32767 : (q < -32767 ? -32767 : q));
}

/* Double-precision sin/cos without libm (used only to build tables at init).
 * Taylor series on x/16 followed by four angle doublings: error < 1e-12 for |x| < 14. */
static void sincos_d(double x, double *s_out, double *c_out)
{
    double a = x * (1.0 / 16.0);
    double a2 = a * a;
    double s = a * (1.0 + a2 * (-1.0 / 6.0 + a2 * (1.0 / 120.0 + a2 * (-1.0 / 5040.0 +
               a2 * (1.0 / 362880.0 + a2 * (-1.0 / 39916800.0 + a2 * (1.0 / 6227020800.0)))))));
    double c = 1.0 + a2 * (-0.5 + a2 * (1.0 / 24.0 + a2 * (-1.0 / 720.0 + a2 * (1.0 / 40320.0 +
               a2 * (-1.0 / 3628800.0 + a2 * (1.0 / 479001600.0 + a2 * (-1.0 / 87178291200.0)))))));
    for (int k = 0; k < 4; k++) {
        double s2 = 2.0 * s * c;
        double c2 = c * c - s * s;
        s = s2;
        c = c2;
    }
    *s_out = s;
    *c_out = c;
}

/* Nominal burst amplitude relative to the blanking->white span: NTSC 20/100 IRE, PAL 150/700 mV */
static const float BURST_NOM[2] = { 0.2f, 0.2142857f };
/* Blanking->white span as a multiple of the sync pulse height: NTSC 100/40 IRE, PAL 700/300 mV */
static const float SPAN_PER_SYNC[2] = { 2.5f, 2.3333333f };

#define LEVEL_CLEAN_NOISE 5     /* line_noise below which a line may teach the levels (BURST_BEGIN in picture.h) */

/* ====================================================================================
 * Kernel 1: FM discriminator
 *   out[n] = Q13( atan2(I[n-1] Q[n] - Q[n-1] I[n], I[n-1] I[n] + Q[n-1] Q[n]) )
 * p points at I/Q pairs `stride` int16 apart (2 or 4), n is a multiple of 16.
 * ==================================================================================== */
#if CVBS_NEON

static void disc_block(const int16_t *p, int stride, int n, int dc_i, int dc_q, int invert,
                       int32_t *prev_i, int32_t *prev_q, int16_t *out)
{
    const int16x8_t vdi = vdupq_n_s16((int16_t)dc_i), vdq = vdupq_n_s16((int16_t)dc_q);
    const int has_dc = (dc_i | dc_q) != 0;
    const float32x4_t k0 = vdupq_n_f32(ATAN_K0), k1 = vdupq_n_f32(ATAN_K1);
#if CVBS_ATAN_TERMS == 3
    const float32x4_t k2 = vdupq_n_f32(ATAN_K2);
#endif
    const float32x4_t hp = vdupq_n_f32(HALF_PI_F), pp = vdupq_n_f32(PI_F);
    const uint32x4_t sm = vdupq_n_u32(0x80000000u);
    int16x8_t pi = vdupq_n_s16((int16_t)*prev_i), pq = vdupq_n_s16((int16_t)*prev_q);

    /* 16 samples per iteration as four independent 4-lane chains, written stage by
     * stage: an in-order core only overlaps what is adjacent in the instruction stream. */
#define CH4(op) op(0) op(1) op(2) op(3)
    for (int i = 0; i < n; i += 16, p += 16 * stride, out += 16) {
        int16x8_t ai, aq, bi, bq;
        if (stride == 2) {
            const int16x8x2_t za = vld2q_s16(p), zb = vld2q_s16(p + 16);
            ai = za.val[0]; aq = za.val[1]; bi = zb.val[0]; bq = zb.val[1];
        } else {
            const int16x8x4_t za = vld4q_s16(p), zb = vld4q_s16(p + 32);
            ai = za.val[0]; aq = za.val[1]; bi = zb.val[0]; bq = zb.val[1];
        }
        if (has_dc) {
            ai = vqsubq_s16(ai, vdi); aq = vqsubq_s16(aq, vdq);
            bi = vqsubq_s16(bi, vdi); bq = vqsubq_s16(bq, vdq);
        }
        if (invert) { aq = vqnegq_s16(aq); bq = vqnegq_s16(bq); }
        /* previous sample of each lane */
        const int16x8_t lai = vextq_s16(pi, ai, 7), laq = vextq_s16(pq, aq, 7);
        const int16x8_t lbi = vextq_s16(ai, bi, 7), lbq = vextq_s16(aq, bq, 7);
        pi = bi; pq = bq;

        int32x4_t c0 = vmull_s16(vget_low_s16(lai), vget_low_s16(aq)), c1 = vmull_high_s16(lai, aq);
        int32x4_t c2 = vmull_s16(vget_low_s16(lbi), vget_low_s16(bq)), c3 = vmull_high_s16(lbi, bq);
        int32x4_t d0 = vmull_s16(vget_low_s16(lai), vget_low_s16(ai)), d1 = vmull_high_s16(lai, ai);
        int32x4_t d2 = vmull_s16(vget_low_s16(lbi), vget_low_s16(bi)), d3 = vmull_high_s16(lbi, bi);
        c0 = vmlsl_s16(c0, vget_low_s16(laq), vget_low_s16(ai)); c1 = vmlsl_high_s16(c1, laq, ai);
        c2 = vmlsl_s16(c2, vget_low_s16(lbq), vget_low_s16(bi)); c3 = vmlsl_high_s16(c3, lbq, bi);
        d0 = vmlal_s16(d0, vget_low_s16(laq), vget_low_s16(aq)); d1 = vmlal_high_s16(d1, laq, aq);
        d2 = vmlal_s16(d2, vget_low_s16(lbq), vget_low_s16(bq)); d3 = vmlal_high_s16(d3, lbq, bq);

#define A1(n) const float32x4_t y##n = vcvtq_f32_s32(c##n), x##n = vcvtq_f32_s32(d##n);
        CH4(A1)
#define A2(n) const float32x4_t ax##n = vabsq_f32(x##n), ay##n = vabsq_f32(y##n);
        CH4(A2)
#define A3(n) const float32x4_t mx##n = vmaxq_f32(ax##n, ay##n), mn##n = vminq_f32(ax##n, ay##n);
        CH4(A3)
#define A4(n) const float32x4_t rc##n = vrecpeq_f32(mx##n);
        CH4(A4)
#define A5(n) const float32x4_t a##n = vmulq_f32(mn##n, rc##n);
        CH4(A5)
#define A6(n) const float32x4_t s##n = vmulq_f32(a##n, a##n);
        CH4(A6)
#if CVBS_ATAN_TERMS == 3
#define A7(n) const float32x4_t p##n = vaddq_f32(k0, vmulq_f32(s##n, vaddq_f32(k1, vmulq_f32(s##n, k2))));
#else
#define A7(n) const float32x4_t p##n = vaddq_f32(k0, vmulq_f32(s##n, k1));
#endif
        CH4(A7)
#define A8(n) float32x4_t r##n = vmulq_f32(a##n, p##n);
        CH4(A8)
#define A9(n) r##n = vbslq_f32(vcgtq_f32(ay##n, ax##n), vsubq_f32(hp, r##n), r##n);
        CH4(A9)
#define A10(n) r##n = vbslq_f32(vcltzq_f32(x##n), vsubq_f32(pp, r##n), r##n);
        CH4(A10)
#define A11(n) const int32x4_t q##n = vcvtq_n_s32_f32(vreinterpretq_f32_u32(veorq_u32( \
                   vreinterpretq_u32_f32(r##n), vandq_u32(vreinterpretq_u32_f32(y##n), sm))), 13);
        CH4(A11)
        vst1q_s16(out,     vcombine_s16(vqmovn_s32(q0), vqmovn_s32(q1)));
        vst1q_s16(out + 8, vcombine_s16(vqmovn_s32(q2), vqmovn_s32(q3)));
    }
#undef CH4
#undef A1
#undef A2
#undef A3
#undef A4
#undef A5
#undef A6
#undef A7
#undef A8
#undef A9
#undef A10
#undef A11
    *prev_i = vgetq_lane_s16(pi, 7);
    *prev_q = vgetq_lane_s16(pq, 7);
}

#else /* reference */

/* FRECPE: the Arm reciprocal estimate (8 significant bits), for normal x > 0 */
static inline float recpe_f32(float x)
{
    union { float f; uint32_t u; } v;
    v.f = x;
    const uint32_t exp = (v.u >> 23) & 0xffu;
    uint32_t a = 256u | ((v.u >> 15) & 0xffu);
    a = a * 2u + 1u;
    const uint32_t r = ((1u << 19) / a + 1u) >> 1;      /* 256 .. 511 */
    v.u = ((253u - exp) << 23) | ((r & 0xffu) << 15);
    return v.f;
}

static inline int32_t atan2_q13(int32_t cross, int32_t dot)
{
    const float y = (float)cross, x = (float)dot;
    const float ax = x < 0.0f ? -x : x, ay = y < 0.0f ? -y : y;
    const float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
    if (mx == 0.0f) return 0;
    const float a = mn * recpe_f32(mx);
    const float s = a * a;
#if CVBS_ATAN_TERMS == 3
    float r = a * (ATAN_K0 + s * (ATAN_K1 + s * ATAN_K2));
#else
    float r = a * (ATAN_K0 + s * ATAN_K1);
#endif
    if (ay > ax) r = HALF_PI_F - r;
    if (x < 0.0f) r = PI_F - r;
    if (y < 0.0f) r = -r;
    return sat16((int32_t)(r * Q13_F));
}

static void disc_block(const int16_t *p, int stride, int n, int dc_i, int dc_q, int invert,
                       int32_t *prev_i, int32_t *prev_q, int16_t *out)
{
    int32_t pi = *prev_i, pq = *prev_q;
    for (int k = 0; k < n; k++, p += stride) {
        const int32_t ci = sat16(p[0] - dc_i);
        int32_t cq = sat16(p[1] - dc_q);
        if (invert) cq = sat16(-cq);
        /* modulo 2^32, like the vector multiply-accumulate */
        const int32_t cross = (int32_t)((uint32_t)(pi * cq) - (uint32_t)(pq * ci));
        const int32_t dot   = (int32_t)((uint32_t)(pi * ci) + (uint32_t)(pq * cq));
        out[k] = (int16_t)atan2_q13(cross, dot);
        pi = ci;
        pq = cq;
    }
    *prev_i = pi;
    *prev_q = pq;
}

#endif

/* ====================================================================================
 * Kernel 1b: discriminator for phase samples
 * Input is the phase of each I/Q sample as one byte (256 = one turn), as a sender that
 * has to squeeze the stream into 1 byte per sample would transmit it. The frequency is
 * then just the difference of consecutive bytes, and the wrap of 8-bit arithmetic is
 * the wrap of the angle. Output as kernel 1: Q13 rad/sample.
 * ==================================================================================== */
#define CVBS_PH8_K 25736   /* pi * 8192: (delta * 256) * K / 32768 = delta * 2 pi / 256 in Q13 */

static void disc_phase8(const uint8_t *p, int n, int invert, uint8_t *prev, int16_t *out)
{
    const int16_t k = (int16_t)(invert ? -CVBS_PH8_K : CVBS_PH8_K);
    uint8_t pv = *prev;
    int i = 0;
#if CVBS_NEON
    if (n >= 16) {
        uint8x16_t last = vdupq_n_u8(pv);
        const int16x8_t vk = vdupq_n_s16(k);
        for (; i + 16 <= n; i += 16) {
            const uint8x16_t cur = vld1q_u8(p + i);
            const int8x16_t dl = vreinterpretq_s8_u8(vsubq_u8(cur, vextq_u8(last, cur, 15)));
            vst1q_s16(out + i,     vqrdmulhq_s16(vshll_n_s8(vget_low_s8(dl), 8), vk));
            vst1q_s16(out + i + 8, vqrdmulhq_s16(vshll_n_s8(vget_high_s8(dl), 8), vk));
            last = cur;
        }
        pv = p[i - 1];
    }
#endif
    for (; i < n; i++) {
        const int32_t dl = (int8_t)(uint8_t)(p[i] - pv);
        out[i] = (int16_t)q15mul(dl * 256, k);
        pv = p[i];
    }
    *prev = pv;
}

/* A click is one sample that lies more than 1.3 rad outside the range of its two neighbours
 * (the threshold OpenDJI PR 15, 0x796935, found by trial). Both sides must be out of range:
 * a monotonic edge never is, and neither is the neighbour of a click. */
#define CVBS_SPIKE_Q13 10650

static inline int spike_hit(int32_t l, int32_t c, int32_t r, int32_t *mean)
{
    const int32_t lo = l < r ? l : r, hi = l < r ? r : l;
    const int32_t above = qsub16(c, hi), below = qsub16(lo, c);
    *mean = (l + r) >> 1;
    return (above > below ? above : below) > CVBS_SPIKE_Q13;
}

/* x[0 .. n-1] in place, judged by the samples as they were received. A sample needs its
 * successor: `ahead`, the one after the block (written to x[n], which is free), else the
 * last sample stays as it is (once per call). The first sample of the stream, and the first after a gap, has no
 * predecessor and stays too. */
static void despike_q13(fm_cvbs_demod_t *d, int16_t *x, int n, const int16_t *ahead)
{
    if (d->despike != CVBS_CLICK_SPIKES || n < 1) return;
    const int m = n + (ahead != NULL);
    if (ahead) x[n] = *ahead;
    const int16_t first = x[0], last = x[n - 1];
    int32_t l = d->spk_prev;
    int i = 0;
    for (; i < m - 1; i++) {
        const int32_t c = x[i];
        int32_t h;
        if (spike_hit(l, c, x[i + 1], &h)) x[i] = (int16_t)h;
        l = c;
    }
    if (!d->spk_have) x[0] = first;
    d->spk_prev = last;
    d->spk_have = 1;
}

/* ====================================================================================
 * Kernel 2: sync path
 *   m[k]  = mean of `dec` consecutive video samples (halving adds, Q13)
 *   vs[k] = mean of m[k-3 .. k]: a boxcar ~1 us long, the sync separator's low-pass
 * and a test for "all 8 samples inside [lo, hi]".
 * ==================================================================================== */
static void sync_means(const int16_t *v, int n, int dec, int16_t *m)
{
    int i = 0;
#if CVBS_NEON
    if (dec == 4) {
        for (; i + 32 <= n; i += 32) {
            const int16x8x4_t x = vld4q_s16(v + i);
            vst1q_s16(m + (i >> 2), vhaddq_s16(vhaddq_s16(x.val[0], x.val[1]), vhaddq_s16(x.val[2], x.val[3])));
        }
    } else if (dec == 2) {
        for (; i + 16 <= n; i += 16) {
            const int16x8x2_t x = vld2q_s16(v + i);
            vst1q_s16(m + (i >> 1), vhaddq_s16(x.val[0], x.val[1]));
        }
    }
#endif
    for (; i < n; i += dec) {
        const int16_t *x = v + i;
        int32_t r;
        if (dec == 1)      r = x[0];
        else if (dec == 2) r = hadd16(x[0], x[1]);
        else if (dec == 4) r = hadd16(hadd16(x[0], x[1]), hadd16(x[2], x[3]));
        else               r = hadd16(hadd16(hadd16(x[0], x[1]), hadd16(x[2], x[3])),
                                      hadd16(hadd16(x[4], x[5]), hadd16(x[6], x[7])));
        m[i / dec] = (int16_t)r;
    }
}

/* m[-3 .. nd-1] readable; vs[0 .. nd-1] written */
static void sync_lowpass(const int16_t *m, int nd, int16_t *vs)
{
    int k = 0;
#if CVBS_NEON
    for (; k + 8 <= nd; k += 8) {
        vst1q_s16(vs + k, vhaddq_s16(vhaddq_s16(vld1q_s16(m + k), vld1q_s16(m + k - 1)),
                                     vhaddq_s16(vld1q_s16(m + k - 2), vld1q_s16(m + k - 3))));
    }
#endif
    for (; k < nd; k++) vs[k] = (int16_t)hadd16(hadd16(m[k], m[k - 1]), hadd16(m[k - 2], m[k - 3]));
}

/* Number of leading groups of 8 samples (at most maxg) that lie entirely inside
 * [lo, hi]; *sum receives the sum of their samples. */
static inline int sync_idle_run(const int16_t *vs, int maxg, int32_t lo, int32_t hi, int32_t *sum)
{
    int g = 0;
#if CVBS_NEON
    const int16x8_t vlo = vdupq_n_s16((int16_t)lo), vhi = vdupq_n_s16((int16_t)hi);
    int32x4_t acc = vdupq_n_s32(0);
    for (; g < maxg; g++) {
        const int16x8_t v = vld1q_s16(vs + 8 * g);
        if (vmaxvq_u16(vorrq_u16(vcltq_s16(v, vlo), vcgtq_s16(v, vhi))) != 0) break;
        acc = vpadalq_s16(acc, v);
    }
    *sum = vaddvq_s32(acc);
#else
    int32_t acc = 0;
    for (; g < maxg; g++) {
        int32_t part = 0;
        int inside = 1;
        for (int i = 0; i < 8; i++) {
            const int32_t v = vs[8 * g + i];
            if (v < lo || v > hi) inside = 0;
            part += v;
        }
        if (!inside) break;
        acc += part;
    }
    *sum = acc;
#endif
    return g;
}

/* ====================================================================================
 * Kernel 3: luma FIR, symmetric, half length K
 *   y[m] = c[0] x[m] + sum_j c[j] (x[m-j] + x[m+j]) / 2,   n a multiple of 8
 * `plus`: x[m] added to that (saturating, last), in the same pass
 * ==================================================================================== */
static void luma_fir(const int16_t *x, int n, const int16_t *c, int K, int16_t *y, int plus)
{
    if (K <= 3) {
        const int16_t k1 = K >= 1 ? c[1] : 0, k2 = K >= 2 ? c[2] : 0, k3 = K >= 3 ? c[3] : 0;
#if CVBS_NEON
        const int16x8_t c0 = vdupq_n_s16(c[0]), c1 = vdupq_n_s16(k1), c2 = vdupq_n_s16(k2), c3 = vdupq_n_s16(k3);
        int m = 0;
        for (; m + 16 <= n; m += 16) {
            int16x8_t a0 = vld1q_s16(x + m), b0 = vld1q_s16(x + m + 8);
            int16x8_t a1 = vhaddq_s16(vld1q_s16(x + m - 1), vld1q_s16(x + m + 1));
            int16x8_t b1 = vhaddq_s16(vld1q_s16(x + m + 7), vld1q_s16(x + m + 9));
            int16x8_t a2 = vhaddq_s16(vld1q_s16(x + m - 2), vld1q_s16(x + m + 2));
            int16x8_t b2 = vhaddq_s16(vld1q_s16(x + m + 6), vld1q_s16(x + m + 10));
            int16x8_t a3 = vhaddq_s16(vld1q_s16(x + m - 3), vld1q_s16(x + m + 3));
            int16x8_t b3 = vhaddq_s16(vld1q_s16(x + m + 5), vld1q_s16(x + m + 11));
            const int16x8_t xa = a0, xb = b0;
            a0 = vqrdmulhq_s16(a0, c0); b0 = vqrdmulhq_s16(b0, c0);
            a1 = vqrdmulhq_s16(a1, c1); b1 = vqrdmulhq_s16(b1, c1);
            a2 = vqrdmulhq_s16(a2, c2); b2 = vqrdmulhq_s16(b2, c2);
            a3 = vqrdmulhq_s16(a3, c3); b3 = vqrdmulhq_s16(b3, c3);
            a0 = vqaddq_s16(a0, a1); b0 = vqaddq_s16(b0, b1);
            a2 = vqaddq_s16(a2, a3); b2 = vqaddq_s16(b2, b3);
            a0 = vqaddq_s16(a0, a2); b0 = vqaddq_s16(b0, b2);
            if (plus) { a0 = vqaddq_s16(a0, xa); b0 = vqaddq_s16(b0, xb); }
            vst1q_s16(y + m,     a0);
            vst1q_s16(y + m + 8, b0);
        }
        for (; m < n; m += 8) {
            const int16x8_t xa = vld1q_s16(x + m);
            const int16x8_t a0 = vqrdmulhq_s16(xa, c0);
            const int16x8_t a1 = vqrdmulhq_s16(vhaddq_s16(vld1q_s16(x + m - 1), vld1q_s16(x + m + 1)), c1);
            const int16x8_t a2 = vqrdmulhq_s16(vhaddq_s16(vld1q_s16(x + m - 2), vld1q_s16(x + m + 2)), c2);
            const int16x8_t a3 = vqrdmulhq_s16(vhaddq_s16(vld1q_s16(x + m - 3), vld1q_s16(x + m + 3)), c3);
            const int16x8_t r = vqaddq_s16(vqaddq_s16(a0, a1), vqaddq_s16(a2, a3));
            vst1q_s16(y + m, plus ? vqaddq_s16(r, xa) : r);
        }
#else
        for (int m = 0; m < n; m++) {
            const int32_t t0 = q15mul(x[m], c[0]);
            const int32_t t1 = q15mul(hadd16(x[m - 1], x[m + 1]), k1);
            const int32_t t2 = q15mul(hadd16(x[m - 2], x[m + 2]), k2);
            const int32_t t3 = q15mul(hadd16(x[m - 3], x[m + 3]), k3);
            const int32_t r = qadd16(qadd16(t0, t1), qadd16(t2, t3));
            y[m] = (int16_t)(plus ? qadd16(r, x[m]) : r);
        }
#endif
        return;
    }
    /* long filters (sample rates above ~20 MSPS): not a real-time configuration */
    for (int m = 0; m < n; m++) {
        int32_t acc = q15mul(x[m], c[0]);
        for (int j = 1; j <= K; j++) acc = qadd16(acc, q15mul(hadd16(x[m - j], x[m + j]), c[j]));
        y[m] = (int16_t)(plus ? qadd16(acc, x[m]) : acc);
    }
}

/* ====================================================================================
 * Kernel 4: chroma
 * A complex band-pass centred on the subcarrier, 2*dec taps long, evaluated once every
 * `dec` samples (chroma is ~1 MHz wide, there is no point in computing it per sample):
 *   P[k] = sum_j h[j] cos(w tau_j) x[dec k + j],  R[k] = sum_j h[j] sin(w tau_j) x[dec k + j]
 * then a rotation by the LO at the window centre, and one 3x2 matrix per line that holds
 * the burst phase, the color gain and the YUV->RGB weights. The result is what gets added
 * to luma: the R, G and B offsets (Q6 pixel units).
 * ==================================================================================== */
typedef struct {
    int            dec;         /* decimation; the band-pass has 2*dec taps */
    int            cn;          /* samples to produce, multiple of 8 */
    const int16_t *hc, *hs;     /* band-pass taps, first half (the second half mirrors it) */
    const int16_t *lo_c, *lo_s; /* LO at the window centres */
    int            shift;       /* left shift applied before the matrix */
    int16_t        m[6];        /* Q15: R<-u, R<-v, G<-u, G<-v, B<-u, B<-v */
    int16_t      (*prev)[CVBS_CHROMA_MAX];  /* PAL delay line (updated), or 0 */
    int            avg;         /* average with the delay line */
} chroma_cfg_t;

/* About [1 2 1] / 4 over a line's chroma samples (3.84 MHz apart), as (c + (l + r) / 2) / 2 rounded like SHADD and
 * URHADD: the band-pass lets about 1.6 MHz of noise either side of the subcarrier through, more than an FPV camera's
 * colour fills (setting picture_calm). n is a multiple of 8; the edge samples are repeated. */
static void chroma_lowpass(int16_t *x, int n)
{
    int i = 0;
    int32_t prev = x[0];
#if CVBS_NEON
    int16x8_t before = vdupq_n_s16(x[0]), now = vld1q_s16(x);
    for (; i < n; i += 8) {
        const int16x8_t next = i + 8 < n ? vld1q_s16(x + i + 8) : vdupq_n_s16(x[n - 1]);
        const int16x8_t side = vhaddq_s16(vextq_s16(before, now, 7), vextq_s16(now, next, 1));
        vst1q_s16(x + i, vrhaddq_s16(now, side));
        before = now; now = next;
    }
    return;
#endif
    for (; i < n; i++) {
        const int32_t c = x[i], next = x[i + 1 < n ? i + 1 : n - 1];
        x[i] = (int16_t)((c + hadd16(prev, next) + 1) >> 1);
        prev = c;
    }
}

static void chroma_line(const int16_t *x, const chroma_cfg_t *c, int16_t *dr, int16_t *dg, int16_t *db)
{
#if CVBS_NEON
    if (c->dec == 4) {
        const int16x8_t hc0 = vdupq_n_s16(c->hc[0]), hc1 = vdupq_n_s16(c->hc[1]);
        const int16x8_t hc2 = vdupq_n_s16(c->hc[2]), hc3 = vdupq_n_s16(c->hc[3]);
        const int16x8_t hs0 = vdupq_n_s16(c->hs[0]), hs1 = vdupq_n_s16(c->hs[1]);
        const int16x8_t hs2 = vdupq_n_s16(c->hs[2]), hs3 = vdupq_n_s16(c->hs[3]);
        const int16x8_t m0 = vdupq_n_s16(c->m[0]), m1 = vdupq_n_s16(c->m[1]), m2 = vdupq_n_s16(c->m[2]);
        const int16x8_t m3 = vdupq_n_s16(c->m[3]), m4 = vdupq_n_s16(c->m[4]), m5 = vdupq_n_s16(c->m[5]);
        const int16x8_t sh = vdupq_n_s16((int16_t)c->shift);
        for (int k = 0; k < c->cn; k += 8) {
            /* a.val[m] = x[4k + m], b.val[m] = x[4k + 4 + m] for 8 consecutive k */
            const int16x8x4_t a = vld4q_s16(x + 4 * k), b = vld4q_s16(x + 4 * k + 4);
            int16x8_t p = vqrdmulhq_s16(vhaddq_s16(a.val[0], b.val[3]), hc0);
            int16x8_t r = vqrdmulhq_s16(vhsubq_s16(a.val[0], b.val[3]), hs0);
            p = vqaddq_s16(p, vqrdmulhq_s16(vhaddq_s16(a.val[1], b.val[2]), hc1));
            r = vqaddq_s16(r, vqrdmulhq_s16(vhsubq_s16(a.val[1], b.val[2]), hs1));
            p = vqaddq_s16(p, vqrdmulhq_s16(vhaddq_s16(a.val[2], b.val[1]), hc2));
            r = vqaddq_s16(r, vqrdmulhq_s16(vhsubq_s16(a.val[2], b.val[1]), hs2));
            p = vqaddq_s16(p, vqrdmulhq_s16(vhaddq_s16(a.val[3], b.val[0]), hc3));
            r = vqaddq_s16(r, vqrdmulhq_s16(vhsubq_s16(a.val[3], b.val[0]), hs3));
            const int16x8_t lc = vld1q_s16(c->lo_c + k), ls = vld1q_s16(c->lo_s + k);
            int16x8_t u = vqsubq_s16(vqrdmulhq_s16(p, lc), vqrdmulhq_s16(r, ls));
            int16x8_t v = vqaddq_s16(vqrdmulhq_s16(p, ls), vqrdmulhq_s16(r, lc));
            u = vqshlq_s16(u, sh);
            v = vqshlq_s16(v, sh);
            int16x8_t cr = vqaddq_s16(vqrdmulhq_s16(u, m0), vqrdmulhq_s16(v, m1));
            int16x8_t cg = vqaddq_s16(vqrdmulhq_s16(u, m2), vqrdmulhq_s16(v, m3));
            int16x8_t cb = vqaddq_s16(vqrdmulhq_s16(u, m4), vqrdmulhq_s16(v, m5));
            if (c->prev) {
                const int16x8_t pr = vld1q_s16(c->prev[0] + k), pg = vld1q_s16(c->prev[1] + k), pb = vld1q_s16(c->prev[2] + k);
                vst1q_s16(c->prev[0] + k, cr);
                vst1q_s16(c->prev[1] + k, cg);
                vst1q_s16(c->prev[2] + k, cb);
                if (c->avg) {
                    cr = vhaddq_s16(cr, pr);
                    cg = vhaddq_s16(cg, pg);
                    cb = vhaddq_s16(cb, pb);
                }
            }
            vst1q_s16(dr + k, cr);
            vst1q_s16(dg + k, cg);
            vst1q_s16(db + k, cb);
        }
        return;
    }
#endif
    const int dec = c->dec, last = 2 * dec - 1;
    for (int k = 0; k < c->cn; k++) {
        const int16_t *w = x + dec * k;
        int32_t p = 0, r = 0;
        for (int m = 0; m < dec; m++) {
            p = qadd16(p, q15mul(hadd16(w[m], w[last - m]), c->hc[m]));
            r = qadd16(r, q15mul(hsub16(w[m], w[last - m]), c->hs[m]));
        }
        const int32_t lc = c->lo_c[k], ls = c->lo_s[k];
        const int32_t u = qshl16(qsub16(q15mul(p, lc), q15mul(r, ls)), c->shift);
        const int32_t v = qshl16(qadd16(q15mul(p, ls), q15mul(r, lc)), c->shift);
        int32_t cr = qadd16(q15mul(u, c->m[0]), q15mul(v, c->m[1]));
        int32_t cg = qadd16(q15mul(u, c->m[2]), q15mul(v, c->m[3]));
        int32_t cb = qadd16(q15mul(u, c->m[4]), q15mul(v, c->m[5]));
        if (c->prev) {
            const int32_t pr = c->prev[0][k], pg = c->prev[1][k], pb = c->prev[2][k];
            c->prev[0][k] = (int16_t)cr;
            c->prev[1][k] = (int16_t)cg;
            c->prev[2][k] = (int16_t)cb;
            if (c->avg) {
                cr = hadd16(cr, pr);
                cg = hadd16(cg, pg);
                cb = hadd16(cb, pb);
            }
        }
        dr[k] = (int16_t)cr;
        dg[k] = (int16_t)cg;
        db[k] = (int16_t)cb;
    }
}

/* ====================================================================================
 * Weak signal: the bandwidth follows the noise
 * FM noise rises with frequency, and at full bandwidth a weak picture is mostly grain and colour confetti. Once
 * the last field's median sync-tip noise passes WEAK_ON (about CNR 16) the filter after the line comb goes from the
 * equaliser to ever wider low-passes, and colour is smoothed across and down the lines and cored. Below 3/4 of
 * WEAK_ON the decoder is the strong-signal one, bit for bit. Measured offline on flight clips and real captures at
 * the edge of range, 2026-12-16: luma error -2 to -5 dB, colour noise -5 to -12 dB from CNR 12 to 2 (README).
 * ==================================================================================== */
#define WEAK_ON 14

static inline int32_t rhadd16(int32_t a, int32_t b) { return (a + b + 1) >> 1; }               /* SRHADD */

static void weak_field(fm_cvbs_demod_t *d)
{
    if (!d->wk_n) return;
    unsigned c = 0;
    int b = 0;
    while (b < 63 && (c += d->wk_hist[b]) <= d->wk_n / 2u) b++;
    const int med = 4 * b + 2;
    memset(d->wk_hist, 0, sizeof d->wk_hist);
    d->wk_n = 0;
    const int on = d->wk ? med >= WEAK_ON * 3 / 4 : med >= WEAK_ON;
    if (!on || d->no_weak || !d->chroma_ok) {
        if (d->wk) memcpy(d->comb_fir, d->comb_eq, sizeof d->comb_fir);
        d->wk = d->wk_lv = 0;
        return;
    }
    d->wk = med;
    /* Taps minus the unit impulse (as CVBS_EQ, Q16) between anchors: the equaliser, flat, [.16 .68 .16],
     * [1 4 6 4 1]/16, [1 6 15 20 15 6 1]/64 */
    static const int at[5] = { WEAK_ON, 20, 30, 48, 80 };
    static const int32_t an[5][CVBS_COMB_K] = { { 0, 0, 0 } /* comb_eq */, { 0, 0, 0 }, { 10486, 0, 0 }, { 16384, 4096, 0 }, { 15360, 6144, 1024 } };
    int k = 0;
    while (k < 3 && med >= at[k + 1]) k++;
    const int den = at[k + 1] - at[k];
    int num = med - at[k];
    num = num < 0 ? 0 : num > den ? den : num;
    int32_t side = 0;
    for (int i = 1; i <= CVBS_COMB_K; i++) {
        const int32_t lo = k ? an[k][i - 1] : d->comb_eq[i], hi = an[k + 1][i - 1];
        const int32_t v = lo * den + (hi - lo) * num;
        d->comb_fir[i] = (int16_t)((v + (v >= 0 ? den / 2 : -(den / 2))) / den);
        side += d->comb_fir[i];
    }
    d->comb_fir[0] = (int16_t)sat16(-side);
    /* Colour steps up at 34 and 62 and back only 8 lower: a steady signal's median moves a bin or two, and without
     * the margin the colour width flipped up to 30 times in 60 fields */
    const int lv = med >= (d->wk_lv >= 2 ? 54 : 62) ? 2 : med >= (d->wk_lv >= 1 ? 26 : 34) ? 1 : 0;
    d->wk_lv     = lv;
    d->wk_across = 2 << lv;
    d->wk_down   = lv == 2 ? 2 : 1;
    const int core = (med - WEAK_ON) * 15 / 64;
    d->wk_core   = core > 13 ? 13 : core;
    /* field_calm judges motion by the noise it is told; about half of the luma noise is left at 48 */
    const int tip = 256 - (med - WEAK_ON) * 128 / (48 - WEAK_ON);
    d->wk_tip    = tip < 128 ? 128 : tip > 256 ? 256 : tip;
}

/* Two box means of n (2, 4 or 8) in a row, centred: a triangle 2n - 1 wide. Each mean is a tree of rounding halving
 * adds; the edges are repeated once. Entries past cn + 32 may be stale: no output reaches them. */
static void weak_box(int16_t *x, int cn, int n)
{
    int16_t t[3][CVBS_CHROMA_MAX + 64];
    int16_t *s = t[0];
    for (int i = 0; i < 16; i++) s[i] = x[0];
    for (int i = 0; i < 48; i++) s[16 + cn + i] = x[cn - 1];
    memcpy(s + 16, x, (size_t)cn * sizeof *x);
    const int len = cn + 40;
    int o = 1;
    for (int pass = 0; pass < 2; pass++)
        for (int step = 1; step < n; step *= 2, o = 3 - o) {
            int16_t *r = t[o];
#if CVBS_NEON
            for (int j = 0; j < len; j += 8) vst1q_s16(r + j, vrhaddq_s16(vld1q_s16(s + j), vld1q_s16(s + j + step)));
#else
            for (int j = 0; j < len; j++) r[j] = (int16_t)rhadd16(s[j], s[j + step]);
#endif
            s = r;
        }
    memcpy(x, s + 16 - (n - 1), (size_t)cn * sizeof *x);
}

/* On the R and B offsets (V and U); G is made again from them, as the colour matrix would */
static void weak_chroma(fm_cvbs_demod_t *d, int cn, int16_t *dr, int16_t *dg, int16_t *db)
{
    int16_t *pl[2] = { dr, db };
    const int ok = d->wk_acc_ok && d->wk_acc_line == d->line_ctr - 1u, sd = d->wk_down;
    for (int p = 0; p < 2; p++) {
        int16_t *x = pl[p], *acc = d->wk_acc[p];
        if (!ok) { memcpy(acc, x, (size_t)cn * sizeof *x); continue; }
        int i = 0;
#if CVBS_NEON
        const int16x8_t nsh = vdupq_n_s16((int16_t)(1 - sd));
        for (; i + 8 <= cn; i += 8) {
            const int16x8_t a = vld1q_s16(acc + i), v = vaddq_s16(a, vshlq_s16(vhsubq_s16(vld1q_s16(x + i), a), nsh));
            vst1q_s16(acc + i, v);
            vst1q_s16(x + i, v);
        }
#endif
        for (; i < cn; i++) x[i] = acc[i] = (int16_t)(acc[i] + ((x[i] - acc[i]) >> sd));
    }
    d->wk_acc_line = d->line_ctr;
    d->wk_acc_ok = 1;
    const int n = d->wk_across;
    for (int p = 0; p < 2; p++) weak_box(pl[p], cn, n);
    /* Coring: U and V each lose wk_core luma codes (B = 2.032 U, R = 1.140 V, Q6) */
    const int tb = d->wk_core * 130, tr = d->wk_core * 73;
    int i = 0;
#if CVBS_NEON
    const int16x8_t vtb = vdupq_n_s16((int16_t)tb), vtr = vdupq_n_s16((int16_t)tr);
    const int16x8_t gb = vdupq_n_s16(6370), gr = vdupq_n_s16(16699);
    for (; i + 8 <= cn; i += 8) {
        const int16x8_t b = vld1q_s16(db + i), r = vld1q_s16(dr + i);
        const int16x8_t z = vdupq_n_s16(0);
        const int16x8_t mb = vmaxq_s16(vsubq_s16(vqabsq_s16(b), vtb), z), mr = vmaxq_s16(vsubq_s16(vqabsq_s16(r), vtr), z);
        const int16x8_t b2 = vbslq_s16(vcltzq_s16(b), vnegq_s16(mb), mb);
        const int16x8_t r2 = vbslq_s16(vcltzq_s16(r), vnegq_s16(mr), mr);
        vst1q_s16(db + i, b2);
        vst1q_s16(dr + i, r2);
        vst1q_s16(dg + i, vnegq_s16(vqaddq_s16(vqrdmulhq_s16(b2, gb), vqrdmulhq_s16(r2, gr))));
    }
#endif
    for (; i < cn; i++) {
        const int b = db[i], r = dr[i];
        const int mb = (b < -32767 ? 32767 : b < 0 ? -b : b) - tb, mr = (r < -32767 ? 32767 : r < 0 ? -r : r) - tr;
        const int b2 = b < 0 ? -(mb > 0 ? mb : 0) : (mb > 0 ? mb : 0), r2 = r < 0 ? -(mr > 0 ? mr : 0) : (mr > 0 ? mr : 0);
        db[i] = (int16_t)b2;
        dr[i] = (int16_t)r2;
        dg[i] = (int16_t)-qadd16(q15mul(b2, 6370), q15mul(r2, 16699));
    }
}

/* ====================================================================================
 * Kernel 5: 640 output pixels
 * Luma is interpolated between the two nearest samples, chroma takes the nearest
 * decimated sample; which samples and weights is tabulated per group of 8 pixels.
 * dr == 0 selects grayscale.
 * ==================================================================================== */
typedef struct {
    const uint16_t *base;           /* [group] first luma sample */
    const uint8_t (*idx)[16];       /* [group][2 * pixel] byte offset of the left sample */
    const int16_t (*w)[8];          /* [group][pixel] Q15 weight of the right sample */
    const uint16_t *cbase;          /* same for chroma */
    const uint8_t (*cidx)[16];
    int16_t         blank;          /* blanking level, Q13 */
    int             sy;             /* luma gain = my * 2^sy, to Q6 pixel units */
    int16_t         my;
    int             simd;
} px_cfg_t;

#ifdef CVBS_OUT_YUV
typedef struct { uint8_t *y, *cb, *cr; } px_out_t;
/* Full-range RGB to Rec.709 video range, as picture.c's field_lines_from_argb */
static inline void yuv_pair(uint32_t r0, uint32_t g0, uint32_t b0, uint32_t r1, uint32_t g1, uint32_t b1, uint8_t *y, uint8_t *cb, uint8_t *cr)
{
    y[0] = (uint8_t)(16 + ((47 * r0 + 157 * g0 + 16 * b0 + 128) >> 8));
    y[1] = (uint8_t)(16 + ((47 * r1 + 157 * g1 + 16 * b1 + 128) >> 8));
    const int b = (int)(b0 + b1 + 1) >> 1, g = (int)(g0 + g1 + 1) >> 1, r = (int)(r0 + r1 + 1) >> 1;
    *cb = (uint8_t)(128 + ((112 * b - 86 * g - 26 * r + 128) >> 8));
    *cr = (uint8_t)(128 + ((112 * r - 102 * g - 10 * b + 128) >> 8));
}
#if CVBS_NEON
static inline void yuv16(uint8x16_t b, uint8x16_t g, uint8x16_t r, uint8_t *y, uint8_t *cb, uint8_t *cr)
{
    uint16x8_t lo = vmull_u8(vget_low_u8(r), vdup_n_u8(47)), hi = vmull_high_u8(r, vdupq_n_u8(47));
    lo = vmlal_u8(lo, vget_low_u8(g), vdup_n_u8(157)); hi = vmlal_high_u8(hi, g, vdupq_n_u8(157));
    lo = vmlal_u8(lo, vget_low_u8(b), vdup_n_u8(16));  hi = vmlal_high_u8(hi, b, vdupq_n_u8(16));
    vst1q_u8(y, vaddq_u8(vrshrn_high_n_u16(vrshrn_n_u16(lo, 8), hi, 8), vdupq_n_u8(16)));
    const int16x8_t b2 = vreinterpretq_s16_u16(vrshrq_n_u16(vpaddlq_u8(b), 1));
    const int16x8_t g2 = vreinterpretq_s16_u16(vrshrq_n_u16(vpaddlq_u8(g), 1));
    const int16x8_t r2 = vreinterpretq_s16_u16(vrshrq_n_u16(vpaddlq_u8(r), 1));
    const int16x8_t u = vmlaq_n_s16(vmlaq_n_s16(vmulq_n_s16(b2, 112), g2, -86), r2, -26);
    const int16x8_t w = vmlaq_n_s16(vmlaq_n_s16(vmulq_n_s16(r2, 112), g2, -102), b2, -10);
    vst1_u8(cb, vreinterpret_u8_s8(veor_s8(vrshrn_n_s16(u, 8), vdup_n_s8(-128))));
    vst1_u8(cr, vreinterpret_u8_s8(veor_s8(vrshrn_n_s16(w, 8), vdup_n_s8(-128))));
}
#endif
#define PX_OUT_T px_out_t
#else
#define PX_OUT_T uint32_t *
#endif

/* ---- Live grade before the pixel pack ----
 * NEON cannot gather a full tone map. Fit gamma once per settings change, then evaluate it
 * on Q6 luma before clipping. One sequence count keeps the entire line on the same grade. */
#define GRADE_ONE  (255 * 64)
#define GRADE_UNIT 8192                         /* chroma gain of saturation 100 %, Q13 */
#define FILM_BINS 64                            /* table bins: one 4-register TBL per plane */
#define FILM_BIN_SHIFT 8                        /* a bin is 256 Q6 luma units (64 * 256 > GRADE_ONE) */
#define FILM_TAB_WORDS (4 * FILM_BINS / 8)      /* 4 planes of 64 bytes as aligned atomic uint64_t */
enum { TONE_NONE, TONE_LINEAR, TONE_GAMMA };
typedef union {
    struct {
        uint8_t base_lo[FILM_BINS], base_hi[FILM_BINS];   /* Q6 luma at bin starts, planar for byte TBL */
        uint8_t slope[FILM_BINS];               /* half the Q6 rise over one bin, rounded down */
        uint8_t taper[FILM_BINS];               /* Q8 shadow taper */
    };
    uint64_t words[FILM_TAB_WORDS];
} grade_film_tables_t;
_Static_assert(sizeof(grade_film_tables_t) == 4 * FILM_BINS, "film table words cover the byte tables");

typedef struct {
    int32_t chroma;     /* Q13 */
    int32_t kl, kc;     /* Q31 scales of grade_colour(): chroma / 220 and chroma / 1024 */
    int32_t tone;       /* TONE_* */
    int32_t film;       /* CVBS_FILM_* */
    int32_t f_fixed;    /* nonzero: film On, the fixed-point film kernel draws the line; 0 = legacy path */
    int32_t f_fbq6, f_fwbq6;    /* fixed-point Q6 endpoints */
    int32_t f_taper_mul;        /* taper table index: raw * mul >> FILM_BIN_SHIFT */
    int32_t f_fx_a1, f_fx_c2, f_fx_c3; /* fixed cubic chord constants, Q12/Q13/Q14 */
    float   k, c0;      /* v = k * g + c0, Q6 */
    float   p;          /* gamma exponent, 100 / gamma */
    float   oct[16];    /* GRADE_ONE^(1-p) * 2^(e p), e the octave of x: x = 2^e m, 1 <= m < 2 */
    float   a[5];       /* m^p ~ a0 + a1 t + ... + a4 t^4, t = m - 1 (Chebyshev interpolation, 1.3e-5) */
    grade_film_tables_t film_tab;               /* the line's own snapshot, copied under the seqlock */
} grade_t;
static struct { unsigned seq; grade_t g; } g_grade = { .g = { .chroma = GRADE_UNIT } };

typedef struct {
    float c, glow, b, w;        /* f(x) = b + (w - b)(c1 x + c2 x^2 + c3 x^3), c1..c3 from c and glow */
    float as, ys;               /* shadow taper 1 - as*(1-smoothstep(x/ys)) */
} grade_film_cfg_t;
/* Film Soft and Strong: a cubic S curve pivoting near 18 % grey, with a shadow chroma taper. */
static const grade_film_cfg_t GRADE_FILM[] = {
    { 0.65f, 0.15f, 0.005f, 0.978f, 0.10f, 0.20f },   /* Soft */
    { 1.00f, 0.35f, 0.010f, 0.958f, 0.15f, 0.25f },   /* Strong */
};

static int grade_clamp(int v, int lo, int hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* x^p for the gamma as GRADE_ONE^(1-p) 2^(e p) m^p: a table over the octave e, which the vector code
 * reads with one TBL, and a quartic in the mantissa, interpolated at Chebyshev nodes (on the settings
 * thread, so the decoder needs no log or exp). */
static void grade_gamma_fit(grade_t *g, double p)
{
    for (int e = 0; e < 16; e++) g->oct[e] = (float)(pow(GRADE_ONE, 1.0 - p) * pow(2.0, e * p));
    double v[5][6];
    for (int i = 0; i < 5; i++) {
        const double t = 0.5 + 0.5 * cos((2 * i + 1) * M_PI / 10);
        for (int j = 0; j < 5; j++) v[i][j] = pow(t, j);
        v[i][5] = pow(1.0 + t, p);
    }
    for (int col = 0; col < 5; col++) {          /* Gauss-Jordan with partial pivoting */
        int piv = col;
        for (int r = col + 1; r < 5; r++) if (fabs(v[r][col]) > fabs(v[piv][col])) piv = r;
        for (int j = 0; j < 6; j++) { const double t = v[col][j]; v[col][j] = v[piv][j]; v[piv][j] = t; }
        for (int r = 0; r < 5; r++) {
            if (r == col) continue;
            const double f = v[r][col] / v[col][col];
            for (int j = col; j < 6; j++) v[r][j] -= f * v[col][j];
        }
    }
    for (int i = 0; i < 5; i++) g->a[i] = (float)(v[i][5] / v[i][i]);
}

/* The film curve in float, settings thread only; explicit FMAs keep the tables independent of FP contraction. */
static inline float grade_film_x_h2(float x, float c1, float c2, float c3, float b, float w)
{
    if (x < 0.0f) x = 0.0f;
    if (x > 1.0f) x = 1.0f;
    float q = c3;
    q = __builtin_fmaf(q, x, c2);
    q = __builtin_fmaf(q, x, c1);
    q = __builtin_fmaf(q, x, 0.0f);
    return __builtin_fmaf(w - b, q, b);
}

/* Fit the fixed-point film constants for one strength on the settings thread. */
static void grade_film_fit(grade_t *g, int film, float co[5])
{
    co[0] = co[1] = co[2] = co[3] = co[4] = 0.0f;
    if (!film) {
        g->f_fixed = 0;
        return;
    }
    const grade_film_cfg_t *fp = &GRADE_FILM[film - 1];
    const double m = pow(0.18, 1.0 / 2.2), cc = fp->c;
    const double c1 = 1.0 - 1.4 * cc * m;
    const double c2 = 1.4 * cc * (1.0 + m) + 0.1 * fp->glow;
    const double c3 = -1.4 * cc;
    const float c1f = (float)c1, c2f = (float)c2, c3f = (float)c3;
    const float bf = fp->b, wf = fp->w;
    const float f_wb = grade_film_x_h2(1.0f, c1f, c2f, c3f, bf, wf);
    g->f_fixed = 2;
    const int qb = (int)lrint(fp->b * (double)GRADE_ONE);
    const int qw = (int)lrint((double)f_wb * (double)GRADE_ONE);
    g->f_fbq6 = grade_clamp(qb, 0, GRADE_ONE);
    g->f_fwbq6 = grade_clamp(qw, 0, GRADE_ONE);
    const double ccq = (double)GRADE_ONE / 16384.0, dlt = (double)fp->w - (double)fp->b;
    g->f_fx_a1 = (int32_t)lrint(dlt * c1 * 4096.0);
    const int c2q = (int32_t)lrint(dlt * c2 / ccq * 8192.0);
    const int c3q = (int32_t)lrint(dlt * c3 / (ccq * ccq) * 16384.0);
    g->f_fx_c2 = grade_clamp(c2q, -32768, 32767);
    g->f_fx_c3 = grade_clamp(c3q, -32768, 32767);
    g->f_taper_mul = (int32_t)lrintf(1.0f / fp->ys);
    co[0] = c1f; co[1] = c2f; co[2] = c3f; co[3] = bf; co[4] = wf;
}

/* Build the four 64-byte tables in the settings thread's local grade snapshot. Endpoints are the curve at
 * the bin starts; the slope is half the rise to the next endpoint, rounded down, so a bin never overshoots
 * the next endpoint and adjacent bins stay monotone. The presets' largest rise per bin is 336 Q6. The last
 * bin ends at x = 1 (192 units), so its rise is scaled up to a full bin. */
static void grade_lut_fit(grade_t *g, grade_film_tables_t *t, const float co[5], float as)
{
    if (!g->f_fixed) return;
    const float c1 = co[0], c2 = co[1], c3 = co[2], b = co[3], w = co[4];
    int endpoint[FILM_BINS + 1];
    for (int i = 0; i <= FILM_BINS; i++) {
        double x = (double)(i << FILM_BIN_SHIFT) / (double)GRADE_ONE;
        if (x > 1.0) x = 1.0;
        const float fx = grade_film_x_h2((float)x, c1, c2, c3, b, w);
        endpoint[i] = grade_clamp((int)lrintf(fx * (float)GRADE_ONE), 0, GRADE_ONE);
    }
    for (int i = 0; i < FILM_BINS; i++) {
        t->base_lo[i] = (uint8_t)endpoint[i];
        t->base_hi[i] = (uint8_t)(endpoint[i] >> 8);
        int rise = endpoint[i + 1] - endpoint[i];
        if (i == FILM_BINS - 1) rise = rise * (1 << FILM_BIN_SHIFT) / (GRADE_ONE - (i << FILM_BIN_SHIFT));
        t->slope[i] = (uint8_t)grade_clamp(rise / 2, 0, 255);
    }
    for (int i = 0; i < FILM_BINS; i++) {
        float tt = ((float)(4 * i) + 1.5f) / 255.0f;     /* centre of the 4 entries of the 256-entry shape */
        if (tt > 1.0f) tt = 1.0f;
        const float sm = tt * tt * (3.0f - 2.0f * tt);
        const float tap = 1.0f - as * (1.0f - sm);
        const int q8 = (int)lrintf(tap * 255.0f);
        t->taper[i] = (uint8_t)grade_clamp(q8, 0, 255);
    }
}

static int32_t grade_tone_kind(int contrast, int brightness, int gamma, int film)
{
    if (film != 0) return TONE_LINEAR;          /* film replaces legacy gamma/contrast/brightness */
    if (gamma != 100) return TONE_GAMMA;
    if (contrast != 100 || brightness != 0) return TONE_LINEAR;
    return TONE_NONE;
}

void fm_cvbs_grade_set(int saturation, int contrast, int brightness, int gamma, int film)
{
    static int last[5] = { 100, 100, 0, 100, 0 };
    saturation = grade_clamp(saturation, 0, 200);
    contrast   = grade_clamp(contrast, 0, 200);
    brightness = grade_clamp(brightness, -100, 100);
    gamma      = grade_clamp(gamma, 50, 200);
    film       = grade_clamp(film, CVBS_FILM_OFF, CVBS_FILM_STRONG);
    if (last[0] == saturation && last[1] == contrast && last[2] == brightness && last[3] == gamma && last[4] == film) return;
    last[0] = saturation; last[1] = contrast; last[2] = brightness; last[3] = gamma; last[4] = film;

    const double k = contrast / 100.0, p = 100.0 / gamma;
    float co[5];
    grade_t g = {
        .chroma = (saturation * GRADE_UNIT + 50) / 100,
        .kl     = (int32_t)lround((saturation * GRADE_UNIT + 50) / 100 * (262144.0 / 220.0)),
        .kc     = (saturation * GRADE_UNIT + 50) / 100 * 256,
        .tone   = grade_tone_kind(contrast, brightness, gamma, film),
        .film   = film,
        .k      = (float)k,
        .c0     = (float)(GRADE_ONE * (0.5 - 0.5 * k + brightness * (0.25 / 100.0))),
        .p      = (float)p,
    };
    grade_gamma_fit(&g, p);
    grade_film_fit(&g, film, co);
    if (film) grade_lut_fit(&g, &g.film_tab, co, GRADE_FILM[film - 1].as);
    __atomic_store_n(&g_grade.seq, g_grade.seq + 1, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);    /* the odd count before any change below */
    __atomic_store(&g_grade.g.chroma, &g.chroma, __ATOMIC_RELAXED);
    __atomic_store(&g_grade.g.kl, &g.kl, __ATOMIC_RELAXED);
    __atomic_store(&g_grade.g.kc, &g.kc, __ATOMIC_RELAXED);
    __atomic_store(&g_grade.g.tone, &g.tone, __ATOMIC_RELAXED);
    __atomic_store(&g_grade.g.film, &g.film, __ATOMIC_RELAXED);
    __atomic_store(&g_grade.g.f_fixed, &g.f_fixed, __ATOMIC_RELAXED);
    __atomic_store(&g_grade.g.f_fbq6, &g.f_fbq6, __ATOMIC_RELAXED);
    __atomic_store(&g_grade.g.f_fwbq6, &g.f_fwbq6, __ATOMIC_RELAXED);
    __atomic_store(&g_grade.g.f_taper_mul, &g.f_taper_mul, __ATOMIC_RELAXED);
    __atomic_store(&g_grade.g.f_fx_a1, &g.f_fx_a1, __ATOMIC_RELAXED);
    __atomic_store(&g_grade.g.f_fx_c2, &g.f_fx_c2, __ATOMIC_RELAXED);
    __atomic_store(&g_grade.g.f_fx_c3, &g.f_fx_c3, __ATOMIC_RELAXED);
    if (g.f_fixed) {
        for (int i = 0; i < FILM_TAB_WORDS; i++)
            __atomic_store(&g_grade.g.film_tab.words[i], &g.film_tab.words[i], __ATOMIC_RELAXED);
    }
    __atomic_store(&g_grade.g.k, &g.k, __ATOMIC_RELAXED);
    __atomic_store(&g_grade.g.c0, &g.c0, __ATOMIC_RELAXED);
    __atomic_store(&g_grade.g.p, &g.p, __ATOMIC_RELAXED);
    for (int i = 0; i < 16; i++) __atomic_store(&g_grade.g.oct[i], &g.oct[i], __ATOMIC_RELAXED);
    for (int i = 0; i < 5; i++) __atomic_store(&g_grade.g.a[i], &g.a[i], __ATOMIC_RELAXED);
    __atomic_store_n(&g_grade.seq, g_grade.seq + 1, __ATOMIC_RELEASE);
}

static void grade_read(grade_t *g)
{
    for (;;) {
        const unsigned seq = __atomic_load_n(&g_grade.seq, __ATOMIC_ACQUIRE);
        if (seq & 1) continue;
        __atomic_load(&g_grade.g.chroma, &g->chroma, __ATOMIC_RELAXED);
        __atomic_load(&g_grade.g.kl, &g->kl, __ATOMIC_RELAXED);
        __atomic_load(&g_grade.g.kc, &g->kc, __ATOMIC_RELAXED);
        __atomic_load(&g_grade.g.tone, &g->tone, __ATOMIC_RELAXED);
        __atomic_load(&g_grade.g.film, &g->film, __ATOMIC_RELAXED);
        __atomic_load(&g_grade.g.f_fixed, &g->f_fixed, __ATOMIC_RELAXED);
        __atomic_load(&g_grade.g.f_fbq6, &g->f_fbq6, __ATOMIC_RELAXED);
        __atomic_load(&g_grade.g.f_fwbq6, &g->f_fwbq6, __ATOMIC_RELAXED);
        __atomic_load(&g_grade.g.f_taper_mul, &g->f_taper_mul, __ATOMIC_RELAXED);
        __atomic_load(&g_grade.g.f_fx_a1, &g->f_fx_a1, __ATOMIC_RELAXED);
        __atomic_load(&g_grade.g.f_fx_c2, &g->f_fx_c2, __ATOMIC_RELAXED);
        __atomic_load(&g_grade.g.f_fx_c3, &g->f_fx_c3, __ATOMIC_RELAXED);
        if (g->f_fixed) {
            for (int i = 0; i < FILM_TAB_WORDS; i++)
                __atomic_load(&g_grade.g.film_tab.words[i], &g->film_tab.words[i], __ATOMIC_RELAXED);
        }
        __atomic_load(&g_grade.g.k, &g->k, __ATOMIC_RELAXED);
        __atomic_load(&g_grade.g.c0, &g->c0, __ATOMIC_RELAXED);
        __atomic_load(&g_grade.g.p, &g->p, __ATOMIC_RELAXED);
        for (int i = 0; i < 16; i++) __atomic_load(&g_grade.g.oct[i], &g->oct[i], __ATOMIC_RELAXED);
        for (int i = 0; i < 5; i++) __atomic_load(&g_grade.g.a[i], &g->a[i], __ATOMIC_RELAXED);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);    /* the loads complete before the count's second read */
        if (__atomic_load_n(&g_grade.seq, __ATOMIC_RELAXED) == seq) return;
    }
}

/* x^p between black and white, the curve's end slopes outside them; the vector code's operations in
 * its order, fused where it fuses, so both give the same bits */
static inline float grade_gamma(float x, const grade_t *g)
{
    if (x <= 0.0f) return x;
    if (x >= (float)GRADE_ONE) return __builtin_fmaf(x - (float)GRADE_ONE, g->p, (float)GRADE_ONE);
    uint32_t b;
    memcpy(&b, &x, sizeof b);
    const int e = (int)(b >> 23) - 127;
    b = (b & 0x7fffffu) | 0x3f800000u;
    float m;
    memcpy(&m, &b, sizeof m);
    const float t = m - 1.0f;
    float q = g->a[4];
    q = __builtin_fmaf(q, t, g->a[3]);
    q = __builtin_fmaf(q, t, g->a[2]);
    q = __builtin_fmaf(q, t, g->a[1]);
    q = __builtin_fmaf(q, t, g->a[0]);
    return g->oct[e] * q;
}

/* Fixed-point Q15 multiply, identical rounding and saturation in scalar and NEON (SQRDMULH):
 * result = sat16((2*a*b + 32768) >> 16). */
static inline int32_t fx_qrd16(int32_t a, int32_t b)
{
    int64_t v = ((int64_t)a * b * 2 + 32768) >> 16;
    if (v < -32768) v = -32768;
    if (v > 32767) v = 32767;
    return (int32_t)v;
}

/* 64-bin Q6 luma endpoints + slope interpolation, identical arithmetic in scalar and NEON. */
static inline int32_t grade_lum_table_q6(int32_t y, const grade_film_tables_t *t)
{
    y = grade_clamp(y, 0, GRADE_ONE);
    const int idx = y >> FILM_BIN_SHIFT, frac = y & ((1 << FILM_BIN_SHIFT) - 1);
    const int endpoint = t->base_lo[idx] | (t->base_hi[idx] << 8);
    const int add = ((int32_t)t->slope[idx] * frac + 64) >> 7;
    return grade_clamp(endpoint + add, 0, GRADE_ONE);
}

/* Fixed-point cubic chord: exact secant of the film curve at the clamped RGB channel extremes, no table
 * finite difference (which vanishes when both ends clamp and is noisy at tiny chroma spans). */
static inline int32_t fx_chord_cubic_q15(int32_t raw, int32_t dhi, int32_t dlo, const grade_t *gr)
{
    if (raw < 0) raw = 0;
    if (raw > GRADE_ONE) raw = GRADE_ONE;
    int32_t m = raw + dhi, l = raw + dlo;
    if (m < 0) m = 0;
    if (m > GRADE_ONE) m = GRADE_ONE;
    if (l < 0) l = 0;
    if (l > GRADE_ONE) l = GRADE_ONE;
    const int32_t S = m + l;
    const int32_t E = fx_qrd16(m, m) + fx_qrd16(m, l) + fx_qrd16(l, l);
    const int32_t q12 = gr->f_fx_a1 + fx_qrd16(gr->f_fx_c2, S) + fx_qrd16(gr->f_fx_c3, E);
    const int32_t c12 = grade_clamp(q12, 0, 4096);
    const int32_t c15 = c12 * 8;
    if (c15 > 32767) return 32767;
    return c15;
}

static inline int32_t fx_taper_apply(int32_t chord, int32_t raw, const grade_t *gr, const grade_film_tables_t *t)
{
    int32_t idx = (int32_t)(((int64_t)raw * gr->f_taper_mul) >> 8);
    if (idx < 0) idx = 0;
    if (idx > FILM_BINS - 1) idx = FILM_BINS - 1;
    const int32_t q8 = (int32_t)t->taper[idx];
    const int32_t tap15 = (q8 << 7) + (q8 >> 1);   /* Q15 of q8/255, plateau = 32767 */
    return fx_qrd16(chord, tap15);
}

static inline void fx_bounds(int32_t chord, int32_t dhi, int32_t dlo, int32_t raw, const grade_t *gr,
                             int32_t *lolim, int32_t *hilim)
{
    const int32_t offhi = (int32_t)(((int64_t)chord * dhi + 16384) >> 15);
    const int32_t offlo = (int32_t)(((int64_t)chord * dlo + 16384) >> 15);
    const int32_t rc = grade_clamp(raw, 0, GRADE_ONE);
    int32_t m = rc + dhi, l = rc + dlo;
    if (m < 0) m = 0;
    if (m > GRADE_ONE) m = GRADE_ONE;
    if (l < 0) l = 0;
    if (l > GRADE_ONE) l = GRADE_ONE;
    int32_t upper = gr->f_fwbq6 - offhi;
    int32_t lower = gr->f_fbq6 - offlo;
    if (upper < 0) upper = 0;
    if (upper > GRADE_ONE) upper = GRADE_ONE;
    if (lower < 0) lower = 0;
    if (lower > GRADE_ONE) lower = GRADE_ONE;
    if (m - l <= 13056) lower = 0;           /* clamped spread > 0.8 gate */
    if (lower > upper) { const int32_t s = lower; lower = upper; upper = s; }
    *lolim = lower;
    *hilim = upper;
}

/* Q6 luma through the legacy tone curve, to black..white (film On takes the fixed path instead). */
static inline int32_t grade_tone(int32_t y, const grade_t *g)
{
    float v = (float)y;
    if (g->tone == TONE_GAMMA) v = grade_gamma(v, g);
    v = __builtin_fmaf(v, g->k, g->c0);
    v = __builtin_fmaxf(v, 0.0f);
    v = __builtin_fminf(v, (float)GRADE_ONE);
    return (int32_t)__builtin_nearbyintf(v);
}

#ifdef CVBS_OUT_YUV
/* The line's colour, once per chroma sample instead of per pixel: the converter's luma weights on the
 * offsets as a Q6 luma correction, lo = (47 dR + 157 dG + 16 dB) / 220, and its colour weights, which sum
 * to zero so Y drops out, as cb = (112 dB - 86 dG - 26 dR) / 1024 and cr = (112 dR - 102 dG - 10 dB) / 1024
 * (a pair of them is the pixel pair's Cb - 128 in 1/32 codes). The saturation gain is in the Q31 scales
 * (SQRDMULH). Samples [0, n): n from the last group's base, so only samples the caller set are read. */
typedef struct {
    int16_t lo[CVBS_CHROMA_MAX], cb[CVBS_CHROMA_MAX], cr[CVBS_CHROMA_MAX];
    int16_t dhi[CVBS_CHROMA_MAX], dlo[CVBS_CHROMA_MAX];   /* scaled RGB deviations from luma, Q6 */
} grade_colour_t;

static inline int16_t grade_q31(int32_t a, int32_t k)       /* SQRDMULH, then SQXTN */
{
    return (int16_t)sat16((int32_t)(((int64_t)a * k * 2 + (1LL << 31)) >> 32));
}

static inline void grade_hi_lo(int32_t r, int32_t g, int32_t b, int32_t chroma, int16_t *hi, int16_t *lo)
{
    const int32_t sr = sat16((r * chroma + 4096) >> 13);
    const int32_t sg = sat16((g * chroma + 4096) >> 13);
    const int32_t sb = sat16((b * chroma + 4096) >> 13);
    int32_t mx = sr > sg ? sr : sg;
    if (sb > mx) mx = sb;
    int32_t mn = sr < sg ? sr : sg;
    if (sb < mn) mn = sb;
    *hi = (int16_t)mx;
    *lo = (int16_t)mn;
}

static void grade_colour(const px_cfg_t *c, const int16_t *dr, const int16_t *dg, const int16_t *db, const grade_t *gr,
                         grade_colour_t *o)
{
    int n = (c->cbase[CVBS_PX_GROUPS - 1] + 8 + 7) & ~7;
    if (n > CVBS_CHROMA_MAX) n = CVBS_CHROMA_MAX & ~7;
    int i = 0;
#if CVBS_NEON
    for (; i + 8 <= n; i += 8) {      /* eight at a time: two independent chains for the in-order core */
        const int16x8_t r = vld1q_s16(dr + i), g = vld1q_s16(dg + i), b = vld1q_s16(db + i);
        const int32x4_t l0 = vmlal_n_s16(vmlal_n_s16(vmull_n_s16(vget_low_s16(r), 47), vget_low_s16(g), 157), vget_low_s16(b), 16);
        const int32x4_t l1 = vmlal_high_n_s16(vmlal_high_n_s16(vmull_high_n_s16(r, 47), g, 157), b, 16);
        const int32x4_t b0 = vmlsl_n_s16(vmlsl_n_s16(vmull_n_s16(vget_low_s16(b), 112), vget_low_s16(g), 86), vget_low_s16(r), 26);
        const int32x4_t b1 = vmlsl_high_n_s16(vmlsl_high_n_s16(vmull_high_n_s16(b, 112), g, 86), r, 26);
        const int32x4_t r0 = vmlsl_n_s16(vmlsl_n_s16(vmull_n_s16(vget_low_s16(r), 112), vget_low_s16(g), 102), vget_low_s16(b), 10);
        const int32x4_t r1 = vmlsl_high_n_s16(vmlsl_high_n_s16(vmull_high_n_s16(r, 112), g, 102), b, 10);
        vst1q_s16(o->lo + i, vqmovn_high_s32(vqmovn_s32(vqrdmulhq_n_s32(l0, gr->kl)), vqrdmulhq_n_s32(l1, gr->kl)));
        vst1q_s16(o->cb + i, vqmovn_high_s32(vqmovn_s32(vqrdmulhq_n_s32(b0, gr->kc)), vqrdmulhq_n_s32(b1, gr->kc)));
        vst1q_s16(o->cr + i, vqmovn_high_s32(vqmovn_s32(vqrdmulhq_n_s32(r0, gr->kc)), vqrdmulhq_n_s32(r1, gr->kc)));
        if (!gr->f_fixed) continue;             /* only the film kernel reads the channel extremes */
        const int16x8_t ck = vdupq_n_s16((int16_t)gr->chroma), round = vdupq_n_s32(4096);
        int32x4_t sr0 = vshrq_n_s32(vaddq_s32(vmull_s16(vget_low_s16(r), vget_low_s16(ck)), round), 13);
        int32x4_t sr1 = vshrq_n_s32(vaddq_s32(vmull_high_s16(r, ck), round), 13);
        int32x4_t sg0 = vshrq_n_s32(vaddq_s32(vmull_s16(vget_low_s16(g), vget_low_s16(ck)), round), 13);
        int32x4_t sg1 = vshrq_n_s32(vaddq_s32(vmull_high_s16(g, ck), round), 13);
        int32x4_t sb0 = vshrq_n_s32(vaddq_s32(vmull_s16(vget_low_s16(b), vget_low_s16(ck)), round), 13);
        int32x4_t sb1 = vshrq_n_s32(vaddq_s32(vmull_high_s16(b, ck), round), 13);
        const int16x8_t vhi = vmaxq_s16(vmaxq_s16(vqmovn_high_s32(vqmovn_s32(sr0), sr1), vqmovn_high_s32(vqmovn_s32(sg0), sg1)),
                                        vqmovn_high_s32(vqmovn_s32(sb0), sb1));
        const int16x8_t vlo = vminq_s16(vminq_s16(vqmovn_high_s32(vqmovn_s32(sr0), sr1), vqmovn_high_s32(vqmovn_s32(sg0), sg1)),
                                        vqmovn_high_s32(vqmovn_s32(sb0), sb1));
        vst1q_s16(o->dhi + i, vhi);
        vst1q_s16(o->dlo + i, vlo);
    }
#endif
    for (; i < n; i++) {
        const int32_t r = dr[i], g = dg[i], b = db[i];
        o->lo[i] = grade_q31(47 * r + 157 * g + 16 * b, gr->kl);
        o->cb[i] = grade_q31(112 * b - 86 * g - 26 * r, gr->kc);
        o->cr[i] = grade_q31(112 * r - 102 * g - 10 * b, gr->kc);
        if (gr->f_fixed) grade_hi_lo(r, g, b, gr->chroma, &o->dhi[i], &o->dlo[i]);
    }
}
#endif

static void pixels_line_neutral(const int16_t *yb, const px_cfg_t *c, const int16_t *dr, const int16_t *dg,
                                const int16_t *db, PX_OUT_T row)
{
#if CVBS_NEON
    if (c->simd) {
        const int16x8_t blank = vdupq_n_s16(c->blank), my = vdupq_n_s16(c->my), sy = vdupq_n_s16((int16_t)c->sy);
        const uint8x16_t two = vdupq_n_u8(2);
#define PX_GROUP(g, o) do { \
            const uint8_t *src = (const uint8_t *)(yb + c->base[g]); \
            uint8x16x2_t t; \
            t.val[0] = vld1q_u8(src); \
            t.val[1] = vld1q_u8(src + 16); \
            const uint8x16_t ix = vld1q_u8(c->idx[g]); \
            const int16x8_t ya = vreinterpretq_s16_u8(vqtbl2q_u8(t, ix)); \
            const int16x8_t yn = vreinterpretq_s16_u8(vqtbl2q_u8(t, vaddq_u8(ix, two))); \
            int16x8_t yv = vqaddq_s16(ya, vqrdmulhq_s16(vqsubq_s16(yn, ya), vld1q_s16(c->w[g]))); \
            yv = vqrdmulhq_s16(vqshlq_s16(vqsubq_s16(yv, blank), sy), my); \
            if (dr) { \
                const uint8x16_t cx = vld1q_u8(c->cidx[g]); \
                const int cb = c->cbase[g]; \
                const int16x8_t r = vreinterpretq_s16_u8(vqtbl1q_u8(vreinterpretq_u8_s16(vld1q_s16(dr + cb)), cx)); \
                const int16x8_t gg = vreinterpretq_s16_u8(vqtbl1q_u8(vreinterpretq_u8_s16(vld1q_s16(dg + cb)), cx)); \
                const int16x8_t b = vreinterpretq_s16_u8(vqtbl1q_u8(vreinterpretq_u8_s16(vld1q_s16(db + cb)), cx)); \
                o.val[0] = vqrshrun_n_s16(vqaddq_s16(yv, b), 6); \
                o.val[1] = vqrshrun_n_s16(vqaddq_s16(yv, gg), 6); \
                o.val[2] = vqrshrun_n_s16(vqaddq_s16(yv, r), 6); \
            } else { \
                o.val[0] = o.val[1] = o.val[2] = vqrshrun_n_s16(yv, 6); \
            } } while (0)
#ifdef CVBS_OUT_YUV
        /* two groups at a time, as a pair of pixels shares Cb/Cr (CVBS_PX_GROUPS is even) */
        for (int g = 0; g < CVBS_PX_GROUPS; g += 2) {
            uint8x8x4_t o0, o1;
            PX_GROUP(g, o0);
            PX_GROUP(g + 1, o1);
            yuv16(vcombine_u8(o0.val[0], o1.val[0]), vcombine_u8(o0.val[1], o1.val[1]), vcombine_u8(o0.val[2], o1.val[2]),
                  row.y + 8 * g, row.cb + 4 * g, row.cr + 4 * g);
        }
#else
        const uint8x8_t alpha = vdup_n_u8(255);
        for (int g = 0; g < CVBS_PX_GROUPS; g++) {
            uint8x8x4_t o;
            PX_GROUP(g, o);
            o.val[3] = alpha;
            vst4_u8((uint8_t *)(row + 8 * g), o);   /* B, G, R, A in memory = ARGB8888 little endian */
        }
#endif
#undef PX_GROUP
        return;
    }
#endif
#ifdef CVBS_OUT_YUV
    uint32_t r0 = 0, g0 = 0, b0 = 0;    /* the pixel before */
#endif
    for (int g = 0; g < CVBS_PX_GROUPS; g++) {
        for (int j = 0; j < 8; j++) {
            const int16_t *p = yb + c->base[g] + (c->idx[g][2 * j] >> 1);
            int32_t yv = qadd16(p[0], q15mul(qsub16(p[1], p[0]), c->w[g][j]));
            yv = q15mul(qshl16(qsub16(yv, c->blank), c->sy), c->my);
            uint32_t r8, g8, b8;
            if (dr) {
                const int ck = c->cbase[g] + (c->cidx[g][2 * j] >> 1);
                r8 = narrow_u8(qadd16(yv, dr[ck]));
                g8 = narrow_u8(qadd16(yv, dg[ck]));
                b8 = narrow_u8(qadd16(yv, db[ck]));
            } else {
                r8 = g8 = b8 = narrow_u8(yv);
            }
#ifdef CVBS_OUT_YUV
            const int x = 8 * g + j;
            if (x & 1) yuv_pair(r0, g0, b0, r8, g8, b8, row.y + x - 1, row.cb + x / 2, row.cr + x / 2);
            r0 = r8; g0 = g8; b0 = b8;
#else
            row[8 * g + j] = 0xff000000u | (r8 << 16) | (g8 << 8) | b8;
#endif
        }
    }
}

/* The graded pixels, the reference for the NEON kernel below (which gives the same bits) and the
 * whole path where there is none. Luma is interpolated as in pixels_line_neutral(), but blanking and
 * gain go through int32 with one saturation to int16 at the end (+-512 codes, beyond the tone curve's
 * headroom, where the neutral path can clip at 256); the gain my * 2^sy is applied as a rounding shift by 15 - sy, the same
 * rounding as one by 15 after the multiply. Then Y = 16 + 220 (Y' + lo) / 2^14 and Cb, Cr from the
 * pair's colour (grade_colour); R, G and B are never formed. */
static inline int32_t grade_luma_raw(const int16_t *p, int16_t w, const px_cfg_t *c)
{
    const int sh = 15 - c->sy;
    const int64_t d = (int64_t)(p[0] - c->blank) + ((qsub16(p[1], p[0]) * w + 0x4000) >> 15);
    return sat16((int32_t)((d * c->my + (1LL << (sh - 1))) >> sh));
}

static inline int32_t grade_luma(const int16_t *p, int16_t w, const px_cfg_t *c, const grade_t *gr)
{
    const int32_t y = grade_luma_raw(p, w, c);
    if (gr->tone == TONE_NONE) return y;
    return grade_tone(y, gr);
}

#ifdef CVBS_OUT_YUV
static void pixels_line_graded(const int16_t *yb, const px_cfg_t *c, const grade_colour_t *col, const grade_t *gr,
                               PX_OUT_T row)
{
    int32_t cb0 = 0, cr0 = 0;           /* the pixel before */
    for (int g = 0; g < CVBS_PX_GROUPS; g++) {
        for (int j = 0; j < 8; j++) {
            const int32_t y = grade_luma(yb + c->base[g] + (c->idx[g][2 * j] >> 1), c->w[g][j], c, gr);
            int32_t lo = 0, cb = 0, cr = 0;
            if (col) {
                const int ck = c->cbase[g] + (c->cidx[g][2 * j] >> 1);
                lo = col->lo[ck];
                cb = col->cb[ck];
                cr = col->cr[ck];
            }
            const int x = 8 * g + j;
            row.y[x] = (uint8_t)grade_clamp(16 + ((220 * sat16(y + lo) + 8192) >> 14), 16, 235);
            if (x & 1) {
                row.cb[x / 2] = (uint8_t)grade_clamp(128 + ((cb0 + cb + 16) >> 5), 16, 240);
                row.cr[x / 2] = (uint8_t)grade_clamp(128 + ((cr0 + cr + 16) >> 5), 16, 240);
            }
            cb0 = cb;
            cr0 = cr;
        }
    }
}

/* Film scalar reference: per-pixel chord gain, its pair's mean on chroma. */
static void pixels_line_graded_fx(const int16_t *yb, const px_cfg_t *c, const grade_colour_t *col, const grade_t *gr,
                                  const grade_film_tables_t *t, PX_OUT_T row)
{
    for (int x = 0; x < CVBS_OUT_W; x += 2) {
        int32_t raw[2], ck[2];
        for (int p = 0; p < 2; p++) {
            const int px = x + p, g = px >> 3, j = px & 7;
            const int16_t *pt = yb + c->base[g] + (c->idx[g][2 * j] >> 1);
            raw[p] = grade_luma_raw(pt, c->w[g][j], c);
            ck[p] = c->cbase[g] + (c->cidx[g][2 * j] >> 1);
        }
        int32_t yo[2], cb_o[2], cr_o[2], kp[2], kpair;
        for (int p = 0; p < 2; p++) {
            int32_t hi = 0, dl = 0, lo = 0, cb = 0, cr = 0;
            if (col) {
                hi = col->dhi[ck[p]]; dl = col->dlo[ck[p]];
                lo = col->lo[ck[p]]; cb = col->cb[ck[p]]; cr = col->cr[ck[p]];
            }
            int32_t chord = fx_chord_cubic_q15(raw[p], hi, dl, gr);
            chord = fx_taper_apply(chord, raw[p], gr, t);
            kp[p] = chord;
            int32_t lol, hil;
            fx_bounds(chord, hi, dl, raw[p], gr, &lol, &hil);
            const int32_t fY = grade_lum_table_q6(raw[p], t);
            const int32_t yc = grade_clamp(fY, lol, hil);
            yo[p] = sat16(yc + fx_qrd16(lo, chord));
            cb_o[p] = cb; cr_o[p] = cr;
        }
        kpair = (kp[0] + kp[1] + 1) >> 1;
        for (int p = 0; p < 2; p++) {
            row.y[x + p] = (uint8_t)grade_clamp(16 + ((220 * sat16(yo[p]) + 8192) >> 14), 16, 235);
        }
        if (col) {
            const int16_t cbs = (int16_t)(cb_o[0] + cb_o[1]);
            const int16_t crs = (int16_t)(cr_o[0] + cr_o[1]);
            const int32_t cbw = fx_qrd16(cbs, kpair);
            const int32_t crw = fx_qrd16(crs, kpair);
            row.cb[x / 2] = (uint8_t)grade_clamp(128 + ((cbw + 16) >> 5), 16, 240);
            row.cr[x / 2] = (uint8_t)grade_clamp(128 + ((crw + 16) >> 5), 16, 240);
        } else {
            row.cb[x / 2] = 128;
            row.cr[x / 2] = 128;
        }
    }
}
#else
/* ARGB (hosts' tests only): R, G and B from the gained offsets */
static void pixels_line_graded_argb(const int16_t *yb, const px_cfg_t *c, const int16_t *dr, const int16_t *dg,
                                    const int16_t *db, const grade_t *gr, PX_OUT_T row)
{
    for (int g = 0; g < CVBS_PX_GROUPS; g++) {
        for (int j = 0; j < 8; j++) {
            const int32_t y = grade_luma(yb + c->base[g] + (c->idx[g][2 * j] >> 1), c->w[g][j], c, gr);
            int32_t r = y, gg = y, b = y;
            if (dr) {
                const int ck = c->cbase[g] + (c->cidx[g][2 * j] >> 1);
                r += sat16((dr[ck] * gr->chroma + 4096) >> 13);
                gg += sat16((dg[ck] * gr->chroma + 4096) >> 13);
                b += sat16((db[ck] * gr->chroma + 4096) >> 13);
            }
            row[8 * g + j] = 0xff000000u | (narrow_u8(r) << 16) | (narrow_u8(gg) << 8) | narrow_u8(b);
        }
    }
}
#endif

#if CVBS_NEON && defined(CVBS_OUT_YUV)
/* x^p for 1 <= x < GRADE_ONE as grade_gamma(); other lanes give garbage, which the caller replaces */
/* The grade and the line's luma gain as vectors, made once per line: the kernel's per-pixel code
 * reading them through pointers had them reloaded at every group, as the byte stores may alias them */
typedef struct {
    int32_t tone;
    float32x4_t a0, a1, a2, a3, a4, k, c0, p;
    uint8x16x4_t oct;
    int16x8_t blank;
    int32x4_t my, sh;
} grade_vec_t;

/* x^p for 1 <= x < GRADE_ONE as grade_gamma(); other lanes give garbage, which the caller replaces */
static inline float32x4_t grade_gamma_v(float32x4_t x, const grade_vec_t *v)
{
    const uint32x4_t b = vreinterpretq_u32_f32(x);
    /* the octave's four bytes of the table, 4 (exponent - 127) + 0, 1, 2, 3, in one multiply-add */
    const uint8x16_t ix = vreinterpretq_u8_u32(vmlaq_n_u32(vdupq_n_u32(0x03020100u - 127u * 0x04040404u), vshrq_n_u32(b, 23), 0x04040404u));
    const float32x4_t scale = vreinterpretq_f32_u8(vqtbl4q_u8(v->oct, ix));
    const float32x4_t t = vsubq_f32(vreinterpretq_f32_u32(vorrq_u32(vandq_u32(b, vdupq_n_u32(0x7fffffu)), vdupq_n_u32(0x3f800000u))),
                                    vdupq_n_f32(1.0f));
    float32x4_t q = vfmaq_f32(v->a3, v->a4, t);
    q = vfmaq_f32(v->a2, q, t);
    q = vfmaq_f32(v->a1, q, t);
    q = vfmaq_f32(v->a0, q, t);
    return vmulq_f32(scale, q);
}

static inline int32x4_t grade_tone_v(int32x4_t y, const grade_vec_t *v)
{
    const float32x4_t one = vdupq_n_f32((float)GRADE_ONE), x = vcvtq_f32_s32(y);
    float32x4_t r = x;
    if (v->tone == TONE_GAMMA) {
        const float32x4_t above = vfmaq_f32(one, vsubq_f32(x, one), v->p);
        r = vbslq_f32(vcgeq_f32(x, one), above, vbslq_f32(vcgtq_f32(x, vdupq_n_f32(0.0f)), grade_gamma_v(x, v), x));
    }
    r = vminq_f32(vmaxq_f32(vfmaq_f32(v->c0, r, v->k), vdupq_n_f32(0.0f)), one);
    return vcvtnq_s32_f32(r);
}

/* Eight pixels' Q6 luma, as grade_luma() */
static inline int16x8_t grade_luma_v(const int16_t *yb, const px_cfg_t *c, int g, const grade_vec_t *v)
{
    const uint8_t *src = (const uint8_t *)(yb + c->base[g]);
    uint8x16x2_t t;
    t.val[0] = vld1q_u8(src);
    t.val[1] = vld1q_u8(src + 16);
    const uint8x16_t ix = vld1q_u8(c->idx[g]);
    const int16x8_t ya = vreinterpretq_s16_u8(vqtbl2q_u8(t, ix));
    const int16x8_t diff = vqsubq_s16(vreinterpretq_s16_u8(vqtbl2q_u8(t, vaddq_u8(ix, vdupq_n_u8(2)))), ya);
    const int16x8_t w = vld1q_s16(c->w[g]);
    int32x4_t lo = vaddq_s32(vsubl_s16(vget_low_s16(ya), vget_low_s16(v->blank)),
                             vrshrq_n_s32(vmull_s16(vget_low_s16(diff), vget_low_s16(w)), 15));
    int32x4_t hi = vaddq_s32(vsubl_high_s16(ya, v->blank), vrshrq_n_s32(vmull_high_s16(diff, w), 15));
    const int16x8_t y = vqmovn_high_s32(vqmovn_s32(vrshlq_s32(vmulq_s32(lo, v->my), v->sh)), vrshlq_s32(vmulq_s32(hi, v->my), v->sh));
    if (v->tone == TONE_NONE) return y;
    lo = grade_tone_v(vmovl_s16(vget_low_s16(y)), v);
    hi = grade_tone_v(vmovl_high_s16(y), v);
    return vqmovn_high_s32(vqmovn_s32(lo), hi);
}

static inline int16x8_t grade_gather_v(const int16_t *v, const px_cfg_t *c, int g)
{
    return vreinterpretq_s16_u8(vqtbl1q_u8(vreinterpretq_u8_s16(vld1q_s16(v + c->cbase[g])), vld1q_u8(c->cidx[g])));
}

static void pixels_line_graded_neon(const int16_t *yb, const px_cfg_t *c, const grade_colour_t *col, const grade_t *gr,
                                    PX_OUT_T row)
{
    const int16x8_t c16 = vdupq_n_s16(16), c128 = vdupq_n_s16(128), c235 = vdupq_n_s16(235), c240 = vdupq_n_s16(240);
    const grade_vec_t v = {
        .tone = gr->tone, .a0 = vdupq_n_f32(gr->a[0]), .a1 = vdupq_n_f32(gr->a[1]), .a2 = vdupq_n_f32(gr->a[2]),
        .a3 = vdupq_n_f32(gr->a[3]), .a4 = vdupq_n_f32(gr->a[4]), .k = vdupq_n_f32(gr->k), .c0 = vdupq_n_f32(gr->c0),
        .p = vdupq_n_f32(gr->p), .oct = vld1q_u8_x4((const uint8_t *)gr->oct), .blank = vdupq_n_s16(c->blank),
        .my = vdupq_n_s32(c->my), .sh = vdupq_n_s32(c->sy - 15),
    };
    for (int g = 0; g < CVBS_PX_GROUPS; g += 2) {
        int16x8_t y0 = grade_luma_v(yb, c, g, &v), y1 = grade_luma_v(yb, c, g + 1, &v);
        int16x8_t cb = vdupq_n_s16(0), cr = cb;
        if (col) {
            y0 = vqaddq_s16(y0, grade_gather_v(col->lo, c, g));
            y1 = vqaddq_s16(y1, grade_gather_v(col->lo, c, g + 1));
            cb = vrshrq_n_s16(vpaddq_s16(grade_gather_v(col->cb, c, g), grade_gather_v(col->cb, c, g + 1)), 5);
            cr = vrshrq_n_s16(vpaddq_s16(grade_gather_v(col->cr, c, g), grade_gather_v(col->cr, c, g + 1)), 5);
        }
        y0 = vminq_s16(vmaxq_s16(vaddq_s16(vqrdmulhq_n_s16(y0, 440), c16), c16), c235);   /* (220 y + 8192) >> 14 */
        y1 = vminq_s16(vmaxq_s16(vaddq_s16(vqrdmulhq_n_s16(y1, 440), c16), c16), c235);
        vst1q_u8(row.y + 8 * g, vcombine_u8(vqmovun_s16(y0), vqmovun_s16(y1)));
        vst1_u8(row.cb + 4 * g, vqmovun_s16(vminq_s16(vmaxq_s16(vaddq_s16(cb, c128), c16), c240)));
        vst1_u8(row.cr + 4 * g, vqmovun_s16(vminq_s16(vmaxq_s16(vaddq_s16(cr, c128), c16), c240)));
    }
}

/* Film NEON kernel helpers. */
static inline uint8x16_t grade_lut64_v(const uint8_t *tab, uint8x16_t idx)
{
    return vqtbl4q_u8(vld1q_u8_x4(tab), idx);
}

static inline void grade_lut_q6_v16(int16x8_t raw0, int16x8_t raw1, const grade_film_tables_t *t,
                                    int16x8_t *q0, int16x8_t *q1)
{
    const int16x8_t zero = vdupq_n_s16(0), maxv = vdupq_n_s16(GRADE_ONE);
    const int16x8_t a0 = vminq_s16(vmaxq_s16(raw0, zero), maxv);
    const int16x8_t a1 = vminq_s16(vmaxq_s16(raw1, zero), maxv);
    const uint8x16_t idx = vcombine_u8(vmovn_u16(vreinterpretq_u16_s16(vshrq_n_s16(a0, FILM_BIN_SHIFT))),
                                       vmovn_u16(vreinterpretq_u16_s16(vshrq_n_s16(a1, FILM_BIN_SHIFT))));
    const uint8x16_t frac = vcombine_u8(vmovn_u16(vreinterpretq_u16_s16(a0)), vmovn_u16(vreinterpretq_u16_s16(a1)));
    const uint8x16_t lo = grade_lut64_v(t->base_lo, idx), hi = grade_lut64_v(t->base_hi, idx);
    const uint8x16_t slope = grade_lut64_v(t->slope, idx);
    const uint16x8_t add0 = vrshrq_n_u16(vmull_u8(vget_low_u8(slope), vget_low_u8(frac)), 7);
    const uint16x8_t add1 = vrshrq_n_u16(vmull_high_u8(slope, frac), 7);
    const uint16x8_t base0 = vreinterpretq_u16_u8(vzip1q_u8(lo, hi));      /* lo | hi << 8, low eight lanes */
    const uint16x8_t base1 = vreinterpretq_u16_u8(vzip2q_u8(lo, hi));
    *q0 = vminq_s16(vmaxq_s16(vaddq_s16(vreinterpretq_s16_u16(base0), vreinterpretq_s16_u16(add0)), zero), maxv);
    *q1 = vminq_s16(vmaxq_s16(vaddq_s16(vreinterpretq_s16_u16(base1), vreinterpretq_s16_u16(add1)), zero), maxv);
}

static inline int16x8_t grade_luma_raw_v3(const int16_t *yb, const px_cfg_t *c, int g,
                                          int16x8_t blank, int32x4_t my, int32x4_t sh)
{
    const uint8_t *src = (const uint8_t *)(yb + c->base[g]);
    uint8x16x2_t t;
    t.val[0] = vld1q_u8(src);
    t.val[1] = vld1q_u8(src + 16);
    const uint8x16_t ix = vld1q_u8(c->idx[g]);
    const int16x8_t ya = vreinterpretq_s16_u8(vqtbl2q_u8(t, ix));
    const int16x8_t diff = vqsubq_s16(vreinterpretq_s16_u8(vqtbl2q_u8(t, vaddq_u8(ix, vdupq_n_u8(2)))), ya);
    const int16x8_t w = vld1q_s16(c->w[g]);
    int32x4_t lo = vaddq_s32(vsubl_s16(vget_low_s16(ya), vget_low_s16(blank)),
                             vrshrq_n_s32(vmull_s16(vget_low_s16(diff), vget_low_s16(w)), 15));
    int32x4_t hi = vaddq_s32(vsubl_high_s16(ya, blank), vrshrq_n_s32(vmull_high_s16(diff, w), 15));
    return vqmovn_high_s32(vqmovn_s32(vrshlq_s32(vmulq_s32(lo, my), sh)),
                           vrshlq_s32(vmulq_s32(hi, my), sh));
}

static inline int16x8_t fx_chord_cubic_v8(int16x8_t raw, int16x8_t dhi, int16x8_t dlo,
                                          int16x8_t a1, int16x8_t c2, int16x8_t c3,
                                          int16x8_t *span_out)
{
    const int16x8_t zero = vdupq_n_s16(0), g = vdupq_n_s16(GRADE_ONE);
    const int16x8_t rc = vminq_s16(vmaxq_s16(raw, zero), g);
    const int16x8_t m = vminq_s16(vmaxq_s16(vqaddq_s16(rc, dhi), zero), g);
    const int16x8_t l = vminq_s16(vmaxq_s16(vqaddq_s16(rc, dlo), zero), g);
    *span_out = vsubq_s16(m, l);
    const int16x8_t S = vaddq_s16(m, l);
    const int16x8_t E = vqaddq_s16(vqaddq_s16(vqrdmulhq_s16(m, m), vqrdmulhq_s16(m, l)), vqrdmulhq_s16(l, l));
    int16x8_t q12 = vaddq_s16(vaddq_s16(a1, vqrdmulhq_s16(c2, S)), vqrdmulhq_s16(c3, E));
    q12 = vminq_s16(vmaxq_s16(q12, zero), vdupq_n_s16(4096));
    return vqshlq_n_s16(q12, 3);
}

static inline void fx_taper_v16(int16x8_t chord0, int16x8_t chord1, int16x8_t raw0, int16x8_t raw1,
                                int16x8_t mulv, const uint8_t *taper_tab, int16x8_t *o0, int16x8_t *o1)
{
    const int32x4_t zero = vdupq_n_s32(0), mx = vdupq_n_s32(FILM_BINS - 1);
    int32x4_t a0 = vminq_s32(vmaxq_s32(vshrq_n_s32(vmull_s16(vget_low_s16(raw0), vget_low_s16(mulv)), 8), zero), mx);
    int32x4_t a1 = vminq_s32(vmaxq_s32(vshrq_n_s32(vmull_high_s16(raw0, mulv), 8), zero), mx);
    int32x4_t b0 = vminq_s32(vmaxq_s32(vshrq_n_s32(vmull_s16(vget_low_s16(raw1), vget_low_s16(mulv)), 8), zero), mx);
    int32x4_t b1 = vminq_s32(vmaxq_s32(vshrq_n_s32(vmull_high_s16(raw1, mulv), 8), zero), mx);
    const uint8x8_t i0 = vqmovun_s16(vqmovn_high_s32(vqmovn_s32(a0), a1));
    const uint8x8_t i1 = vqmovun_s16(vqmovn_high_s32(vqmovn_s32(b0), b1));
    const uint8x16_t b16 = grade_lut64_v(taper_tab, vcombine_u8(i0, i1));
    const int16x8_t bq0 = vreinterpretq_s16_u16(vmovl_u8(vget_low_u8(b16)));
    const int16x8_t bq1 = vreinterpretq_s16_u16(vmovl_high_u8(b16));
    const int16x8_t t0 = vaddq_s16(vshlq_n_s16(bq0, 7), vshrq_n_s16(bq0, 1));
    const int16x8_t t1 = vaddq_s16(vshlq_n_s16(bq1, 7), vshrq_n_s16(bq1, 1));
    *o0 = vqrdmulhq_s16(chord0, t0);
    *o1 = vqrdmulhq_s16(chord1, t1);
}

static inline void fx_bounds_v8(int16x8_t chord, int16x8_t dhi, int16x8_t dlo, int16x8_t span,
                                int16x8_t fb, int16x8_t fwb, int16x8_t *lolim, int16x8_t *hilim)
{
    int32x4_t pl = vrshrq_n_s32(vmull_s16(vget_low_s16(chord), vget_low_s16(dhi)), 15);
    int32x4_t ph = vrshrq_n_s32(vmull_high_s16(chord, dhi), 15);
    const int16x8_t offhi = vqmovn_high_s32(vqmovn_s32(pl), ph);
    pl = vrshrq_n_s32(vmull_s16(vget_low_s16(chord), vget_low_s16(dlo)), 15);
    ph = vrshrq_n_s32(vmull_high_s16(chord, dlo), 15);
    const int16x8_t offlo = vqmovn_high_s32(vqmovn_s32(pl), ph);
    const int16x8_t zero = vdupq_n_s16(0), g = vdupq_n_s16(GRADE_ONE), gate = vdupq_n_s16(13056);
    int16x8_t upper = vminq_s16(vmaxq_s16(vqsubq_s16(fwb, offhi), zero), g);   /* offhi reaches +-32766 at 200 % saturation */
    int16x8_t lower = vminq_s16(vmaxq_s16(vqsubq_s16(fb, offlo), zero), g);
    lower = vbslq_s16(vcgtq_s16(span, gate), lower, zero);
    *lolim = vminq_s16(lower, upper);
    *hilim = vmaxq_s16(lower, upper);
}

static void pixels_line_graded_neon_fx_pix(const int16_t *yb, const px_cfg_t *c, const grade_colour_t *col,
                                           const grade_t *gr, const grade_film_tables_t *t, PX_OUT_T row)
{
    const int16x8_t c16 = vdupq_n_s16(16), c128 = vdupq_n_s16(128), c235 = vdupq_n_s16(235), c240 = vdupq_n_s16(240);
    const int16x8_t blank = vdupq_n_s16(c->blank), z = vdupq_n_s16(0);
    const int32x4_t my = vdupq_n_s32(c->my), sh = vdupq_n_s32(c->sy - 15);
    const int16x8_t fb = vdupq_n_s16((int16_t)gr->f_fbq6), fwb = vdupq_n_s16((int16_t)gr->f_fwbq6);
    const int16x8_t mulv = vdupq_n_s16((int16_t)gr->f_taper_mul);
    const int16x8_t a1 = vdupq_n_s16((int16_t)gr->f_fx_a1);
    const int16x8_t c2 = vdupq_n_s16((int16_t)gr->f_fx_c2);
    const int16x8_t c3 = vdupq_n_s16((int16_t)gr->f_fx_c3);
    for (int g = 0; g < CVBS_PX_GROUPS; g += 2) {
        const int16x8_t raw0 = grade_luma_raw_v3(yb, c, g, blank, my, sh);
        const int16x8_t raw1 = grade_luma_raw_v3(yb, c, g + 1, blank, my, sh);
        int16x8_t fY0, fY1;
        grade_lut_q6_v16(raw0, raw1, t, &fY0, &fY1);
        int16x8_t lo0 = z, lo1 = z, cb0 = z, cb1 = z, cr0 = z, cr1 = z, hi0 = z, hi1 = z, dl0 = z, dl1 = z;
        if (col) {
            lo0 = grade_gather_v(col->lo, c, g); lo1 = grade_gather_v(col->lo, c, g + 1);
            cb0 = grade_gather_v(col->cb, c, g); cb1 = grade_gather_v(col->cb, c, g + 1);
            cr0 = grade_gather_v(col->cr, c, g); cr1 = grade_gather_v(col->cr, c, g + 1);
            hi0 = grade_gather_v(col->dhi, c, g); hi1 = grade_gather_v(col->dhi, c, g + 1);
            dl0 = grade_gather_v(col->dlo, c, g); dl1 = grade_gather_v(col->dlo, c, g + 1);
        }
        int16x8_t sp0, sp1;
        int16x8_t chord0 = fx_chord_cubic_v8(raw0, hi0, dl0, a1, c2, c3, &sp0);
        int16x8_t chord1 = fx_chord_cubic_v8(raw1, hi1, dl1, a1, c2, c3, &sp1);
        int16x8_t chord0t, chord1t;
        fx_taper_v16(chord0, chord1, raw0, raw1, mulv, t->taper, &chord0t, &chord1t);
        chord0 = chord0t; chord1 = chord1t;
        int16x8_t lol0, hil0, lol1, hil1;
        fx_bounds_v8(chord0, hi0, dl0, sp0, fb, fwb, &lol0, &hil0);
        fx_bounds_v8(chord1, hi1, dl1, sp1, fb, fwb, &lol1, &hil1);
        int16x8_t y0 = vminq_s16(vmaxq_s16(fY0, lol0), hil0);
        int16x8_t y1 = vminq_s16(vmaxq_s16(fY1, lol1), hil1);
        y0 = vqaddq_s16(y0, vqrdmulhq_s16(lo0, chord0));
        y1 = vqaddq_s16(y1, vqrdmulhq_s16(lo1, chord1));
        const uint16x8_t ksum = vpaddq_u16(vreinterpretq_u16_s16(chord0), vreinterpretq_u16_s16(chord1));
        const int16x8_t kavg = vreinterpretq_s16_u16(vrshrq_n_u16(ksum, 1));
        const int16x8_t cbs = vpaddq_s16(cb0, cb1), crs = vpaddq_s16(cr0, cr1);
        int16x8_t cb = vrshrq_n_s16(vqrdmulhq_s16(cbs, kavg), 5);
        int16x8_t cr = vrshrq_n_s16(vqrdmulhq_s16(crs, kavg), 5);
        y0 = vminq_s16(vmaxq_s16(vaddq_s16(vqrdmulhq_n_s16(y0, 440), c16), c16), c235);
        y1 = vminq_s16(vmaxq_s16(vaddq_s16(vqrdmulhq_n_s16(y1, 440), c16), c16), c235);
        vst1q_u8(row.y + 8 * g, vcombine_u8(vqmovun_s16(y0), vqmovun_s16(y1)));
        vst1_u8(row.cb + 4 * g, vqmovun_s16(vminq_s16(vmaxq_s16(vaddq_s16(cb, c128), c16), c240)));
        vst1_u8(row.cr + 4 * g, vqmovun_s16(vminq_s16(vmaxq_s16(vaddq_s16(cr, c128), c16), c240)));
    }
}
#endif

/* One output line under one grade. Neutral settings, and saturation 0 without a tone change (as a
 * grey line), take pixels_line_neutral() unchanged. */
static void pixels_line(const int16_t *yb, const px_cfg_t *c, const int16_t *dr, const int16_t *dg,
                        const int16_t *db, PX_OUT_T row)
{
    grade_t gr;
    grade_read(&gr);
    if (!gr.chroma) dr = NULL;
    if (gr.tone == TONE_NONE && (!dr || gr.chroma == GRADE_UNIT)) {
        pixels_line_neutral(yb, c, dr, dg, db, row);
        return;
    }
#ifdef CVBS_OUT_YUV
    grade_colour_t col;
    if (dr) grade_colour(c, dr, dg, db, &gr, &col);
    if (gr.f_fixed) {
#if CVBS_NEON
        if (c->simd) {
            pixels_line_graded_neon_fx_pix(yb, c, dr ? &col : NULL, &gr, &gr.film_tab, row);
            return;
        }
#endif
        pixels_line_graded_fx(yb, c, dr ? &col : NULL, &gr, &gr.film_tab, row);
        return;
    }
#if CVBS_NEON
    if (c->simd) {
        pixels_line_graded_neon(yb, c, dr ? &col : NULL, &gr, row);
        return;
    }
#endif
    pixels_line_graded(yb, c, dr ? &col : NULL, &gr, row);
#else
    pixels_line_graded_argb(yb, c, dr, dg, db, &gr, row);
#endif
}

/* ====================================================================================
 * Tables
 * ==================================================================================== */

/* Build everything in the line decoder that depends only on the sample rate and the
 * video standard: the line geometry never changes from line to line. */
static void line_tables_init(fm_cvbs_demod_t *d)
{
    const double fs = (double)d->sample_rate_hz;
    const double us = fs * 1e-6;   /* samples per microsecond */

    /* All windows are measured from the true H-sync edge; a line's sample 0 is the
     * slicer's edge, CVBS_SYNC_DELAY_US later. */
    const double off = -CVBS_SYNC_DELAY_US * us;
    d->st_s0 = (int)(0.8 * us + off + 0.5);
    d->st_s1 = (int)(3.9 * us + off + 0.5);
    d->bp_s0 = (int)(5.0 * us + off + 0.5);
    d->bp_s1 = (int)(8.8 * us + off + 0.5);
    if (d->st_s0 < 0) d->st_s0 = 0;
    d->chroma_ok = (d->sample_rate_hz >= 10000000u);
    d->c_dec = (d->sample_rate_hz < 22000000u) ? 4 : 8;
    const int dec = d->c_dec, nt = 2 * dec;
    const double fir_a = (d->sample_rate_hz >= 12000000u) ? CVBS_FIR_A_HI : CVBS_FIR_A_LO;
    const double fir_b = 1.0 - 2.0 * fir_a;

    /* After the line comb: what the discriminator, the receive filter and the pixel interpolation take
     * from the detail (3 dB at 3 MHz, 5 at 4) is put back, so that the whole is flat to 4 MHz, and
     * it falls off above, where there is only noise. Taps minus a unit impulse, for 15.36 MSPS. */
#ifndef CVBS_EQ
#define CVBS_EQ { 0.0394, 0.1411, -0.2361, 0.0754 }
#endif
    {
        static const double eq[CVBS_COMB_K + 1] = CVBS_EQ;
        int32_t side = 0;
        for (int i = 1; i <= CVBS_COMB_K; i++) {
            d->comb_fir[i] = q15_d(2.0 * eq[i]);
            side += d->comb_fir[i];
        }
        d->comb_fir[0] = (int16_t)sat16(-side);         /* unity gain at DC */
        memcpy(d->comb_eq, d->comb_fir, sizeof d->comb_eq);
        d->wk = 0;
    }

    for (int si = 0; si < 2; si++) {
        const double fsc = si ? 4433618.75 : 3579545.45;
        const double w = 6.28318530717958647692 * fsc / fs;
        double sw, cw;
        sincos_d(w, &sw, &cw);

        /* Active picture, measured from the H-sync falling edge */
        const double act_t0  = si ? 10.5 : 9.6;
        const double act_dur = si ? 52.0 : 52.4;
        const double step = act_dur * us / (double)CVBS_OUT_W;
        const double c0 = (act_t0 - CVBS_SYNC_DELAY_US) * us + 0.5 * step;   /* centre of pixel 0 */
        const int c0i = (int)c0;
        d->geo_i0[si] = c0i;
        d->geo_f0[si] = (float)(c0 - (double)c0i);

        /* Burst correlation window, slightly inside the nominal burst */
        const int b0 = (int)((si ? 5.75 : 5.45) * us + off + 0.5);
        int bn = (int)((si ? 7.70 : 7.65) * us + off + 0.5) - b0;
        if (bn > CVBS_BURST_MAX) bn = CVBS_BURST_MAX;
        d->burst_s0[si] = b0;
        d->burst_n[si]  = bn;

        /* Subcarrier LO e^{j w n} by phasor recurrence in double precision */
        double x = 1.0, y = 0.0;
        double c0c = 1.0, c0s = 0.0;     /* e^{j w c0i} */
        double dcx = 1.0, dcy = 0.0;     /* e^{j w dec} */
        double sum_c = 0.0, sum_s = 0.0;
        for (int n = 0; n < CVBS_LINE_MAX; n++) {
            d->lo_cos[si][n] = (float)x;
            d->lo_sin[si][n] = (float)y;
            d->comb_lo[si][0][n] = q15_d(x * 0.9999);
            d->comb_lo[si][1][n] = q15_d(y * 0.9999);
            if (n == c0i) { c0c = x; c0s = y; }
            if (n == dec) { dcx = x; dcy = y; }
            if (n >= b0 && n < b0 + bn) {
                const int16_t qc = (int16_t)rnd_d(x * 16384.0), qs = (int16_t)rnd_d(y * 16384.0);
                d->burst_c[si][n - b0] = qc;
                d->burst_s[si][n - b0] = qs;
                sum_c += (double)qc;
                sum_s += (double)qs;
            }
            const double nx = x * cw - y * sw;
            const double ny = x * sw + y * cw;
            x = nx;
            y = ny;
        }
        d->burst_sum_c[si] = (float)(sum_c / 16384.0);
        d->burst_sum_s[si] = (float)(sum_s / 16384.0);

        /* ---- Luma FIR = video low-pass [a b a] convolved with the subcarrier comb
         * x[n]/2 + (x[n-h] + x[n+h])/4, h = half a subcarrier cycle (fractional: each side
         * tap is a linear blend of samples k and k+1). The comb puts a notch exactly at
         * f_sc. Negligible outer taps are dropped and the remaining ones corrected so that
         * the DC gain stays 1 and the notch stays at f_sc. */
        double h = 0.5 * fs / fsc;
        int k = (int)h;
        double f = h - (double)k;
        if (k < 1) { k = 1; f = 0.0; }
        int fir_ok = (k + 2 <= CVBS_FIR_K_MAX);
        int K = 1;
        if (fir_ok) {
            double cb[CVBS_FIR_K_MAX + 3], t[CVBS_FIR_K_MAX + 1];
            for (int m = 0; m < CVBS_FIR_K_MAX + 3; m++) cb[m] = 0.0;
            cb[0] = 0.5;
            cb[k]     += 0.25 * (1.0 - f);
            cb[k + 1] += 0.25 * f;
            K = k + 2;
            for (int m = 0; m <= K; m++) {
                t[m] = fir_b * cb[m] + fir_a * (cb[m > 0 ? m - 1 : 1] + cb[m + 1]);
            }
            while (K > 1 && t[K] < 0.01 && t[K] > -0.01) K--;
            /* least-squares correction h[m] = t[m] + l1 + l2 cos(m w) under the two constraints */
            double s1 = 0.0, sc = 0.0, scc = 0.0, e1 = 1.0, e2 = 0.0;
            double cm = 1.0, sm = 0.0, cosm[CVBS_FIR_K_MAX + 1];
            for (int m = 0; m <= K; m++) {
                const double g = m ? 2.0 : 1.0;
                cosm[m] = cm;
                s1 += g;  sc += g * cm;  scc += g * cm * cm;
                e1 -= g * t[m];
                e2 -= g * t[m] * cm;
                const double ncm = cm * cw - sm * sw;
                sm = cm * sw + sm * cw;
                cm = ncm;
            }
            const double det = s1 * scc - sc * sc;
            if (det > 1e-9 || det < -1e-9) {
                const double l1 = (e1 * scc - e2 * sc) / det;
                const double l2 = (e2 * s1 - e1 * sc) / det;
                for (int m = 0; m <= K; m++) t[m] += l1 + l2 * cosm[m];
            }
            int32_t side = 0;
            for (int m = 1; m <= K; m++) {
                d->fir_c[si][m] = q15_d(2.0 * t[m]);
                side += d->fir_c[si][m];
            }
            d->fir_c[si][0] = (int16_t)sat16(32768 - side);   /* exact unity DC gain */
        }
        d->fir_k[si] = K;

        /* ---- Output resampling tables ---- */
        int imax = 0, simd = 1;
        for (int ph = 0; ph < CVBS_PX_PHASES; ph++) {
            int base = 0;
            for (int px = 0; px < CVBS_OUT_W; px++) {
                const double pos = (double)ph / (double)CVBS_PX_PHASES + (double)px * step;
                const int i = (int)pos;
                int32_t wq = rnd_d((pos - (double)i) * 32768.0);
                if (wq > 32767) wq = 32767;
                const int g = px >> 3, j = px & 7;
                if (j == 0) {
                    base = i;
                    d->px_base[si][ph][g] = (uint16_t)i;
                }
                int o = i - base;
                if (o > 14) simd = 0;       /* right sample must stay inside 32 bytes */
                if (o > 126) o = 126;
                d->px_idx[si][ph][g][2 * j]     = (uint8_t)(2 * o);
                d->px_idx[si][ph][g][2 * j + 1] = (uint8_t)(2 * o + 1);
                d->px_w[si][ph][g][j] = (int16_t)wq;
                if (i > imax) imax = i;
            }
        }
        d->yb_n[si] = (imax + 2 + 7) & ~7;

        /* Nearest chroma sample: chroma window k is centred dec*k - 0.5 samples after pixel 0's sample */
        int kmax = 0;
        {
            int base = 0;
            for (int px = 0; px < CVBS_OUT_W; px++) {
                const double pos = 0.5 + (double)px * step;
                const int kk = (int)((pos + 0.5) / (double)dec + 0.5);
                const int g = px >> 3, j = px & 7;
                if (j == 0) {
                    base = kk;
                    d->pc_base[si][g] = (uint16_t)kk;
                }
                int o = kk - base;
                if (o > 7) { simd = 0; o = 7; }
                d->pc_idx[si][g][2 * j]     = (uint8_t)(2 * o);
                d->pc_idx[si][g][2 * j + 1] = (uint8_t)(2 * o + 1);
                if (kk > kmax) kmax = kk;
            }
        }
        d->px_simd[si] = simd;
        int cn = (kmax + 1 + 7) & ~7;
        if (cn + 8 > CVBS_CHROMA_MAX) cn = 0;   /* no color at this rate */
        d->c_n[si] = cn;

        /* ---- Chroma band-pass window: two cascaded one-cycle boxcars (a triangle one
         * cycle either side), sampled at the 2*dec tap positions and corrected by least
         * squares so that it rejects DC (luma) and 2 f_sc (the conjugate image) exactly. */
        {
            double hw[2 * CVBS_CTAPS_MAX], c1[2 * CVBS_CTAPS_MAX], s1[2 * CVBS_CTAPS_MAX], c2[2 * CVBS_CTAPS_MAX];
            const double L = fs / fsc;
            double a11 = 0.0, a12 = 0.0, a22 = 0.0, r1 = 0.0, r2 = 0.0;
            for (int j = 0; j < nt; j++) {
                const double tau = (double)j - 0.5 * (double)(nt - 1);
                double tri = 1.0 - (tau < 0.0 ? -tau : tau) / L;
                if (tri < 0.0) tri = 0.0;
                hw[j] = tri;
                sincos_d(w * tau, &s1[j], &c1[j]);
                c2[j] = 2.0 * c1[j] * c1[j] - 1.0;
                a11 += c1[j] * c1[j];  a12 += c1[j] * c2[j];  a22 += c2[j] * c2[j];
                r1 -= tri * c1[j];
                r2 -= tri * c2[j];
            }
            const double det = a11 * a22 - a12 * a12;
            double l1 = 0.0, l2 = 0.0;
            if (det > 1e-9 || det < -1e-9) {
                l1 = (r1 * a22 - r2 * a12) / det;
                l2 = (r2 * a11 - r1 * a12) / det;
            }
            double sum = 0.0;
            for (int j = 0; j < nt; j++) {
                hw[j] += l1 * c1[j] + l2 * c2[j];
                sum += hw[j];
            }
            if (sum < 1e-6) sum = 1.0;
            for (int m = 0; m < dec; m++) {
                d->c_hc[si][m] = q15_d(2.0 * hw[m] / sum * c1[m]);
                d->c_hs[si][m] = q15_d(2.0 * hw[m] / sum * s1[m]);
            }
        }

        /* LO at the window centres: sample c0i + dec*k - 0.5 of the line */
        {
            double sh, ch;
            sincos_d(0.5 * w, &sh, &ch);
            double px = c0c * ch + c0s * sh;
            double py = c0s * ch - c0c * sh;
            for (int kk = 0; kk < CVBS_CHROMA_MAX; kk++) {
                d->c_lo_c[si][kk] = q15_d(px);
                d->c_lo_s[si][kk] = q15_d(py);
                const double nx = px * dcx - py * dcy;
                py = px * dcy + py * dcx;
                px = nx;
            }
        }

        /* Samples a line must provide: pixel 0's sample may sit up to 2 further (sub-sample
         * line start), then the luma FIR reach or the chroma windows, whichever is longer */
        int reach = d->yb_n[si] + (si ? K : 16);        /* 16: the line comb */
        if (cn > 0 && dec * cn > reach) reach = dec * cn;
        d->line_need[si] = c0i + 2 + reach + 1;
        if (!fir_ok || bn <= 0 || c0i < K + 1 || c0i < dec || d->line_need[si] > CVBS_LINE_MAX ||
            d->yb_n[si] + 16 > CVBS_LINE_MAX) {
            d->line_need[si] = 0;   /* geometry does not fit: decoder disabled for this standard */
        }
    }
}

static void update_fly(fm_cvbs_demod_t *d);

void fm_cvbs_init(fm_cvbs_demod_t *d, uint32_t sample_rate_hz, int enable_color)
{
    uint8_t *p = (uint8_t *)d;
    for (uint32_t i = 0; i < sizeof(*d); i++) p[i] = 0;

    if (sample_rate_hz == 0) sample_rate_hz = 15360000u;
    d->sample_rate_hz = sample_rate_hz;
    d->enable_color   = enable_color;
    d->despike        = CVBS_CLICK_SPIKES;
    d->force_std      = CVBS_STD_AUTO;
    d->detected_std   = CVBS_STD_NTSC;
    d->out_h          = 240;

    /* Nominal NTSC line period = 63.5555 us */
    d->nom_line_samples = (float)sample_rate_hz / 15734.2657f;
    d->p_est = d->nom_line_samples;
    d->flywheel = d->fly_mode = 1;

    d->sync_level  = -1.0f;
    d->white_level =  1.0f;
    d->lo_rot_c    =  1.0f;
#ifdef CVBS_OUT_YUV
    memset(d->out_y, 16, sizeof d->out_y);      /* black, as an ARGB picture of zeros */
    memset(d->out_c, 128, sizeof d->out_c);
#endif

    line_tables_init(d);

    /* Sync path runs at ~3.84 MSPS: decimate by a power of two */
    d->dec = (sample_rate_hz < 5500000u) ? 1 : (sample_rate_hz < 11000000u) ? 2
           : (sample_rate_hz < 22000000u) ? 4 : 8;
    d->dec_log2 = (d->dec == 8) ? 3 : (d->dec == 4) ? 2 : (d->dec == 2) ? 1 : 0;
    const float fs_d = (float)sample_rate_hz / (float)d->dec;
    d->min_hsync_d = (int)(fs_d * 2.0e-6f);    /* >= 2.0 us  -> valid H-sync */
    d->vsync_d     = (int)(fs_d * 13.5e-6f);   /* >= 13.5 us -> broad V-sync pulse */
    if (d->min_hsync_d < 1) d->min_hsync_d = 1;

    /* Envelope levels: Q13 with 8 fractional bits */
    d->su_per_rad  = Q13_F * 256.0f;
    d->sy_sync     = (int32_t)(-1.0f * d->su_per_rad);
    d->sy_white    = (int32_t)( 1.0f * d->su_per_rad);
    d->sy_clamp    = (int32_t)(0.35f * d->su_per_rad);
    d->sy_min_span = (int32_t)(0.08f * d->su_per_rad);

    /* Level tracker rates, per input sample: attack 0.115 (sync tip) / 0.059 (white),
     * release 0.00012 / 0.00008. Attack runs per decimated sample, release per group. */
    {
        float ks = 1.0f, kw = 1.0f;
        for (int i = 0; i < d->dec; i++) { ks *= 1.0f - 0.115f; kw *= 1.0f - 0.059f; }
        d->sy_att_s = (int32_t)((1.0f - ks) * 65536.0f + 0.5f);
        d->sy_att_w = (int32_t)((1.0f - kw) * 65536.0f + 0.5f);
        d->sy_rel_s = (int32_t)(0.00012f * (float)d->dec * 1048576.0f + 0.5f);   /* Q20 */
        d->sy_rel_w = (int32_t)(0.00008f * (float)d->dec * 1048576.0f + 0.5f);
    }
    update_fly(d);
}

/* Called once per completed line, with the number of samples between this line's start and
 * the next one (or -1 if unknown). Advances the free-running subcarrier LO to the start of
 * the next line, so burst phases of different lines can be compared directly. */
static void advance_line(fm_cvbs_demod_t *d, int n_samples)
{
    const int si = (d->detected_std == CVBS_STD_PAL);
    d->line_ctr++;
    if (n_samples > 0 && n_samples < CVBS_LINE_MAX) {
        /* Q *= e^{-j w n} */
        const float c = d->lo_cos[si][n_samples], s = d->lo_sin[si][n_samples];
        float qc = d->lo_rot_c * c + d->lo_rot_s * s;
        float qs = d->lo_rot_s * c - d->lo_rot_c * s;
        float g = 1.5f - 0.5f * (qc * qc + qs * qs);   /* keep |Q| = 1 */
        d->lo_rot_c = qc * g;
        d->lo_rot_s = qs * g;
    } else {
        d->lo_rot_c = 1.0f;
        d->lo_rot_s = 0.0f;
        d->burst_prev_valid = 0;
        d->kb_amp = 0.0f;
    }
}

/* ====================================================================================
 * Line comb. Between two lines (NTSC: neighbours, PAL: every second one, which also has the same V
 * switch) the subcarrier turns by half a cycle, so with the burst's phase
 * taken out, chroma is alike in both while luma detail around f_sc changes sign: their mean is
 * the chroma alone, and the line minus that chroma keeps the detail the notch filter removes.
 * The chroma low-pass is two running means of 4 (taps 1 2 3 4 3 2 1), which nearly cancels luma's
 * low frequencies (they sit at -f_sc here). x[-16 .. n+16) is read, (e_c, e_s) is the subcarrier's
 * phase at sample 0 of the line and i0 the index of x[0] in it.
 * ==================================================================================== */
#define COMB_LEAD 16
static void comb_luma(fm_cvbs_demod_t *d, int si, const int16_t *x, int i0, int n, int16_t blank, float e_c, float e_s, int16_t *y)
{
    int16_t t[CVBS_LINE_MAX + 2 * COMB_LEAD];           /* t[i] belongs to x[i - COMB_LEAD - 3] */
    const int16_t *c0 = d->comb_lo[si][0] + i0 - COMB_LEAD, *s0 = d->comb_lo[si][1] + i0 - COMB_LEAD, *xp = x - COMB_LEAD;
    const int16_t ec = (int16_t)(e_c * 32700.0f), es = (int16_t)(e_s * 32700.0f);
    const uint32_t from = d->line_ctr - (si ? 2u : 1u);
    const int k0 = (int)(from & 1u), k1 = (int)(d->line_ctr & 1u);
    const int16_t *pr = d->comb_prev[k0][0], *pi_ = d->comb_prev[k0][1];
    int16_t *nr = d->comb_prev[k1][0], *ni = d->comb_prev[k1][1];
    const int have = d->comb_valid[k0] && d->comb_line[k0] == from;
    const int end = n + 24;
#if CVBS_NEON
    /* Two steps a turn, the second with the first one's outputs as its state: no register moves, and an in-order
     * core gets two independent chains of the running means to overlap. Separate loops with and without the
     * line before. */
    const int16x8_t vb = vdupq_n_s16(blank), zero = vdupq_n_s16(0);
    int16x8_t pc = zero, ps = zero, px = zero, r0 = zero, r1 = zero, r2 = zero, r3 = zero, q0 = zero, q1 = zero, q2 = zero, q3 = zero;
    int16x8_t pc_, ps_, px_, r0_, r1_, r2_, r3_, q0_, q1_, q2_, q3_;
#define MEAN4X2(z, a0, a1, a2, a3, b0, b1, b2, b3, out) do { \
            b0 = (z); b1 = vhaddq_s16(vextq_s16(a0, b0, 7), b0); \
            b2 = vrhaddq_s16(vextq_s16(a1, b1, 6), b1); b3 = vhaddq_s16(vextq_s16(a2, b2, 7), b2); \
            out = vrhaddq_s16(vextq_s16(a3, b3, 6), b3); } while (0)
#define COMB_STEP(i, HAVE, pc, ps, px, r0, r1, r2, r3, q0, q1, q2, q3, nc, ns, nx, s0_, s1_, s2_, s3_, t0_, t1_, t2_, t3_) do { \
            const int16x8_t c = vld1q_s16(c0 + (i)), s = vld1q_s16(s0 + (i)); \
            nx = vld1q_s16(xp + (i)); \
            const int16x8_t v = vqsubq_s16(nx, vb); \
            nc = vqsubq_s16(vqrdmulhq_n_s16(c, ec), vqrdmulhq_n_s16(s, es)); \
            ns = vqaddq_s16(vqrdmulhq_n_s16(c, es), vqrdmulhq_n_s16(s, ec)); \
            int16x8_t u, w; \
            MEAN4X2(vqrdmulhq_s16(v, nc), r0, r1, r2, r3, s0_, s1_, s2_, s3_, u); \
            MEAN4X2(vqrdmulhq_s16(v, ns), q0, q1, q2, q3, t0_, t1_, t2_, t3_, w); \
            const int16x8_t mu = HAVE ? vhaddq_s16(u, vld1q_s16(pr + (i))) : u, mw = HAVE ? vhaddq_s16(w, vld1q_s16(pi_ + (i))) : w; \
            vst1q_s16(nr + (i), u); \
            vst1q_s16(ni + (i), w); \
            const int16x8_t m = vqaddq_s16(vqrdmulhq_s16(mu, vextq_s16(pc, nc, 5)), vqrdmulhq_s16(mw, vextq_s16(ps, ns, 5))); \
            vst1q_s16(t + (i), vqsubq_s16(vextq_s16(px, nx, 5), vqaddq_s16(m, m))); } while (0)
#define COMB_LOOP(HAVE) do { \
        int i = 0; \
        for (; i + 16 <= end; i += 16) { \
            COMB_STEP(i, HAVE, pc, ps, px, r0, r1, r2, r3, q0, q1, q2, q3, pc_, ps_, px_, r0_, r1_, r2_, r3_, q0_, q1_, q2_, q3_); \
            COMB_STEP(i + 8, HAVE, pc_, ps_, px_, r0_, r1_, r2_, r3_, q0_, q1_, q2_, q3_, pc, ps, px, r0, r1, r2, r3, q0, q1, q2, q3); \
        } \
        if (i < end) COMB_STEP(i, HAVE, pc, ps, px, r0, r1, r2, r3, q0, q1, q2, q3, pc_, ps_, px_, r0_, r1_, r2_, r3_, q0_, q1_, q2_, q3_); \
    } while (0)
    if (have) COMB_LOOP(1);
    else COMB_LOOP(0);
#undef COMB_LOOP
#undef COMB_STEP
#undef MEAN4X2
#else
    enum { Z = 6 };                                     /* zeros before the first sample */
    int16_t lc[CVBS_LINE_MAX + 64] = { 0 }, ls[CVBS_LINE_MAX + 64] = { 0 }, z[2][5][CVBS_LINE_MAX + 64];
    for (int k = 0; k < 2; k++) for (int m = 0; m < 5; m++) for (int i = 0; i < Z; i++) z[k][m][i] = 0;
    for (int i = 0; i < end; i++) {
        const int j = i + Z;
        const int32_t v = qsub16(xp[i], blank);
        lc[j] = (int16_t)qsub16(q15mul(c0[i], ec), q15mul(s0[i], es));
        ls[j] = (int16_t)qadd16(q15mul(c0[i], es), q15mul(s0[i], ec));
        z[0][0][j] = (int16_t)q15mul(v, lc[j]);
        z[1][0][j] = (int16_t)q15mul(v, ls[j]);
        for (int k = 0; k < 2; k++) {
            z[k][1][j] = (int16_t)hadd16(z[k][0][j - 1], z[k][0][j]);
            z[k][2][j] = (int16_t)((z[k][1][j - 2] + z[k][1][j] + 1) >> 1);
            z[k][3][j] = (int16_t)hadd16(z[k][2][j - 1], z[k][2][j]);
            z[k][4][j] = (int16_t)((z[k][3][j - 2] + z[k][3][j] + 1) >> 1);
        }
        const int32_t u = z[0][4][j], w = z[1][4][j];
        const int32_t mu = have ? hadd16(u, pr[i]) : u, mw = have ? hadd16(w, pi_[i]) : w;
        nr[i] = (int16_t)u;
        ni[i] = (int16_t)w;
        const int32_t m = qadd16(q15mul(mu, lc[j - 3]), q15mul(mw, ls[j - 3]));
        t[i] = (int16_t)qsub16(i >= 3 ? xp[i - 3] : 0, qadd16(m, m));
    }
#endif
    d->comb_line[k1] = d->line_ctr;
    d->comb_valid[k1] = 1;
    const int16_t *l = t + COMB_LEAD + 3;
    luma_fir(l, n, d->comb_fir, CVBS_COMB_K, y, 1);
}

/* ====================================================================================
 * Line decoder. line[0] is the first sample at or before the H-sync falling edge, `frac`
 * (0..1) is how far the edge lies past it, and `avail` samples are readable from line[].
 * ==================================================================================== */
/* Steps of more than a quarter turn (3.8 MHz) are beyond the video's deviation. Very bright spots have them
 * too, but not for long. */
static int noise_stretch(const int16_t *x, int n)
{
    int run = 0, longest = 0;
    for (int i = 0; i + 64 <= n; i += 64) {
        int16_t k = 0;
        for (int j = 0; j < 64; j++) k = (int16_t)(k + (x[i + j] > 12868 || x[i + j] < -12868));
        run = k >= 3 ? run + 1 : 0;
        if (run > longest) longest = run;
    }
    return longest;
}

/* The picture never reaches the sync tip or the back porch, noise does. A line whose blanking is clean is no torn line,
 * however hard its picture, and picture.c shows no older one in its place: a bright sky from a transmitter that
 * deviates 1.3 times as far as usual (a flight's recording, 2026-12-13), or a lamp shone into the camera, black next to
 * white beyond 100 IRE (on the bench, 2026-12-15: 40 torn lines of 40 at 1.3 times). picture.c takes a line as torn
 * from 3 after a torn one, so such a line gets CLEAN_MOST at most. */
#define BLANK_STEP 6600         /* Q13, 2 MHz: the colour burst stays within 1.4 at twice the deviation */
#define CLEAN_MOST 2
static int blank_steps(const int16_t *x, int s0, int s1, int32_t sum)
{
    const int32_t mean = sum / (s1 - s0);
    int k = 0;
    for (int i = s0; i < s1; i++) k += x[i] - mean > BLANK_STEP || mean - x[i] > BLANK_STEP;
    return k;
}

/* Where a click hit the line: samples whose step is over a quarter turn (as noise_stretch counts them), each marking
 * the pixels within 2 of it. White strokes of a far-deviating VTX cross the same threshold, so the picture stage only
 * trusts a mark that the last field of this parity did not have at the same place. */
static void mark_clicks(fm_cvbs_demod_t *d, int y, int si, const int16_t *act, int n, int ph)
{
    uint8_t *m = d->click[y];
    memset(m, 0, CVBS_OUT_W / 8);
    const float step = (si ? 52.0f : 52.4f) * (float)d->sample_rate_hz * 1e-6f / (float)CVBS_OUT_W;
    const int need = (int)((float)CVBS_OUT_W * step) + 2;
    if (n > need) n = need;
    for (int i0 = 0; i0 < n; i0 += 16) {
        const int e = i0 + 16 < n ? i0 + 16 : n;
        int any = 0;
        for (int i = i0; i < e; i++) any |= (act[i] > 12868) | (act[i] < -12868);
        if (!any) continue;
        for (int i = i0; i < e; i++) if (act[i] > 12868 || act[i] < -12868) {
            const int c = (int)(((float)i - (float)ph / (float)CVBS_PX_PHASES) / step);
            for (int x = c - 2 < 0 ? 0 : c - 2; x <= c + 2 && x < CVBS_OUT_W; x++) m[x >> 3] |= (uint8_t)(1u << (x & 7));
        }
    }
}

static void decode_scanline(fm_cvbs_demod_t *d, const int16_t *line, int avail, float frac)
{
    const int is_pal = (d->detected_std == CVBS_STD_PAL);
    const int si = is_pal;
    const int first_active = is_pal ? 23 : 20;
    const int active_h     = is_pal ? 288 : 240;
    d->out_h = active_h;

    const int y = d->cur_line - first_active;
    const int need = d->line_need[si];
    if (y < 0 || y >= active_h || avail < 64 || need == 0) return;

    /* Normally the buffer already holds the start of the next line, so every read below is
     * in bounds. If it does not (stream just started), pad a copy with the last sample. */
    const int16_t *lb = line;
    int16_t padded[CVBS_LINE_MAX];
    if (avail < need) {
        for (int i = 0; i < avail; i++) padded[i] = line[i];
        for (int i = avail; i < need; i++) padded[i] = line[avail - 1];
        lb = padded;
    }
    /* Per-line DC clamp from this line's sync tip and back porch */
    int32_t ssum = 0, bsum = 0;
    for (int i = d->st_s0; i < d->st_s1; i++) ssum += lb[i];
    for (int i = d->bp_s0; i < d->bp_s1; i++) bsum += lb[i];
    int noise = noise_stretch(lb, need < (int)d->nom_line_samples ? need : (int)d->nom_line_samples);
    if (noise > CLEAN_MOST && !blank_steps(lb, d->st_s0, d->st_s1, ssum) && !blank_steps(lb, d->bp_s0, d->bp_s1, bsum))
        noise = CLEAN_MOST;
    d->line_noise[y] = (uint8_t)noise;
    const float sync_avg  = (float)ssum / ((float)(d->st_s1 - d->st_s0) * Q13_F);
    float blank_avg = (float)bsum / ((float)(d->bp_s1 - d->bp_s0) * Q13_F);

    /* The sync pulse height is fixed by the transmitter's FM deviation, not by the scene,
     * so it is smoothed over lines and scaled to the blanking->white span. */
    const float line_sync_h = blank_avg - sync_avg;
    float glob_span = (float)(d->sy_white - d->sy_sync) / d->su_per_rad;
    if (glob_span < 0.05f) glob_span = 0.05f;
    if (line_sync_h > glob_span * 0.14f && line_sync_h < glob_span * 0.48f) {
        if (d->sync_h_ema <= 0.0f) d->sync_h_ema = line_sync_h;
        else                       d->sync_h_ema += 0.125f * (line_sync_h - d->sync_h_ema);
        if (d->hsync_locked && d->line_noise[y] == 0) {
            if (d->sync_h_n < LEVEL_LINES) d->sync_h_n++;
            d->sync_h_long += (line_sync_h - d->sync_h_long) / (float)d->sync_h_n;
        }
        /* Anchor the slicer threshold at the sync/blanking midpoint (scene invariant); with the flywheel only from
         * lines whose sync was found (its lines in noise would teach it noise) */
        if (d->hsync_locked && (!d->flywheel || d->missed_hsync == 0)) {
            const float mid = 0.5f * (sync_avg + blank_avg);
            d->sync_thr_locked = d->sy_thr_valid ? (0.75f * d->sync_thr_locked + 0.25f * mid) : mid;
            d->sy_thr_lock  = (int32_t)(d->sync_thr_locked * Q13_F);
            d->sy_thr_valid = 1;
        }
    }
    /* In a fade a few noisy lines would make the whole picture glare or go dark: what is known from many clean ones sets
     * the limits. The blanking level may move (the camera is AC coupled), but not jump for a single line. */
    /* steady_black: a click in the back porch moved a whole line by ~10 IRE, and the limit below waits for many clean
     * lines, which a link that starts weak never has; with it each line takes the smoothed level from the start */
    const int known = d->sync_h_n >= LEVEL_KNOWN;
    if (known) {
        const float lo = 0.9f * d->sync_h_long, hi = 1.1f * d->sync_h_long;
        d->sync_h_ema = d->sync_h_ema < lo ? lo : d->sync_h_ema > hi ? hi : d->sync_h_ema;
    }
    if (known || (d->steady_black && d->sync_h_ema > 0.0f)) {
        const float most = 0.15f * (known ? d->sync_h_long : d->sync_h_ema);
        if (d->blank_n < 16) {
            d->blank_n++;
            d->blank_ref += (blank_avg - d->blank_ref) / (float)d->blank_n;
            if (d->steady_black) blank_avg = d->blank_ref;
        } else {
            const float e = blank_avg - d->blank_ref, in = e > most ? most : e < -most ? -most : e;
            d->blank_ref += 0.125f * in;
            blank_avg = d->steady_black ? d->blank_ref : blank_avg - e + in;
        }
    }
    /* At the edge of range nearly every line has some noise, so sync_h_long never becomes known and the limits above
     * never apply; in a Wi-Fi burst (no sync pulse for ~80 lines) blank_ref walked away and took ~50 lines to come
     * back: a dark band after every burst. With steady_black the levels are learnt only from lines whose sync the
     * flywheel found where it expected it, without noise, and of the transmitter's height (within 40 %); after a
     * second of snow the noise lines that passed the height test by chance had darkened the picture that came back.
     * Fewer than 5 % such lines in two fields: snow or another transmitter, the levels above until they are back. */
    float sync_h_use = d->sync_h_ema;
    if (d->steady_black) {
        const float raw_blank = (float)bsum / ((float)(d->bp_s1 - d->bp_s0) * Q13_F);
        const int clean = d->hsync_locked && d->missed_hsync == 0 && d->line_noise[y] < LEVEL_CLEAN_NOISE;
        const int ok = clean && (d->lv_n < 16 ? (line_sync_h > glob_span * 0.14f && line_sync_h < glob_span * 0.48f)
                                              : (line_sync_h > 0.6f * d->lv_sync && line_sync_h < 1.4f * d->lv_sync));
        d->lv_win++; d->lv_pass += ok;
        if (d->lv_win >= 525) { if (d->lv_pass < 26) d->lv_n = 0; d->lv_win = d->lv_pass = 0; }
        if (ok) {
            if (d->lv_n < 16) {
                d->lv_n++;
                d->lv_sync  += (line_sync_h - d->lv_sync) / (float)d->lv_n;
                d->lv_blank += (raw_blank - d->lv_blank) / (float)d->lv_n;
            } else {
                const float m = 0.15f * d->lv_sync;
                float es = line_sync_h - d->lv_sync, eb = raw_blank - d->lv_blank;
                es = es > m ? m : es < -m ? -m : es;
                eb = eb > m ? m : eb < -m ? -m : eb;
                d->lv_sync  += (1.0f / 256.0f) * es;      /* fixed by the transmitter: slowly */
                d->lv_blank += 0.125f * eb;               /* the camera is AC coupled: as fast as blank_ref */
            }
        }
        if (d->lv_n > 0) { blank_avg = d->lv_blank; sync_h_use = d->lv_sync; }
    }
    float video_span = (sync_h_use > 0.0f) ? SPAN_PER_SYNC[si] * sync_h_use
                                           : glob_span * 0.7143f;
    if (video_span < 0.04f) video_span = 0.04f;
    const float inv_video_span = 1.0f / video_span;
    {   /* the picture's noise, measured where the video is flat: means of 4 samples on the sync tip (field_calm) */
        const int nb = (d->st_s1 - d->st_s0) / 4;
        int64_t s4 = 0, q4 = 0;
        for (int j = 0; j < nb; j++) { const int32_t a = lb[d->st_s0 + 4 * j] + lb[d->st_s0 + 4 * j + 1] + lb[d->st_s0 + 4 * j + 2] + lb[d->st_s0 + 4 * j + 3]; s4 += a; q4 += (int64_t)a * a; }
        const float mb = nb ? (float)s4 / (float)nb : 0.0f, vb = nb ? (float)q4 / (float)nb - mb * mb : 0.0f;
        const float sd = __builtin_sqrtf(vb > 0.0f ? vb : 0.0f) * 0.25f / Q13_F * 219.0f * inv_video_span;
        d->tip_noise[y] = (uint8_t)(sd * 4.0f > 255.0f ? 255.0f : sd * 4.0f);
        if (y == 0) weak_field(d);
        if (y >= 10 && y + 10 < active_h) { d->wk_hist[d->tip_noise[y] >> 2 > 63 ? 63 : d->tip_noise[y] >> 2]++; d->wk_n++; }
    }

    /* ---- Color burst: phase reference, PAL V switch, color killer, ACC ---- */
    int   use_chroma = 0;
    float e_c = 1.0f, e_s = 0.0f;   /* e^{j psi}: subcarrier phase at this line's sample 0 */
    float v_sign = 1.0f;            /* PAL V switch for this line */
    float chroma_scale = 0.0f;

    if (d->enable_color && d->chroma_ok && d->c_n[si] > 0) {
        const int16_t *x = lb + d->burst_s0[si];
        const int16_t *bc = d->burst_c[si], *bs = d->burst_s[si];
        const int bn = d->burst_n[si];
        int64_t acc_c = 0, acc_s = 0;
        for (int i = 0; i < bn; i++) {
            acc_c += (int32_t)x[i] * bc[i];
            acc_s += (int32_t)x[i] * bs[i];
        }
        /* Burst phasor B = 2 * mean((v - blank) * e^{-j w n}) in the line frame ... */
        const float nrm = 2.0f / (float)bn;
        const float br =  ((float)acc_c * (1.0f / (Q13_F * 16384.0f)) - blank_avg * d->burst_sum_c[si]) * nrm;
        const float bi = -((float)acc_s * (1.0f / (Q13_F * 16384.0f)) - blank_avg * d->burst_sum_s[si]) * nrm;
        /* ... and in the frame of the free-running LO: A = B * Q */
        const float ar = br * d->lo_rot_c - bi * d->lo_rot_s;
        const float ai = br * d->lo_rot_s + bi * d->lo_rot_c;

        /* Two-line mean. NTSC: halves the phase noise. PAL: the +/-45 deg swing cancels,
         * leaving the -U axis. */
        float mr = ar, mi = ai, coh = 0.0f;
        const int have_prev = d->burst_prev_valid && d->burst_prev_line == d->line_ctr - 1u;
        if (have_prev) {
            const float pa2 = d->burst_prev_c * d->burst_prev_c + d->burst_prev_s * d->burst_prev_s;
            mr += d->burst_prev_c;
            mi += d->burst_prev_s;
            if (!is_pal) coh = (mr * mr + mi * mi) / (2.0f * (ar * ar + ai * ai + pa2) + 1e-20f);
        }
        const int have_prev2 = have_prev && d->burst_prev2_valid;
        if (is_pal && have_prev2) {
            const float p2r = d->burst_prev2_c, p2i = d->burst_prev2_s, sr = ar + p2r, si_ = ai + p2i;
            coh = (sr * sr + si_ * si_) / (2.0f * (ar * ar + ai * ai + p2r * p2r + p2i * p2i) + 1e-20f);
        }
        d->burst_prev2_c     = d->burst_prev_c;
        d->burst_prev2_s     = d->burst_prev_s;
        d->burst_prev2_valid = have_prev;
        d->burst_prev_c     = ar;
        d->burst_prev_s     = ai;
        d->burst_prev_line  = d->line_ctr;
        d->burst_prev_valid = 1;

        const float amp2 = ar * ar + ai * ai;
        const float rel2 = amp2 * inv_video_span * inv_video_span;
        d->last_burst_amp = rel2;

        /* Color killer. What the FM link leaves of the burst is often well under half of nominal (an FPV
         * camera's, over a receiver 10 MHz wide: 0.4x), which an amplitude floor of 0.55x switched off on
         * nearly every line. Noise has no steady phase: the burst of consecutive lines (PAL: of every second
         * one) has to agree, as it does in the free-running LO frame, for a few lines in a row before the
         * line is colour. */
        const float nom = BURST_NOM[si];
        const int plausible = rel2 > BURST_MIN_REL * BURST_MIN_REL * nom * nom && rel2 < 4.0f * nom * nom;
        if (is_pal ? have_prev2 : have_prev) {
            const int v = d->burst_vote;
            d->burst_vote = (plausible && coh >= BURST_COHERENT) ? (v < BURST_VOTE_MAX ? v + 1 : v)
                                                                  : (v > 2 ? v - 2 : 0);
        }
        int accept = plausible && d->burst_vote >= BURST_VOTES;
        if (!is_pal) {
            /* NTSC colour on/off from the burst smoothed over lines (1/8 a line), turned on by the mean line-to-line
             * turn across the field blanking: at a weak signal the per-line vote leaves grey bands (colour on 43 % of
             * the lines at CNR 2). The phase stays this line's: the real burst drifts faster than such a mean
             * follows (doubled the hue noise on a capture). The vote still turns colour on at once after a gap. Not yet
             * for PAL. */
            const float a = __builtin_sqrtf(amp2);
            if (have_prev) {
                const float cr = ar * d->kb_pr + ai * d->kb_pi, ci = ai * d->kb_pr - ar * d->kb_pi;
                d->kb_wr += (1.0f / 256.0f) * (cr - d->kb_wr);
                d->kb_wi += (1.0f / 256.0f) * (ci - d->kb_wi);
            }
            d->kb_pr = ar;
            d->kb_pi = ai;
            const float w2 = d->kb_wr * d->kb_wr + d->kb_wi * d->kb_wi;
            if (w2 > 0.0f) {
                const float iw = 1.0f / __builtin_sqrtf(w2), wr = d->kb_wr * iw, wi = d->kb_wi * iw;
                unsigned gap = d->line_ctr - d->kb_line;
                if (gap > 64u) { gap = 1; d->kb_amp = 0.0f; }
                for (unsigned g = 0; g < gap; g++) {
                    const float r = d->kb_r * wr - d->kb_i * wi;
                    d->kb_i = d->kb_r * wi + d->kb_i * wr;
                    d->kb_r = r;
                }
            }
            d->kb_line = d->line_ctr;
            if (d->kb_amp <= 0.0f) { d->kb_r = ar; d->kb_i = ai; d->kb_amp = a; }
            else if (rel2 < 4.0f * nom * nom) {
                d->kb_r += 0.125f * (ar - d->kb_r);
                d->kb_i += 0.125f * (ai - d->kb_i);
                d->kb_amp += 0.125f * (a - d->kb_amp);
            }
            const float s2 = d->kb_r * d->kb_r + d->kb_i * d->kb_i, coh_s = __builtin_sqrtf(s2) / (d->kb_amp + 1e-12f);
            const float rel_s = s2 * inv_video_span * inv_video_span;
            if (!(rel_s > BURST_MIN_REL * BURST_MIN_REL * nom * nom && rel_s < 4.0f * nom * nom) || coh_s < 0.4f) d->kb_on = 0;
            else if (coh_s > 0.6f) d->kb_on = 1;
            if (d->wk) accept = accept || d->kb_on;
        }
        if (accept) {
            if (is_pal) {
                const float par = (d->line_ctr & 1u) ? -1.0f : 1.0f;
                if (have_prev) {
                    /* BT.470: the burst's V component has the sign of the V switch,
                     * A = -|A| e^{-j s pi/4} e^{j phi0}, so Im(A * conj(-M)) has the sign s. */
                    const float t = ai * (-mr) - ar * (-mi);
                    const float s_meas = (t >= 0.0f) ? 1.0f : -1.0f;
                    d->pal_parity += (int)(s_meas * par);
                    if (d->pal_parity > 8)  d->pal_parity = 8;
                    if (d->pal_parity < -8) d->pal_parity = -8;
                }
                v_sign = (d->pal_parity >= 0) ? par : -par;
                if (!have_prev) {
                    /* Single burst: rotate it by +s*45 deg onto the -U axis */
                    const float rr = INV_SQRT2_F * (ar - v_sign * ai);
                    const float ri = INV_SQRT2_F * (ai + v_sign * ar);
                    mr = rr;
                    mi = ri;
                }
            }

            /* e^{j phi0} = -M/|M|, back to the line frame: E = e^{j phi0} * conj(Q) */
            const float m2 = mr * mr + mi * mi;
#if CVBS_NEON
            const float32x2_t magnitudes = vsqrt_f32((float32x2_t){amp2, m2});
            const float amp = vget_lane_f32(magnitudes, 0), mn = vget_lane_f32(magnitudes, 1);
#else
            const float amp = amp2 > 0 ? __builtin_sqrtf(amp2) : 0;
            const float mn = m2 > 0 ? __builtin_sqrtf(m2) : 0;
#endif
            if (d->burst_amp_ema <= 0.0f) d->burst_amp_ema = amp;
            else                          d->burst_amp_ema += 0.125f * (amp - d->burst_amp_ema);
            const float inv_m = -1.0f / (mn + 1e-12f);
            const float pr = mr * inv_m, pi_ = mi * inv_m;
            e_c = pr * d->lo_rot_c + pi_ * d->lo_rot_s;
            e_s = pi_ * d->lo_rot_c - pr * d->lo_rot_s;

            /* ACC: scale so that a nominal-amplitude burst gives unity chroma gain; this
             * also cancels FM deviation spread. */
            chroma_scale = 2.0f * nom / d->burst_amp_ema;
            use_chroma = 1;
            d->color_locked = 1;
        } else {
            d->color_locked = 0;
        }
    }

    /* ---- Where pixel 0 sits: integer sample plus a 1/8-sample phase ---- */
    const int q8 = (int)((frac + d->geo_f0[si]) * (float)CVBS_PX_PHASES + 0.5f);
    const int shift = q8 / CVBS_PX_PHASES, ph = q8 % CVBS_PX_PHASES;
    const int16_t *act = lb + d->geo_i0[si] + shift;
    mark_clicks(d, y, si, act, (avail > need ? avail : need) - (d->geo_i0[si] + shift), ph);

    /* ---- Luma ---- */
    int16_t yb[CVBS_LINE_MAX];
    const int yn = d->yb_n[si];
    const int i0 = d->geo_i0[si] + shift;
    if (use_chroma && i0 >= COMB_LEAD && i0 + yn + 32 <= CVBS_LINE_MAX)
        comb_luma(d, si, act, i0, yn, (int16_t)sat16((int32_t)(blank_avg * Q13_F)), e_c, e_s, yb);
    else
        luma_fir(act, yn, d->fir_c[si], d->fir_k[si], yb, 0);
    for (int i = yn; i < yn + 16; i++) yb[i] = 0;
    if (d->wk) d->tip_noise[y] = (uint8_t)(d->tip_noise[y] * d->wk_tip / 256);   /* grey lines' notch filter is as narrow */

    px_cfg_t pc;
    pc.base  = d->px_base[si][ph];
    pc.idx   = d->px_idx[si][ph];
    pc.w     = d->px_w[si][ph];
    pc.cbase = d->pc_base[si];
    pc.cidx  = d->pc_idx[si];
    pc.simd  = d->px_simd[si];
    {
        /* Black is the blanking level in NTSC too: FPV cameras send no 7.5 IRE setup, and taking it off cut their shadows */
        const float b = blank_avg * Q13_F;
        pc.blank = (int16_t)sat16((int32_t)(b < 0.0f ? b - 0.5f : b + 0.5f));
        /* Q13 radians -> Q6 pixel units: 255 * 64 / (span * 8192), as mantissa * 2^sy */
        float gy = (255.0f * 64.0f / Q13_F) * inv_video_span;
        int sy = 0;
        while (gy >= 1.0f && sy < 12) { gy *= 0.5f; sy++; }
        const int32_t q = (int32_t)(gy * 32768.0f + 0.5f);
        pc.sy = sy;
        pc.my = (int16_t)(q > 32767 ? 32767 : q);
    }
#ifdef CVBS_OUT_YUV
    const px_out_t row = { d->out_y[y], d->out_c[0][y], d->out_c[1][y] };
#else
    uint32_t *row = &d->fb[y * CVBS_OUT_W];
#endif

    if (!use_chroma) {
        pixels_line(yb, &pc, 0, 0, 0, row);
        d->pal_prev_valid = 0;
        return;
    }

    /* ---- Chroma ----
     * With z = u - j v the band-pass output in the line frame, (U + j s V) = 2 z conj(E),
     * scaled by ACC to pixel units; then R = Y + 1.140 V, G = Y - 0.395 U - 0.581 V,
     * B = Y + 2.032 U (Rec.601). The chroma kernel's LO table assumes shift = 0, so the
     * matrix also carries the rotation by e^{-j w shift}. */
    chroma_cfg_t cc;
    {
        const float ku = 255.0f * chroma_scale;
        const float uu =  ku * e_c, uv = -ku * e_s;                     /* U = uu*u + uv*v */
        const float vu = -ku * e_s * v_sign, vv = -ku * e_c * v_sign;   /* V = vu*u + vv*v */
        const float cs = d->lo_cos[si][shift], ss = d->lo_sin[si][shift];
        const float uu2 = uu * cs + uv * ss, uv2 = uv * cs - uu * ss;
        const float vu2 = vu * cs + vv * ss, vv2 = vv * cs - vu * ss;
        const float k = 64.0f / Q13_F;
        float m[6];
        m[0] = 1.140f * vu2 * k;
        m[1] = 1.140f * vv2 * k;
        m[2] = (-0.395f * uu2 - 0.581f * vu2) * k;
        m[3] = (-0.395f * uv2 - 0.581f * vv2) * k;
        m[4] = 2.032f * uu2 * k;
        m[5] = 2.032f * uv2 * k;
        float mmax = 0.0f;
        for (int i = 0; i < 6; i++) {
            const float a = m[i] < 0.0f ? -m[i] : m[i];
            if (a > mmax) mmax = a;
        }
        int sh = 0;
        float scale = 32768.0f;
        while (mmax >= 1.0f && sh < 12) { mmax *= 0.5f; scale *= 0.5f; sh++; }
        for (int i = 0; i < 6; i++) {
            const float v = m[i] * scale;
            const int32_t q = (int32_t)(v < 0.0f ? v - 0.5f : v + 0.5f);
            cc.m[i] = (int16_t)(q > 32767 ? 32767 : (q < -32767 ? -32767 : q));
        }
        cc.shift = sh;
    }
    const int cn = d->c_n[si];
    cc.dec  = d->c_dec;
    cc.cn   = cn;
    cc.hc   = d->c_hc[si];
    cc.hs   = d->c_hs[si];
    cc.lo_c = d->c_lo_c[si];
    cc.lo_s = d->c_lo_s[si];
    /* Average with the previous line. PAL: the delay-line decoder, cancels phase errors; NTSC: luma
     * detail that looks like chroma changes sign and cancels. */
    cc.prev = d->pal_prev;
    cc.avg  = d->pal_prev_valid && d->pal_prev_line == d->line_ctr - 1u;

    int16_t dr[CVBS_CHROMA_MAX], dg[CVBS_CHROMA_MAX], db[CVBS_CHROMA_MAX];
    chroma_line(act - d->c_dec, &cc, dr, dg, db);
    /* weak_chroma's smoothing is at least as wide as picture_calm's [1 2 1]: one of them */
    if (d->wk) weak_chroma(d, cn, dr, dg, db);
    else if (d->chroma_lp) {
        chroma_lowpass(dr, cn);
        chroma_lowpass(dg, cn);
        chroma_lowpass(db, cn);
    }
    for (int i = cn; i < cn + 8; i++) dr[i] = dg[i] = db[i] = 0;
    d->pal_prev_line  = d->line_ctr;
    d->pal_prev_valid = 1;

    pixels_line(yb, &pc, dr, dg, db, row);
}

/* ====================================================================================
 * Sync path and block driver
 * ==================================================================================== */

static void finish_line(fm_cvbs_demod_t *d, float next_start, int do_decode)
{
    const int i0 = (int)d->line_start;
    const int i1 = (int)next_start;
    if (do_decode && !d->gap_line) {
        decode_scanline(d, d->vbuf + i0, d->vb_len - i0, d->line_start - (float)i0);
    }
    d->gap_line = 0;
    advance_line(d, i1 - i0);
    d->line_start = next_start;
    update_fly(d);
}

/* A line sync was taken `len` samples after the line's start. One line after it is where only a camera's keep coming:
 * 8 % of the lines at most in plain noise, with the flywheel or without (offline, 2026-12-12). */
static void sync_taken(fm_cvbs_demod_t *d, float len)
{
    const float off = len - d->nom_line_samples, win = 1e-6f * (float)d->sample_rate_hz;
    d->hsync_count++;
    if (off >= -win && off <= win) d->hsync_on_time++;
}

/* Everything that is not the idle case: a sample below the slicer threshold, a pulse
 * being timed, or the flywheel deadline. vs / prev_vs / thr are Q13; pos is the vbuf
 * position of the first of the `dec` samples behind vs. Returns 1 when a field completed. */
static int sync_event_classic(fm_cvbs_demod_t *d, int32_t vs, int32_t prev_vs, int32_t thr, int pos)
{
    int field_done = 0;

    /* Leaky sync integrator (+1 below the threshold, -2 above) tolerates FM clicks even
     * at 8-10 dB SNR */
    if (vs < thr) {
        if (d->sy_int == 0) {
            /* Falling edge: interpolate the threshold crossing to sub-sample precision */
            const float den = (float)(prev_vs - vs);
            float frac = (den > 0.5f) ? (float)(prev_vs - thr) / den : 0.5f;
            if (frac < 0.0f) frac = 0.0f;
            else if (frac > 1.0f) frac = 1.0f;
            d->edge_t = (float)pos + 0.5f * (float)(d->dec - 1) + (frac - 1.0f) * (float)d->dec;
        }
        d->sy_int++;
        d->sync_run = d->sy_int;
        /* H-sync: reject V-sync half-line pulses (< 0.55 line) while acquiring and
         * tighten to > 0.78 line once the flywheel is locked */
        if (!d->in_sync && d->sy_int >= d->min_hsync_d) {
            d->in_sync = 1;
            const float lp = d->edge_t - d->line_start;
            const int ok = d->hsync_locked ? (lp > d->nom_line_samples * 0.78f)
                                           : (lp > d->nom_line_samples * 0.55f);
            if (ok) {
                finish_line(d, d->edge_t, d->hsync_locked);
                d->cur_line++;
                sync_taken(d, lp);
                d->hsync_locked = 1;
                d->missed_hsync = 0;
                if (d->vsync_cooldown > 0) d->vsync_cooldown--;
            }
        }
        /* Broad V-sync pulse (>= 13.5 us of continuous sync) */
        if (d->sy_int >= d->vsync_d && d->vsync_cooldown == 0) {
            d->vsync_count++;
            d->lines_last_field = d->cur_line;
            if (d->force_std == CVBS_STD_AUTO && d->cur_line > 200 && d->cur_line < 350) {
                /* a V-sync lost in noise makes a field of the wrong length: one alone says nothing */
                const int pal = d->cur_line > 285;
                d->std_other = pal != (d->detected_std == CVBS_STD_PAL) ? d->std_other + 1 : 0;
                if (d->std_other >= STD_FIELDS) {
                    d->std_other = 0;
                    d->detected_std = pal ? CVBS_STD_PAL : CVBS_STD_NTSC;
                    d->nom_line_samples = (float)d->sample_rate_hz / (pal ? 15625.0f : 15734.2657f);
                    d->out_h = pal ? 288 : 240;
                }
                update_fly(d);
            }
            if (d->cur_line > 100) {
                d->frames_completed++;
                field_done = 1;
            }
            d->cur_line = 0;
            d->vsync_cooldown = 180;
            d->vs_frac = ((float)pos - d->line_start) / d->nom_line_samples;
        }
    } else {
        d->sy_int -= 2;
        if (d->sy_int <= 0) {
            d->sy_int = 0;
            d->in_sync = 0;
            d->sync_run = 0;
        }
    }

    /* Flywheel: free-run one nominal line if an H-sync pulse was lost in noise */
    if (pos >= d->fly_at && (d->sy_int == 0 || d->in_sync || pos >= d->fly_hard)) {
        /* (Not while a sync pulse is still being measured: it may be the late H-sync.)
         * Locked: keep the line phase, so one lost pulse does not shift the picture.
         * Acquiring: restart from here, so the phase slides until an edge is accepted. */
        const float t = (float)pos + 0.5f * (float)(d->dec - 1);
        finish_line(d, d->hsync_locked ? d->line_start + d->nom_line_samples : t, 1);
        d->cur_line++;
        d->missed_hsync++;
        if (d->missed_hsync >= 10) {
            d->hsync_locked = 0;
            d->sync_thr_locked = 0.0f;
            d->sy_thr_valid = 0;
        }
        if (d->vsync_cooldown > 0) d->vsync_cooldown--;
        if (d->cur_line >= (d->detected_std == CVBS_STD_PAL ? 313 : 263)) {
            d->cur_line = 0;
            d->vs_frac = 0.0f;
            d->frames_completed++;
            field_done = 1;
        }
    }

    return field_done;
}

/* Line and field flywheel. The camera's line and field clocks are crystals: once their phase is known, the next
 * pulse's place is known to a fraction of a sample, and a pulse anywhere else is noise. Locked, a line sync is taken
 * only inside a window around the predicted line start, and moves it only part of the way (a second-order loop);
 * a field sync only near the predicted field start. Missed ones are replaced by the prediction. Another phase is
 * believed only when several pulses in a row agree on it (a camera or transmitter restarted). */
#ifndef CVBS_H_WIN_US
#define CVBS_H_WIN_US   1.0f    /* window either side of the predicted line start, us */
#endif
#ifndef CVBS_H_WIN_MAX_US
#define CVBS_H_WIN_MAX_US 2.5f  /* ... widened per missed line up to this */
#endif
#ifndef CVBS_H_ALPHA
#define CVBS_H_ALPHA    0.15f   /* share of a line sync's timing error taken into the line start */
#endif
#ifndef CVBS_H_BETA
#define CVBS_H_BETA     0.01f  /* ... and into the line period */
#endif
#ifndef CVBS_H_CAND
#define CVBS_H_CAND     6       /* line syncs that agree on another phase before it is taken */
#endif
#ifndef CVBS_H_GAP
#define CVBS_H_GAP      3       /* ... with at most this many lines from one to the next */
#endif
#ifndef CVBS_H_CONF
#define CVBS_H_CONF     3       /* consecutive line syncs one period apart that lock the flywheel */
#endif
#ifndef CVBS_H_PPM
#define CVBS_H_PPM      250.0f  /* the line period never strays further from a standard's: cameras run on crystals */
#endif
#ifndef CVBS_STD_HOLD
#define CVBS_STD_HOLD   8000    /* lines (0.5 s) after a long lock that the detected standard's line period is kept */
#endif
#ifndef CVBS_H_LOST
#define CVBS_H_LOST     2000    /* lines in a row (0.13 s) with hardly a sync in the window before the lock is given up:
                                   longer than a dropout the flywheel should carry */
#endif
#ifndef CVBS_V_WIN
#define CVBS_V_WIN      1.5f    /* lines either side of the predicted field sync */
#endif
#ifndef CVBS_V_GAIN
#define CVBS_V_GAIN     0.0f    /* share of a field sync's timing error taken into the field's phase */
#endif
#ifndef CVBS_V_CAND
#define CVBS_V_CAND     3       /* field syncs one field apart, outside the window, before their phase is taken */
#endif

static float h_window(const fm_cvbs_demod_t *d)
{
    return CVBS_H_WIN_US * 1e-6f * (float)d->sample_rate_hz;
}

/* p held within CVBS_H_PPM of a standard's line period. On the goggles at -88 dB (2026-12-11) a lock taken in noise ran
 * 0.15 % off: the picture sheared and went dark, and no clean pulses came to undo it. The standard is the nearer one,
 * but for CVBS_STD_HOLD after a long lock on the detected standard's period that one: pulses found in noise are often
 * nearer the other's (test/sync_test.c). Not for ever, as a camera of the other standard is detected only once locked
 * to its own period (its fields' length in lines). */
static float p_clamp(const fm_cvbs_demod_t *d, float p)
{
    const float ntsc = (float)d->sample_rate_hz / 15734.2657f, pal = (float)d->sample_rate_hz / 15625.0f;
    const float nom = d->std_hold > 0 ? d->nom_line_samples : (p - ntsc < pal - p) ? ntsc : pal, e = nom * CVBS_H_PPM * 1e-6f;
    return p < nom - e ? nom - e : p > nom + e ? nom + e : p;
}

static void update_fly(fm_cvbs_demod_t *d)
{
    const float half = 0.5f * (float)(d->dec - 1);
    if (d->flywheel && d->hsync_locked) {
        d->fly_at   = (int)(d->line_start + d->p_est + h_window(d) - half) + 1;
        d->fly_hard = d->fly_at + (d->min_hsync_d + 2) * d->dec;
    } else {
        d->fly_at   = (int)(d->line_start + d->nom_line_samples * 1.06f - half) + 1;
        d->fly_hard = (int)(d->line_start + d->nom_line_samples * 1.10f - half) + 1;
    }
}

static void h_unlock(fm_cvbs_demod_t *d)
{
    d->hsync_locked = 0;
    d->h_conf = 0;
    d->h_lines = 0;
    d->h_low = 0;
    d->cand_hits = 0;
    d->sync_thr_locked = 0.0f;
    d->sy_thr_valid = 0;
}

/* A line has ended (cur_line is the new one): the field flywheel. Returns 1 when that ends a field. */
static int line_done(fm_cvbs_demod_t *d)
{
    if (d->vsync_cooldown > 0) d->vsync_cooldown--;
    if (d->std_hold > 0) d->std_hold--;
    if (d->v_locked) {
        const float exp = d->vs_frac + d->v_len;     /* lines from line 0's start to the expected field sync */
        if ((float)d->cur_line <= exp + CVBS_V_WIN) return 0;
        const int k = (int)exp;
        d->cur_line -= k;
        d->vs_frac = exp - (float)k;
        d->vsync_cooldown = 0;
        d->frames_completed++;
        return 1;
    }
    /* No field sync for a field and a bit (it comes as late as 0.2 into line 263, or 313). Lines with their
     * sync may belong to the other standard's longer field: those wrap only past both. */
    const int maxl = d->missed_hsync > 0 ? (d->detected_std == CVBS_STD_PAL ? 314 : 264) : 350;
    if (d->cur_line >= maxl) {
        d->cur_line = 0;
        d->vs_frac = 0.0f;
        d->frames_completed++;
        return 1;
    }
    return 0;
}

static void std_vote(fm_cvbs_demod_t *d, int lines)
{
    if (d->force_std != CVBS_STD_AUTO || lines <= 200 || lines >= 350) return;
    /* a V-sync lost in noise makes a field of the wrong length: one alone says nothing */
    const int pal = lines > 285;
    d->std_other = pal != (d->detected_std == CVBS_STD_PAL) ? d->std_other + 1 : 0;
    if (d->std_other >= STD_FIELDS) {
        d->std_other = 0;
        d->detected_std = pal ? CVBS_STD_PAL : CVBS_STD_NTSC;
        d->nom_line_samples = (float)d->sample_rate_hz / (pal ? 15625.0f : 15734.2657f);
        d->out_h = pal ? 288 : 240;
    }
}

/* A broad pulse has lasted long enough to be a field sync, `frac` of a line into the current line. */
static int field_sync(fm_cvbs_demod_t *d, float frac)
{
    d->vsync_count++;
    const float m = (float)d->cur_line + frac;       /* where it is, from line 0's start */
    const float s = m - d->vs_frac;                  /* lines since the last field sync */
    if (d->v_locked) {
        const float exp = d->vs_frac + d->v_len, dev = m - exp;
        if (dev < -CVBS_V_WIN || dev > CVBS_V_WIN) {
            /* noise, or the camera's field phase moved: taken when several agree, a field apart */
            const double at = (double)d->line_ctr + (double)frac;
            const double gap = at - d->v_cand_at;
            const double per = (double)d->v_len;
            int fits = 0;
            for (int k = 1; k <= 3 && !fits; k++) {
                fits = (gap > k * 262.5 - CVBS_V_WIN && gap < k * 262.5 + CVBS_V_WIN) ||
                       (gap > k * 312.5 - CVBS_V_WIN && gap < k * 312.5 + CVBS_V_WIN) ||
                       (gap > k * per - CVBS_V_WIN && gap < k * per + CVBS_V_WIN);
            }
            d->v_cand = (d->v_cand > 0 && fits) ? d->v_cand + 1 : 1;
            d->v_cand_at = at;
            d->vsync_cooldown = 12;          /* the rest of this vertical interval, if it was one */
            if (d->v_cand < (d->h_q > 0.8f ? CVBS_V_CAND - 1 : CVBS_V_CAND)) return 0;
            d->v_locked = 0;                         /* re-acquire on this one */
            d->v_have = 0;
        } else {
            /* the predicted place, corrected part of the way */
            /* In noise a field sync comes late or early by up to a line (the integrator): those are not followed.
             * Clean ones agreeing on another half line move the phase there (a lock taken in noise). */
            float at = exp;
            if (d->h_q > 0.8f) {
                d->v_dev += 0.25f * (dev - d->v_dev);
                if (d->v_dev > 0.3f || d->v_dev < -0.3f) {
                    at += (float)(int)(2.0f * d->v_dev + (d->v_dev > 0.0f ? 0.5f : -0.5f)) * 0.5f;
                    d->v_dev = 0.0f;
                }
            }
            const int k = (int)at;
            d->lines_last_field = d->cur_line;
            std_vote(d, d->cur_line);
            d->cur_line -= k;
            d->vs_frac = at - (float)k;
            /* the window judges the next one: only the rest of this vertical interval is skipped, so that field
             * syncs at another phase are seen (a camera restarted) */
            d->vsync_cooldown = 12;
            d->v_cand = 0;                  /* the camera is where it was: what came elsewhere was not its field sync */
            d->frames_completed++;
            update_fly(d);
            return 1;
        }
    }
    d->lines_last_field = d->cur_line;
    std_vote(d, d->cur_line);
    update_fly(d);
    /* A field is a whole number of half lines long. Two in a row of the same length lock the field flywheel. */
    const float len = (float)(int)(2.0f * s + 0.5f) * 0.5f;
    if (s > 200.0f && s < 350.0f && s - len < 0.15f && len - s < 0.15f) {
        if (d->v_have && len == d->v_len && d->hsync_locked && d->h_q > 0.8f) { d->v_locked = 1; d->v_dev = 0.0f; }
        d->v_len = len;
        d->v_have = 1;
    } else d->v_have = 0;
    d->v_cand = 0;
    const int done = d->cur_line > 100;
    if (done) d->frames_completed++;
    d->cur_line = 0;
    d->vsync_cooldown = 180;
    d->vs_frac = frac;
    return done;
}

/* A line sync outside the window has ended. As wide as a line sync (noise seldom is), it counts for another
 * line phase; when enough in a row agree, that phase is taken. Half a line off are the vertical interval's
 * pulses: those take longer to be believed. */
static int h_relock(fm_cvbs_demod_t *d)
{
    int field_done = 0;
    d->cand_pend = 0;
    const float us = (float)d->sample_rate_hz * 1e-6f;
    const float width = (float)(d->last_below + d->dec) - d->edge_t;
    if (!d->hsync_locked || width < 3.5f * us || width > 6.5f * us) return 0;
    const float err = d->cand_pend_err, win = h_window(d);
    if (d->cand_hits > 0 && d->cand_pend_line - d->cand_line <= (uint32_t)CVBS_H_GAP && err - d->cand_err <= win && d->cand_err - err <= win) {
        d->cand_hits++;
        d->cand_err += 0.5f * (err - d->cand_err);
    } else {
        d->cand_hits = 1;
        d->cand_err = err;
    }
    d->cand_line = d->cand_pend_line;
    const float off = (err < 0.0f ? -err : err) - 0.5f * d->p_est;
    const int need = (off < 2.0f * win && off > -2.0f * win) ? 3 * CVBS_H_CAND : CVBS_H_CAND;
    if (d->cand_hits < need || d->edge_t < 0.0f) return 0;
    /* a new line phase: a short piece of line is dropped, a long one ends there */
    if (d->edge_t - d->line_start > 0.5f * d->p_est) {
        finish_line(d, d->edge_t, 0);
        d->cur_line++;
        field_done = line_done(d);
    } else {
        d->line_start = d->edge_t;
    }
    h_unlock(d);
    d->h_conf = 1;
    d->hsync_count++;
    /* the camera's timing restarted: its fields too */
    d->v_locked = 0;
    d->v_have = 0;
    update_fly(d);
    return field_done;
}

/* Everything that is not the idle case: a sample below the slicer threshold, a pulse
 * being timed, or the flywheel deadline. vs / prev_vs / thr are Q13; pos is the vbuf
 * position of the first of the `dec` samples behind vs. Returns 1 when a field completed. */
static int sync_event(fm_cvbs_demod_t *d, int32_t vs, int32_t prev_vs, int32_t thr, int pos)
{
    if (d->flywheel != d->fly_mode) {
        /* switched on or off while running: what either mode knew of the lock starts again */
        d->fly_mode = d->flywheel;
        h_unlock(d);
        d->missed_hsync = 0;
        d->p_est = d->nom_line_samples;
        d->v_locked = 0;
        d->v_have = 0;
        d->v_cand = 0;
        d->cand_pend = 0;
        update_fly(d);
    }
    if (!d->flywheel) return sync_event_classic(d, vs, prev_vs, thr, pos);
    int field_done = 0;

    /* Leaky sync integrator (+1 below the threshold, -2 above) tolerates FM clicks even
     * at 8-10 dB SNR */
    if (vs < thr) {
        d->last_below = pos;
        if (d->sy_int == 0) {
            /* Falling edge: interpolate the threshold crossing to sub-sample precision */
            const float den = (float)(prev_vs - vs);
            float frac = (den > 0.5f) ? (float)(prev_vs - thr) / den : 0.5f;
            if (frac < 0.0f) frac = 0.0f;
            else if (frac > 1.0f) frac = 1.0f;
            d->edge_t = (float)pos + 0.5f * (float)(d->dec - 1) + (frac - 1.0f) * (float)d->dec;
        }
        d->sy_int++;
        d->sync_run = d->sy_int;
        if (!d->in_sync && d->sy_int >= d->min_hsync_d) {
            d->in_sync = 1;
            const float lp = d->edge_t - d->line_start;
            if (d->hsync_locked) {
                const float err = lp - d->p_est, win = h_window(d);
                if (err >= -win && err <= win) {
                    /* In noise a pulse lands in the window now and then: the loop follows only as far as the
                     * pulses keep coming (h_q, the share of recent lines that had one), so the phase stays. */
                    d->h_q += (1.0f - d->h_q) * (1.0f / 16.0f);
                    /* pure noise lands in the window on some 30 % of lines, unevenly: below half, nothing moves */
                    const float g = d->h_q > 0.5f ? 2.0f * d->h_q - 1.0f : 0.0f, q2 = g * g;
                    finish_line(d, d->line_start + d->p_est + CVBS_H_ALPHA * q2 * err, 1);
                    /* the period is the camera's crystal: learnt fast after a lock, then over some hundred lines,
                     * so that it carries the flywheel through a long fade */
                    if (d->h_lines < 1024) d->h_lines++;
                    else if (d->p_est - d->nom_line_samples < 0.001f * d->nom_line_samples &&
                             d->nom_line_samples - d->p_est < 0.001f * d->nom_line_samples)
                        d->std_hold = CVBS_STD_HOLD;
                    const float b = CVBS_H_BETA * 32.0f / (float)(32 + d->h_lines);
                    d->p_est = p_clamp(d, d->p_est + (b > CVBS_H_BETA / 16.0f ? b : CVBS_H_BETA / 16.0f) * q2 * q2 * err);
                    d->h_low = d->h_q < 0.4f ? d->h_low + 1 : 0;
                    d->cur_line++;
                    sync_taken(d, lp);
                    d->missed_hsync = 0;
                    d->cand_hits = 0;
                    field_done |= line_done(d);
                    update_fly(d);
                } else {
                    /* Not where a line sync can be: judged when the pulse has ended (h_relock) */
                    d->cand_pend = 1;
                    d->cand_pend_err = err;
                    d->cand_pend_line = d->line_ctr;
                }
            } else if (lp > d->nom_line_samples * 0.55f) {
                /* acquiring: any pulse at least half a line after the last one; locked after a few a period apart */
                const float lo = 0.97f * d->nom_line_samples, hi = 1.03f * d->nom_line_samples;
                if (lp > lo && lp < hi) {
                    const float e = lp - d->p_est;
                    d->h_conf = (e < h_window(d) && e > -h_window(d)) ? d->h_conf + 1 : 1;
                    d->p_est += 0.25f * e;
                    d->p_est = d->p_est < lo ? lo : d->p_est > hi ? hi : d->p_est;
                } else d->h_conf = 0;
                finish_line(d, d->edge_t, d->h_conf > 1);
                d->cur_line++;
                sync_taken(d, lp);
                d->missed_hsync = 0;
                if (d->h_conf >= CVBS_H_CONF) { d->hsync_locked = 1; d->h_q = 1.0f; d->p_est = p_clamp(d, d->p_est); }
                field_done |= line_done(d);
                update_fly(d);
            }
        }
        /* Broad V-sync pulse (>= 13.5 us of continuous sync) */
        if (d->sy_int >= d->vsync_d && d->vsync_cooldown == 0)
            field_done |= field_sync(d, ((float)pos - d->line_start) / d->nom_line_samples);
    } else {
        d->sy_int -= 2;
        if (d->sy_int <= 0) {
            d->sy_int = 0;
            d->in_sync = 0;
            d->sync_run = 0;
            if (d->cand_pend) field_done |= h_relock(d);
        }
    }

    /* Flywheel: free-run one line if its sync was lost in noise */
    if (pos >= d->fly_at && (d->sy_int == 0 || d->in_sync || pos >= d->fly_hard)) {
        /* (Not while a sync pulse is still being measured: it may be the late H-sync.)
         * Locked: keep the line phase, so one lost pulse does not shift the picture.
         * Acquiring: restart from here, so the phase slides until an edge is accepted. */
        const float t = (float)pos + 0.5f * (float)(d->dec - 1);
        finish_line(d, d->hsync_locked ? d->line_start + d->p_est : t, 1);
        d->cur_line++;
        d->missed_hsync++;
        d->h_q -= d->h_q * (1.0f / 16.0f);
        /* Locked, but hardly a sync where one is expected for a while: either no signal, or a lock taken in noise.
         * Acquiring again costs nothing in the first case and is the only way out of the second. (Noise alone lands
         * in the window on some 30 % of lines, so the share is judged against 0.4, where the loop has stopped.) */
        d->h_low = d->h_q < 0.4f ? d->h_low + 1 : 0;
        if (d->hsync_locked && d->h_low >= CVBS_H_LOST) {
            h_unlock(d);
            d->missed_hsync = 0;
        }
        if (d->missed_hsync == 10) {
            /* the slicer's level may be wrong for what comes back; the line phase is kept */
            d->sync_thr_locked = 0.0f;
            d->sy_thr_valid = 0;
        }
        if (!d->hsync_locked) d->h_conf = 0;
        field_done |= line_done(d);
        update_fly(d);
    }

    return field_done;
}

/* The slicer threshold is the locked constant below */
static inline int sync_thr_fixed(const fm_cvbs_demod_t *d)
{
    return d->hsync_locked && d->sy_thr_valid && (!d->flywheel || d->missed_hsync < 10);
}

/* Slicer threshold, Q13: 14.5% of the way up from the sync tip; once locked, the measured
 * sync/blanking midpoint (independent of scene brightness) */
static inline int32_t sync_threshold(const fm_cvbs_demod_t *d)
{
    if (sync_thr_fixed(d)) return d->sy_thr_lock;
    int32_t span = d->sy_white - d->sy_sync;
    if (span < d->sy_min_span) span = d->sy_min_span;
    return (d->sy_sync + (int32_t)((int64_t)span * 9503 >> 16)) >> 8;
}

/* Envelope release towards the mean of `cnt` samples whose sum is `sum` */
static inline void sync_release(fm_cvbs_demod_t *d, int32_t sum, int cnt)
{
    if (d->sy_init < 32) return;
    const int64_t s = (int64_t)sum * 256;
    const int64_t es = s - (int64_t)cnt * d->sy_sync;
    if (es > 0) d->sy_sync += (int32_t)(es * d->sy_rel_s >> 20);
    const int64_t ew = s - (int64_t)cnt * d->sy_white;
    if (ew < 0) d->sy_white += (int32_t)(ew * d->sy_rel_w >> 20);
}

/* Envelope attack of one sample */
static inline void sync_attack(const fm_cvbs_demod_t *d, int32_t vs, int32_t *sync, int32_t *white)
{
    int32_t ds = vs * 256 - *sync;
    if (ds < 0) {
        if (ds < -d->sy_clamp) ds = -d->sy_clamp;
        *sync += (int32_t)((int64_t)ds * d->sy_att_s >> 16);
    }
    int32_t dw = vs * 256 - *white;
    if (dw > 0) {
        if (dw > d->sy_clamp) dw = d->sy_clamp;
        *white += (int32_t)((int64_t)dw * d->sy_att_w >> 16);
    }
}

/* One sample of the sync separator outside the idle case. Levels carry 8 fractional bits. */
static inline int sync_sample(fm_cvbs_demod_t *d, int32_t vs, int32_t prev_vs, int pos)
{
    if (d->sy_init < 32) {
        if (d->sy_init == 0) {
            d->sy_sync  = vs * 256;
            d->sy_white = (vs + (int32_t)(0.2f * Q13_F)) * 256;
        } else {
            if (vs * 256 < d->sy_sync)  d->sy_sync  = vs * 256;
            if (vs * 256 > d->sy_white) d->sy_white = vs * 256;
        }
        d->sy_init++;
        return 0;
    }
    sync_attack(d, vs, &d->sy_sync, &d->sy_white);
    const int32_t thr = sync_threshold(d);
    if (vs < thr || d->sy_int != 0 || pos >= d->fly_at) return sync_event(d, vs, prev_vs, thr, pos);
    return 0;
}

/* Run the sync separator over the n samples just appended to vbuf (n a multiple of 16) */
static int process_block(fm_cvbs_demod_t *d, int n)
{
    int16_t mbuf[CVBS_BLOCK + 16], vs[CVBS_BLOCK + 16];
    int16_t *m = mbuf + 3;
    const int dec = d->dec;
    const int base = d->vb_len;
    const int nd = n >> d->dec_log2;

    m[-3] = d->sy_hist[0];
    m[-2] = d->sy_hist[1];
    m[-1] = d->sy_hist[2];
    sync_means(d->vbuf + base, n, dec, m);
    sync_lowpass(m, nd, vs);
    d->sy_hist[0] = m[nd - 3];
    d->sy_hist[1] = m[nd - 2];
    d->sy_hist[2] = m[nd - 1];
    d->vb_len += n;

    /* Most samples are idle: above the slicer threshold, inside the tracked envelope, no
     * pulse being timed, flywheel deadline not reached. Those are skipped in runs of up to
     * 4 groups of 8; the envelope release then runs once on the run's mean. Anything else
     * goes through sync_sample() a group at a time. */
    int fields = 0;
    int32_t prev_vs = d->sy_prev_vs;
    int k = 0;
    while (k < nd) {
        if (d->sy_init >= 32 && d->sy_int == 0) {
            int lim = (d->fly_at - base) >> d->dec_log2;    /* samples below this are before the flywheel deadline */
            if (lim > nd) lim = nd;
            int maxg = (lim - k) >> 3;
            if (maxg > 4) maxg = 4;
            if (maxg > 0) {
                const int32_t thr = sync_threshold(d);
                const int32_t sl = (d->sy_sync + 255) >> 8;
                int32_t sum;
                const int g = sync_idle_run(vs + k, maxg, thr > sl ? thr : sl, d->sy_white >> 8, &sum);
                if (g > 0) {
                    k += 8 * g;
                    prev_vs = vs[k - 1];
                    sync_release(d, sum, 8 * g);
                    if (g == maxg) continue;
                    /* the next group is known not to be idle */
                }
            }
        }
        const int ge = (k + 8 <= nd) ? k + 8 : nd;
        int32_t sum = 0;
        /* Locked, the slicer's level is a constant: a group above it (picture brighter than the white envelope, which
         * stops the idle runs) only moves the envelopes, sample by sample as sync_sample would, without its tests */
        if (d->sy_init >= 32 && d->sy_int == 0 && sync_thr_fixed(d) && base + (ge - 1) * dec < d->fly_at) {
            const int32_t thr = d->sy_thr_lock;
            int above = 1;
            for (int j = k; j < ge; j++) above &= vs[j] >= thr;
            if (above) {
                int32_t ss = d->sy_sync, sw = d->sy_white;
                for (int j = k; j < ge; j++) { sync_attack(d, vs[j], &ss, &sw); sum += vs[j]; }
                d->sy_sync = ss;
                d->sy_white = sw;
                prev_vs = vs[ge - 1];
                sync_release(d, sum, ge - k);
                k = ge;
                continue;
            }
        }
        for (int j = k; j < ge; j++) {
            fields += sync_sample(d, vs[j], prev_vs, base + j * dec);
            prev_vs = vs[j];
            sum += prev_vs;
        }
        sync_release(d, sum, ge - k);
        k = ge;
    }
    d->sy_prev_vs  = prev_vs;
    /* float mirrors of the fixed-point state */
    d->sync_lpf    = (float)prev_vs / Q13_F;
    d->sync_level  = (float)d->sy_sync / d->su_per_rad;
    d->white_level = (float)d->sy_white / d->su_per_rad;
    d->sync_int    = (float)d->sy_int;
    d->line_pos    = (float)d->vb_len - d->line_start;

    /* Keep vbuf from overflowing: drop everything before the current line */
    if (d->vb_len > CVBS_VBUF_N - CVBS_BLOCK - 16) {
        int shift = (int)d->line_start;
        if (shift > d->vb_len) shift = d->vb_len;
        if (shift <= 0) shift = d->vb_len - CVBS_BLOCK;   /* cannot happen: the flywheel caps a line */
        const int keep = d->vb_len - shift;
        for (int i = 0; i < keep; i++) d->vbuf[i] = d->vbuf[shift + i];
        d->vb_len      = keep;
        d->line_start -= (float)shift;
        d->edge_t     -= (float)shift;
        d->last_below -= shift;
        update_fly(d);
    }
    return fields;
}

static int process_any(fm_cvbs_demod_t *d, const int16_t *iq, uint32_t count, uint32_t stride,
                       int dc_i, int dc_q)
{
    int fields = 0;

    if (stride != 2u && stride != 4u) {
        /* unusual layout: repack into interleaved pairs */
        int16_t tmp[2 * CVBS_BLOCK];
        while (count > 0u) {
            const uint32_t m = count < (uint32_t)CVBS_BLOCK ? count : (uint32_t)CVBS_BLOCK;
            for (uint32_t i = 0; i < m; i++) {
                tmp[2u * i]      = iq[(size_t)stride * i];
                tmp[2u * i + 1u] = iq[(size_t)stride * i + 1u];
            }
            fields += process_any(d, tmp, m, 2u, dc_i, dc_q);
            iq    += (size_t)stride * m;
            count -= m;
        }
        return fields;
    }

    /* Samples left over from the previous call are completed to a group of 16 first */
    if (d->pend_n > 0) {
        while (d->pend_n < 16 && count > 0u) {
            d->pend[2 * d->pend_n]     = iq[0];
            d->pend[2 * d->pend_n + 1] = iq[1];
            d->pend_n++;
            iq += stride;
            count--;
        }
        if (d->pend_n < 16) return 0;
        disc_block(d->pend, 2, 16, dc_i, dc_q, d->invert_fm, &d->prev_i, &d->prev_q, d->vbuf + d->vb_len);
        d->pend_n = 0;
        fields += process_block(d, 16);
    }

    /* Whole groups of 16 run straight from the caller's buffer */
    while (count >= 16u) {
        uint32_t n = count & ~15u;
        if (n > (uint32_t)CVBS_BLOCK) n = (uint32_t)CVBS_BLOCK;
        disc_block(iq, (int)stride, (int)n, dc_i, dc_q, d->invert_fm, &d->prev_i, &d->prev_q, d->vbuf + d->vb_len);
        fields += process_block(d, (int)n);
        iq    += (size_t)stride * n;
        count -= n;
    }

    for (; count > 0u; count--, iq += stride) {
        d->pend[2 * d->pend_n]     = iq[0];
        d->pend[2 * d->pend_n + 1] = iq[1];
        d->pend_n++;
    }
    return fields;
}

/* The discriminator output for the sample after a block, when the call has one */
static const int16_t *phase8_ahead(const fm_cvbs_demod_t *d, uint8_t prev, const uint8_t *next, uint32_t left, int16_t *out)
{
    if (left == 0u) return NULL;
    const int16_t k = (int16_t)(d->invert_fm ? -CVBS_PH8_K : CVBS_PH8_K);
    *out = (int16_t)q15mul((int32_t)(int8_t)(uint8_t)(*next - prev) * 256, k);
    return out;
}

#if CVBS_NEON
static inline int16x8_t despike8(int16x8_t prev, int16x8_t cur, int16x8_t next)
{
    const int16x8_t l = vextq_s16(prev, cur, 7), r = vextq_s16(cur, next, 1);
    const int16x8_t diff = vmaxq_s16(vqsubq_s16(cur, vmaxq_s16(l, r)), vqsubq_s16(vminq_s16(l, r), cur));
    return vbslq_s16(vcgtq_s16(diff, vdupq_n_s16(CVBS_SPIKE_Q13)), vhaddq_s16(l, r), cur);
}

static inline int8x16_t phase_deltas(uint8x16_t prev, uint8x16_t cur)
{
    return vreinterpretq_s8_u8(vsubq_u8(cur, vextq_u8(prev, cur, 15)));
}
#endif

/* CVBS_CLICK_IMPULSES. Near the threshold most outliers are the phase of one sample thrown off and back, which the
 * steps show as a pair of opposite signs; a spike filter turns such a pair into one of half the size and the other
 * sign. Here that sample goes midway between its neighbours: with e_n = (d_n+1 - d_n) / 2 where d_n and d_n+1 have
 * opposite signs and are both at least CVBS_IMPULSE, d'_n = d_n + e_n - e_n-1, wrapping as the phase does. Measured on
 * recordings of a weak link (20 MHz, four antennas): about 2.5 dB against the spike filter (FM-CLICKS.md). */
#define CVBS_IMPULSE 24   /* 1/256 turn: 24 to 40 did about as well. Where the picture's own step is larger (bright and
                           dark parts) an impulse may not reverse it and stays; judging the signs against the local
                           frequency instead gained nothing on the recordings. */

static inline int8_t impulse_e(int8_t a, int8_t b)
{
    const int big = (a < 0 ? -a : a) >= CVBS_IMPULSE && (b < 0 ? -b : b) >= CVBS_IMPULSE;
    return ((a ^ b) < 0 && big) ? (int8_t)(((int)b - (int)a) >> 1) : 0;
}

/* n a multiple of 16; `next`, when there is one, is the sample after the block */
static void phase8_impulses(fm_cvbs_demod_t *d, const uint8_t *p, int n, const uint8_t *next, int16_t *out)
{
    const int16_t k = (int16_t)(d->invert_fm ? -CVBS_PH8_K : CVBS_PH8_K);
    const int8_t after = next ? (int8_t)(uint8_t)(*next - p[n - 1]) : 0;
#if CVBS_NEON
    const int16x8_t vk = vdupq_n_s16(k);
    const int8x16_t T = vdupq_n_s8(CVBS_IMPULSE);
    uint8x16_t ph = vld1q_u8(p);
    int8x16_t dl = vreinterpretq_s8_u8(vsubq_u8(ph, vextq_u8(vdupq_n_u8(d->ph_prev), ph, 15)));
    int8x16_t e0 = vsetq_lane_s8(d->imp_e, vdupq_n_s8(0), 15);
    int i = 0;
    /* Two groups a turn while both have the one after them: the in-order A55 overlaps their chains (llvm-mca: 2.6 cycles a
     * sample for a group a turn). The same lanes as below; a step's size test is shared by both of its pairs. */
    uint8x16_t g = vcgeq_s8(vqabsq_s8(dl), T);
    for (; i + 32 < n; i += 32) {
        const int8x16_t dn = vreinterpretq_s8_u8(vsubq_u8(vld1q_u8(p + i + 16), vld1q_u8(p + i + 15)));
        const int8x16_t dm = vreinterpretq_s8_u8(vsubq_u8(vld1q_u8(p + i + 32), vld1q_u8(p + i + 31)));
        const uint8x16_t gn = vcgeq_s8(vqabsq_s8(dn), T), gm = vcgeq_s8(vqabsq_s8(dm), T);
        const int8x16_t d1 = vextq_s8(dl, dn, 1), d2 = vextq_s8(dn, dm, 1);
        const uint8x16_t m1 = vandq_u8(vandq_u8(vcltzq_s8(veorq_s8(dl, d1)), g), vextq_u8(g, gn, 1));
        const uint8x16_t m2 = vandq_u8(vandq_u8(vcltzq_s8(veorq_s8(dn, d2)), gn), vextq_u8(gn, gm, 1));
        const int8x16_t e1 = vandq_s8(vhsubq_s8(d1, dl), vreinterpretq_s8_u8(m1));
        const int8x16_t e2 = vandq_s8(vhsubq_s8(d2, dn), vreinterpretq_s8_u8(m2));
        const int8x16_t o1 = vsubq_s8(vaddq_s8(dl, e1), vextq_s8(e0, e1, 15)), o2 = vsubq_s8(vaddq_s8(dn, e2), vextq_s8(e1, e2, 15));
        vst1q_s16(out + i, vqrdmulhq_s16(vshll_n_s8(vget_low_s8(o1), 8), vk));
        vst1q_s16(out + i + 8, vqrdmulhq_s16(vshll_n_s8(vget_high_s8(o1), 8), vk));
        vst1q_s16(out + i + 16, vqrdmulhq_s16(vshll_n_s8(vget_low_s8(o2), 8), vk));
        vst1q_s16(out + i + 24, vqrdmulhq_s16(vshll_n_s8(vget_high_s8(o2), 8), vk));
        e0 = e2; dl = dm; g = gm;
    }
    if (i) ph = vld1q_u8(p + i);
    for (; i < n; i += 16) {
        int8x16_t dn;
        uint8x16_t nx = ph;
        if (i + 16 < n) { nx = vld1q_u8(p + i + 16); dn = vreinterpretq_s8_u8(vsubq_u8(nx, vextq_u8(ph, nx, 15))); }
        else dn = vsetq_lane_s8(after, vdupq_n_s8(0), 0);
        const int8x16_t d1 = vextq_s8(dl, dn, 1);
        const uint8x16_t opp = vcltzq_s8(veorq_s8(dl, d1));
        const uint8x16_t big = vandq_u8(vcgeq_s8(vqabsq_s8(dl), T), vcgeq_s8(vqabsq_s8(d1), T));
        const int8x16_t e = vandq_s8(vhsubq_s8(d1, dl), vreinterpretq_s8_u8(vandq_u8(opp, big)));
        const int8x16_t o = vsubq_s8(vaddq_s8(dl, e), vextq_s8(e0, e, 15));
        vst1q_s16(out + i, vqrdmulhq_s16(vshll_n_s8(vget_low_s8(o), 8), vk));
        vst1q_s16(out + i + 8, vqrdmulhq_s16(vshll_n_s8(vget_high_s8(o), 8), vk));
        if (i + 16 >= n) d->spk_prev = (int16_t)q15mul((int32_t)vgetq_lane_s8(dl, 15) * 256, k);
        e0 = e; dl = dn; ph = nx;
    }
    d->imp_e = vgetq_lane_s8(e0, 15);
#else
    int8_t e0 = d->imp_e;
    for (int i = 0; i < n; i++) {
        const int8_t a = (int8_t)(uint8_t)(p[i] - (i ? p[i - 1] : d->ph_prev));
        const int8_t b = i + 1 < n ? (int8_t)(uint8_t)(p[i + 1] - p[i]) : after;
        const int8_t e = impulse_e(a, b);
        const int8_t o = (int8_t)(uint8_t)(a + e - e0);
        out[i] = (int16_t)q15mul((int32_t)o * 256, k);
        if (i == n - 1) d->spk_prev = (int16_t)q15mul((int32_t)a * 256, k);
        e0 = e;
    }
    d->imp_e = e0;
#endif
    d->ph_prev = p[n - 1];
    d->spk_have = 1;
}

static void phase8_block(fm_cvbs_demod_t *d, const uint8_t *p, int n, const uint8_t *next, int16_t *out)
{
    if (d->despike == CVBS_CLICK_IMPULSES) { phase8_impulses(d, p, n, next, out); return; }
    d->imp_e = 0;
    int16_t nx;
    const int16_t *ahead = phase8_ahead(d, p[n - 1], next, next != NULL, &nx);
#if CVBS_NEON
    if (d->despike == CVBS_CLICK_SPIKES) {
        const int16x8_t k = vdupq_n_s16(d->invert_fm ? -CVBS_PH8_K : CVBS_PH8_K);
        uint8x16_t phase = vld1q_u8(p);
        int8x16_t dl = phase_deltas(vdupq_n_u8(d->ph_prev), phase);
        int16x8_t a = vqrdmulhq_s16(vshll_n_s8(vget_low_s8(dl), 8), k);
        int16x8_t b = vqrdmulhq_s16(vshll_n_s8(vget_high_s8(dl), 8), k);
        int16x8_t left = vdupq_n_s16(d->spk_have ? d->spk_prev : vgetq_lane_s16(a, 0));
        for (int i = 0; i < n - 16; i += 16) {
            const uint8x16_t cur = vld1q_u8(p + i + 16);
            dl = phase_deltas(phase, cur);
            const int16x8_t right = vqrdmulhq_s16(vshll_n_s8(vget_low_s8(dl), 8), k);
            vst1q_s16(out + i, despike8(left, a, b));
            vst1q_s16(out + i + 8, despike8(a, b, right));
            phase = cur;
            left = b;
            a = right;
            b = vqrdmulhq_s16(vshll_n_s8(vget_high_s8(dl), 8), k);
        }
        d->ph_prev = p[n - 1];
        d->spk_prev = vgetq_lane_s16(b, 7);
        d->spk_have = 1;
        vst1q_s16(out + n - 16, despike8(left, a, b));
        vst1q_s16(out + n - 8, despike8(a, b, vdupq_n_s16(ahead ? *ahead : d->spk_prev)));
        return;
    }
#endif
    disc_phase8(p, n, d->invert_fm, &d->ph_prev, out);
    despike_q13(d, out, n, ahead);
}

int fm_cvbs_process_phase8(fm_cvbs_demod_t *d, const uint8_t *ph, uint32_t count)
{
    int fields = 0;
    /* phase impulses judge a group's last sample by the one after it: a group waits for that sample */
    const uint32_t keep = d->despike == CVBS_CLICK_IMPULSES ? 1u : 0u;

    /* Samples left over from the previous call are completed to a group of 16 first */
    if (d->ph_pend_n > 0) {
        while (d->ph_pend_n < 16 && count > 0u) {
            d->ph_pend[d->ph_pend_n++] = *ph++;
            count--;
        }
        if (d->ph_pend_n < 16 || (keep && count == 0u)) return 0;
        phase8_block(d, d->ph_pend, 16, count ? ph : NULL, d->vbuf + d->vb_len);
        d->ph_pend_n = 0;
        fields += process_block(d, 16);
    }
    while (count >= 16u + keep) {
        uint32_t n = (count - keep) & ~15u;
        if (n > (uint32_t)CVBS_BLOCK) n = (uint32_t)CVBS_BLOCK;
        phase8_block(d, ph, (int)n, count > n ? ph + n : NULL, d->vbuf + d->vb_len);
        fields += process_block(d, (int)n);
        ph    += n;
        count -= n;
    }
    for (; count > 0u; count--) d->ph_pend[d->ph_pend_n++] = *ph++;
    return fields;
}

int fm_cvbs_skip(fm_cvbs_demod_t *d, uint32_t count)
{
    if (count == 0u) return 0;
    int fields = 0;
    /* a locked flywheel predicts the next sync from its own period */
    const double nom = (d->flywheel && d->hsync_locked) ? (double)d->p_est : (double)d->nom_line_samples;
    /* The gap in lines, counted from the start of the line numbered 0 in this field: from
     * p0 to p1 (samples waiting for a full group of 16 belong to the time before it) */
    const double g0 = (double)(d->vb_len + d->ph_pend_n + d->pend_n) - (double)d->line_start;
    double p0 = (double)d->cur_line + g0 / nom;
    double p1 = p0 + (double)count / nom;
    const uint32_t whole = (uint32_t)(p1 - (double)d->cur_line);    /* line starts inside the gap */
    double rem;

    if (count > d->sample_rate_hz / 4u) {
        /* too long for the line phase to be predicted: acquire again */
        h_unlock(d);
        d->missed_hsync = 0;
        d->v_locked = 0;
        d->v_have = 0;
        rem = 0.0;
    } else {
        /* V-sync is detected every half-line-odd field period, a fixed part of a line
         * after the line start: the ones that fell into the gap restart the numbering as a
         * detection would have */
        const double field_lines = (d->flywheel && d->v_locked) ? (double)d->v_len : (d->detected_std == CVBS_STD_PAL) ? 312.5 : 262.5;
        int cool = d->vsync_cooldown - (int)whole;
        /* a locked field ends up to CVBS_V_WIN lines after its predicted sync (line_done): one predicted before the
         * gap may not have ended yet */
        const double late = (d->flywheel && d->v_locked) ? CVBS_V_WIN + 1.0 : 0.0;
        for (;;) {
            const double pv = field_lines + (double)d->vs_frac;
            if (pv < p0 - late || pv >= p1) break;
            const double first = (double)(uint32_t)pv;     /* the line it is detected in becomes line 0 */
            p0 = pv - first;
            p1 -= first;
            d->vs_frac = (float)p0;
            d->frames_completed++;
            fields++;
            cool = 180 - (int)p1;
        }
        /* below 0 after a field sync taken early (field_sync): rounded down, so that rem stays positive */
        d->cur_line = (int)p1 - ((double)(int)p1 > p1 ? 1 : 0);
        rem = (p1 - (double)d->cur_line) * nom;
        d->vsync_cooldown = cool > 0 ? cool : 0;
        if (d->cur_line >= (int)field_lines + 1) {  /* no V-sync for a field already: as the flywheel */
            d->cur_line = 0;
            d->vs_frac = 0.0f;
            d->frames_completed++;
            fields++;
        }
    }
    d->line_ctr += whole;

    /* Restart the buffer `rem` samples into a line. That line's beginning was not
     * received: it is timed but not decoded. */
    int n = (int)rem;
    if ((double)n < rem) n++;
    for (int i = 0; i < n; i++) d->vbuf[i] = 0;
    d->vb_len     = n;
    d->line_start = (float)((double)n - rem);
    d->edge_t     = d->line_start;
    d->gap_line   = 1;
    d->cand_pend  = 0;
    d->pend_n     = 0;
    d->ph_pend_n  = 0;
    d->spk_have   = 0;
    d->imp_e      = 0;
    d->sy_int     = 0;
    d->in_sync    = 0;
    d->sync_run   = 0;
    d->line_pos   = (float)rem;
    /* the subcarrier reference does not survive the gap: the next burst starts it again */
    d->lo_rot_c = 1.0f;
    d->lo_rot_s = 0.0f;
    d->burst_prev_valid = 0;
    d->pal_prev_valid = 0;
    d->kb_amp = 0.0f;
    update_fly(d);
    return fields;
}

int fm_cvbs_process_i16(fm_cvbs_demod_t *d, const int16_t *iq, uint32_t count)
{
    return process_any(d, iq, count, 2u, 0, 0);
}

int fm_cvbs_process_i16_strided(fm_cvbs_demod_t *d, const int16_t *iq, uint32_t count,
                                uint32_t stride_i16, int32_t dc_i, int32_t dc_q)
{
    if (stride_i16 < 2u) stride_i16 = 2u;
    return process_any(d, iq, count, stride_i16, sat16(dc_i), sat16(dc_q));
}

int fm_cvbs_field(const fm_cvbs_demod_t *d, int32_t *ago, float *period)
{
    if (!d->flywheel || !d->hsync_locked || !d->v_locked) return 0;
    *ago = (int32_t)((float)(d->ph_pend_n + d->vb_len) - d->line_start + (float)d->cur_line * d->p_est);
    *period = d->v_len * d->p_est;
    return 1;
}
