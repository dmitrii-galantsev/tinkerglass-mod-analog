// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * cp_mrc4.h: integer-only 4-antenna maximal-ratio combining, 8-bit I/Q in and out.
 *
 * Shared between the Sparrow2 CP Cortex-M7 hook (hook/cp_hook.c, -nostdlib -mfloat-abi=soft)
 * and the host unit test (test/cp_mrc4_test.c). The goggles filter the result and take its phase
 * (view/iqlp.c): the channel filter only helps before the phase, and 7 taps do not fit in here.
 */
#ifndef TG_ANALOG_CP_MRC4_H
#define TG_ANALOG_CP_MRC4_H

#ifndef IQP_NO_STDINT
#include <stdint.h>
#endif
#include "../view/iq_pack.h"

#ifndef CP_W_BLOCK
/* samples with weights of their own, as a frame of the goggles' combining (mrc4.c): with one set for 4 frames moving
 * antennas lost 2 to 6 dB against it (simulated) */
#define CP_W_BLOCK 4096u
#endif
#define CP_W_STEP  32u                  /* the weights come from every 32nd sample */
#define CP_W_SUM 252                    /* sum of |W| at most */
/* What a call's samples mean for the weights: each block has its own; the last block's again, for samples with a look at another
 * antenna in them; a new start, where an antenna has been changed for another (headband.h) */
#define CP_W_SMOOTH 0u
#define CP_W_KEEP   1u
#define CP_W_FRESH  2u
#define CP_W_LEAST 2730u                /* noise of rounding to whole steps alone, 1/6 step^2 */
#define CP_W_BURST  48u                 /* so many blocks (0.13 ms each) far above the last ones are a burst, more are the signal: Wi-Fi
                                         * sends for 5.5 ms at a time at most, routers' beacons here for 0.4 and 2.4 */

/* What the weights are made of, from every 32nd sample: each antenna's power and 4th moment, its correlation with the signal
 * combined by the last weights, and that signal's power */
typedef struct {
    uint64_t q[4], y;
    uint32_t p[4], n;
    int32_t cr[4], ci[4];
} cp_sums_t;

/* Powers here are of samples in quarters of a step, times 1024 */
typedef struct {
    cp_sums_t t;                        /* of the block at hand */
    int32_t p[4];                       /* each antenna's power, smoothed: for the HUD and headband.h */
    uint32_t N[4];                      /* its noise, over some 64 blocks */
    uint32_t use[4];                    /* its noise as this block's weights take it */
    uint32_t S[4], last[4];             /* its signal, and its power, in the last block without a burst */
    int32_t cr[4], ci[4];               /* that block's correlation with the combined signal, 15 bits */
    uint32_t snr;                       /* of the combined signal, times 256 */
    uint32_t age, burst;                /* blocks since the start; of the burst so far */
    int32_t ref;                        /* the antenna whose phase the output began with */
    int32_t have;
    int8_t  W[8];                       /* cached MRC weights */
    int32_t b[2];                       /* cached DC bias */
    uint32_t how;                       /* CP_W_*, the caller's */
} cp_mrc4_t;

static inline void cp_mrc4_reset(cp_mrc4_t *m)
{
    for (int i = 0; i < 4; i++) m->p[i] = 0;
    m->ref = 0; m->have = 0;
    for (int i = 0; i < 8; i++) m->W[i] = 0;
    m->b[0] = m->b[1] = 0;
    m->how = CP_W_SMOOTH;
}

#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
static inline __attribute__((always_inline)) uint32_t cp_shadd8(uint32_t a, uint32_t b)
{ uint32_t r; __asm__("shadd8 %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r; }
static inline __attribute__((always_inline)) uint32_t cp_sxtb16(uint32_t x)
{ uint32_t r; __asm__("sxtb16 %0, %1" : "=r"(r) : "r"(x)); return r; }
static inline __attribute__((always_inline)) uint32_t cp_sxtb16_r8(uint32_t x)
{ uint32_t r; __asm__("sxtb16 %0, %1, ror #8" : "=r"(r) : "r"(x)); return r; }
static inline __attribute__((always_inline)) int32_t cp_smlad(uint32_t a, uint32_t b, int32_t acc)
{ int32_t r; __asm__("smlad %0, %1, %2, %3" : "=r"(r) : "r"(a), "r"(b), "r"(acc)); return r; }
static inline __attribute__((always_inline)) uint32_t cp_uadd16(uint32_t a, uint32_t b)
{ uint32_t r; __asm__("uadd16 %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r; }
static inline __attribute__((always_inline)) int32_t cp_smuad(uint32_t a, uint32_t b)
{ int32_t r; __asm__("smuad %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r; }
static inline __attribute__((always_inline)) int32_t cp_smlsdx(uint32_t a, uint32_t b, int32_t acc)
{ int32_t r; __asm__("smlsdx %0, %1, %2, %3" : "=r"(r) : "r"(a), "r"(b), "r"(acc)); return r; }
static inline __attribute__((always_inline)) void cp_pld(const void *p)
{ __asm__ volatile("pld [%0, #256]" :: "r"(p)); }
#else
static inline uint32_t cp_shadd8(uint32_t a, uint32_t b)
{
    uint32_t r = 0u;
    for (uint32_t j = 0; j < 4u; j++) {
        const int32_t x = (int8_t)(a >> (8u * j));
        const int32_t y = (int8_t)(b >> (8u * j));
        r |= ((uint32_t)((x + y) >> 1) & 0xffu) << (8u * j);
    }
    return r;
}
/* two 16-bit halves in a word, as the instructions of these names take them */
#define CP_LO(x) ((int32_t)(int16_t)(x))
#define CP_HI(x) ((int32_t)(int16_t)((x) >> 16))
static inline uint32_t cp_two(int32_t lo, int32_t hi) { return ((uint32_t)lo & 0xffffu) | (uint32_t)hi << 16; }
static inline uint32_t cp_sxtb16(uint32_t x) { return cp_two((int8_t)x, (int8_t)(x >> 16)); }
static inline uint32_t cp_sxtb16_r8(uint32_t x) { return cp_two((int8_t)(x >> 8), (int8_t)(x >> 24)); }
static inline uint32_t cp_uadd16(uint32_t a, uint32_t b) { return cp_two(CP_LO(a) + CP_LO(b), CP_HI(a) + CP_HI(b)); }
static inline int32_t cp_smlad(uint32_t a, uint32_t b, int32_t acc) { return acc + CP_LO(a) * CP_LO(b) + CP_HI(a) * CP_HI(b); }
static inline int32_t cp_smuad(uint32_t a, uint32_t b) { return cp_smlad(a, b, 0); }
static inline int32_t cp_smlsdx(uint32_t a, uint32_t b, int32_t acc) { return acc + CP_LO(a) * CP_HI(b) - CP_HI(a) * CP_LO(b); }
static inline void cp_pld(const void *p) { (void)p; }
static inline uint8_t cp_byte(int32_t y) { y >>= 8; return (uint8_t)(y > 127 ? 127 : y < -128 ? -128 : y); }
#endif

#ifdef __clang__
#define CP_MINSIZE __attribute__((noinline, minsize))
#else
#define CP_MINSIZE
#endif

/* The hook runs on its core's idle task's stack: 404 bytes in all are known to be there, 700 stopped the core (Goggles 3,
 * 2026-12-22), and its other memory costs many cycles an access. So three steps one after the other, none deeper than
 * mod.json's -Wframe-larger-than lets it be */
static __attribute__((noinline)) void cp_mrc4_sums(cp_sums_t *t, const int8_t W[8], const uint32_t *x, uint32_t n, uint32_t stride, uint32_t dc)
{
    struct { uint64_t q; uint32_t p; int32_t cr, ci; } s[4];
    uint64_t y2 = 0;
#define CP_HALVES(a, b) (((uint32_t)W[a] & 0xffffu) | (uint32_t)W[b] << 16)
    const uint32_t r01 = CP_HALVES(0, 2), i01 = CP_HALVES(1, 3), r23 = CP_HALVES(4, 6), i23 = CP_HALVES(5, 7), dc2 = dc | dc << 16, step = CP_W_STEP * stride;
    for (int a = 0; a < 4; a++) { s[a].q = 0; s[a].p = 0; s[a].cr = 0; s[a].ci = 0; }
    for (const uint32_t *const end = x + n * stride; x < end; x += step) {
        uint32_t u = x[0], v = x[1];
        cp_pld(x + step - 64);
        cp_pld(x + 2u * step - 64);
        if (stride == 4u) { u = cp_shadd8(u, x[2]); v = cp_shadd8(v, x[3]); }
        /* in quarters of a step, the bias taken out: on a weak signal it would look like one that all four have in common */
#define CP_QUARTERS(v) (v = cp_uadd16(v, v), v = cp_uadd16(v, v), v = cp_uadd16(v, dc2))
        uint32_t I0 = cp_sxtb16(u), Q0 = cp_sxtb16_r8(u), I2 = cp_sxtb16(v), Q2 = cp_sxtb16_r8(v);
        CP_QUARTERS(I0); CP_QUARTERS(Q0); CP_QUARTERS(I2); CP_QUARTERS(Q2);
        /* the last weights' sum: a 16th, 128 products with a sample then fit 32 bits */
        const int32_t yi = (cp_smlad(I2, r23, cp_smuad(I0, r01)) - cp_smlad(Q2, i23, cp_smuad(Q0, i01))) >> 4;
        const int32_t yq = cp_smlad(I2, i23, cp_smlad(I0, i01, cp_smlad(Q2, r23, cp_smuad(Q0, r01)))) >> 4;
        const uint32_t y = ((uint32_t)yi & 0xffffu) | (uint32_t)yq << 16;
        y2 += (uint32_t)cp_smuad(y, y);
#define CP_ONE(a, z) do { const uint32_t iq = z, e = (uint32_t)cp_smuad(iq, iq); s[a].p += e; s[a].q += (uint64_t)e * e; \
        s[a].cr = cp_smlad(iq, y, s[a].cr); s[a].ci = cp_smlsdx(iq, y, s[a].ci); } while (0)
        CP_ONE(0, (I0 & 0xffffu) | Q0 << 16);
        CP_ONE(1, I0 >> 16 | (Q0 & 0xffff0000u));
        CP_ONE(2, (I2 & 0xffffu) | Q2 << 16);
        CP_ONE(3, I2 >> 16 | (Q2 & 0xffff0000u));
    }
    for (int a = 0; a < 4; a++) { t->p[a] = s[a].p; t->q[a] = s[a].q; t->cr[a] = s[a].cr; t->ci[a] = -s[a].ci; }
    t->n = (n + CP_W_STEP - 1u) / CP_W_STEP; t->y = y2;
}

static inline uint32_t cp_bits(uint32_t x) { return x ? 32u - (uint32_t)__builtin_clz(x) : 0u; }
static inline uint32_t cp_abs(int32_t x) { return (uint32_t)(x < 0 ? -x : x); }
/* x * 2^n, 32 bits at most; without the compiler's 64-bit shifts, which the hook has no library for */
static CP_MINSIZE uint32_t cp_shift(uint64_t x, int32_t n)
{
    const uint32_t hi = (uint32_t)(x >> 32), lo = (uint32_t)x;
    if (n >= 0) return hi || (lo && cp_bits(lo) + (uint32_t)n > 32u) ? ~0u : n > 31 ? 0u : lo << n;
    const uint32_t k = (uint32_t)-n;
    if (k >= 32u) return k > 63u ? 0u : hi >> (k - 32u);
    return hi >> k ? ~0u : lo >> k | hi << (32u - k);
}

/* A stream's start: W is one antenna, the last one or, by the powers just summed, one with more than twice its power. 1 if it was
 * that one already */
static CP_MINSIZE int cp_mrc4_first(cp_mrc4_t *m, int summed)
{
    int best = m->ref;
    if (summed) {
        uint32_t least = ~0u;
        for (int a = 0; a < 4; a++) {
            if (m->t.p[a] > m->t.p[best]) best = a;
            m->last[a] = (uint32_t)(((uint64_t)m->t.p[a] * (65536u / m->t.n)) >> 6);
            if (m->last[a] < least) least = m->last[a];
        }
        /* no antenna's noise is over its power; each its own power would weigh the strongest antenna least */
        for (int a = 0; a < 4; a++) m->N[a] = least | 1u;
        if (m->t.p[best] <= 2u * m->t.p[m->ref]) best = m->ref;
    }
    for (int j = 0; j < 8; j++) m->W[j] = 0;
    m->W[2 * best] = 127;
    m->snr = 256u; m->age = 0u; m->burst = 0u;
    const int same = summed && best == m->ref;
    m->ref = best;
    return same;
}

/* One antenna's signal and noise in the block: what is common with the combined signal is signal */
static CP_MINSIZE void cp_mrc4_antenna(cp_mrc4_t *m, int a, uint32_t p, uint32_t cs, uint32_t ys)
{
    const cp_sums_t *const t = &m->t;
    const uint32_t rn = 65536u / t->n;
    const int32_t cr = t->cr[a] >> cs, ci = t->ci[a] >> cs;
    m->cr[a] = cr; m->ci[a] = ci;
    /* |c|^2 / |y|^2, less what chance and its own noise in y add to that */
    uint32_t S = cp_shift((uint64_t)(((uint32_t)cr * (uint32_t)cr + (uint32_t)ci * (uint32_t)ci) / (cp_shift(t->y, -(int32_t)ys) | 1u)) * rn, (int32_t)(2u * cs - ys) - 6);
    if (S > p) S = p;
    const uint32_t chance = p / t->n;
    S = S > chance ? S - chance : 0u;
    S -= (uint32_t)(((uint64_t)S * ((65536u * 256u) / (m->snr + 256u))) >> 16);
    /* and more exactly where there is much of it: FM has a constant envelope, noise has not. With p2, p4 the mean 2nd and
     * 4th powers of |x|, S = sqrt(2 p2^2 - p4), by Newton's steps from the first estimate */
    const uint32_t e = cp_bits(p) > 15u ? cp_bits(p) - 15u : 0u, pe = p >> e;
    uint32_t se = S >> e;
    if (se > pe / 4u) {
        const uint32_t q = cp_shift(t->q[a] * rn, 4 - 2 * (int32_t)e), d = 2u * pe * pe > q ? 2u * pe * pe - q : 0u;
        for (uint32_t i = se > pe / 2u ? 2u : 1u; i; i--) se = (se + d / se + 1u) / 2u;
        if (se > pe) se = pe;
        S = se << e;
    }
    const uint32_t least = (p >> 12) + CP_W_LEAST, was = m->N[a], k = m->age >> 3 < 5u ? 1u + (m->age >> 3) : 6u;
    uint32_t now = p > S + least ? p - S : least;
    /* one odd block moves it by little */
    if (m->age >= 16u && now > 4u * was) now = 4u * was;
    now = (uint32_t)((int32_t)was + ((int32_t)(now - was) >> k));
    if (now < CP_W_LEAST) now = CP_W_LEAST;
    m->N[a] = m->use[a] = now;
    m->S[a] = S; m->last[a] = p;
}

/* Signal and noise of the block. Each antenna is to count by its own signal over its own noise: the noise differs by 3 to
 * 5 dB between the Goggles 3's antennas, and by place and channel (measured 2026-12-22). WEIGHTS.md has the method */
static CP_MINSIZE void cp_mrc4_judge(cp_mrc4_t *m)
{
    uint32_t p[4], up = 0u, down = 0u, top = 0u, most = 0u;
    for (int a = 0; a < 4; a++) if (m->last[a] > most) most = m->last[a];
    for (int a = 0; a < 4; a++) {
        p[a] = (uint32_t)(((uint64_t)m->t.p[a] * (65536u / m->t.n)) >> 6);
        if (p[a] / 4u > most) up++;
        if (p[a] / 2u < m->last[a]) down++;
        top |= cp_abs(m->t.cr[a]) | cp_abs(m->t.ci[a]);
        const int32_t now = (int32_t)(p[a] >> 9);
        m->p[a] = m->age ? m->p[a] + ((now - m->p[a]) >> 2) : now;
    }
    /* Far more power on one antenna than the strongest had, and not on every one: a burst of something else (Wi-Fi), unless it
     * stays. The signal is taken to be as before it, and what the antennas have on top of it is noise */
    if (up && down && m->burst < CP_W_BURST) {
        m->burst++;
        for (int a = 0; a < 4; a++) { const uint32_t over = p[a] > m->S[a] ? p[a] - m->S[a] : 0u; m->use[a] = over > m->N[a] ? over : m->N[a]; }
        return;
    }
    if (m->burst >= CP_W_BURST) m->age = 0u;
    m->burst = 0u;
    const uint32_t yh = (uint32_t)(m->t.y >> 32), yb = yh ? 32u + cp_bits(yh) : cp_bits((uint32_t)m->t.y);
    for (int a = 0; a < 4; a++) cp_mrc4_antenna(m, a, p[a], cp_bits(top) > 15u ? cp_bits(top) - 15u : 0u, yb > 16u ? yb - 16u : 0u);
    uint32_t snr = 0u;
    for (int a = 0; a < 4; a++) snr += m->S[a] / ((m->N[a] >> 8) + 1u);
    m->snr = snr < 64u ? 64u : snr > 65535u ? 65535u : snr;
    m->age++;
}

/* W[8] (sum |W| <= CP_W_SUM) in proportion to conj(cr + j ci) / noise: the best sum of four antennas; and its DC bias */
static CP_MINSIZE void cp_mrc4_scale(cp_mrc4_t *m, uint32_t dc)
{
    int8_t *const W = m->W;
    uint32_t least = m->use[0];
    for (int a = 1; a < 4; a++) if (m->use[a] < least) least = m->use[a];
    const uint32_t sh = cp_bits(least) > 16u ? cp_bits(least) - 16u : 0u;
    int32_t w[8], sum = 0, top = 0;
    for (int a = 0; a < 4; a++) {
        const int32_t r = (int32_t)(((least >> sh) << 15) / (m->use[a] >> sh));
        w[2 * a] = (m->cr[a] * r) >> 15; w[2 * a + 1] = -((m->ci[a] * r) >> 15);
    }
    for (int j = 0; j < 8; j++) { const int32_t v = (int32_t)cp_abs(w[j]); sum += v; if (v > top) top = v; }
    if (!top) {
        for (int j = 0; j < 8; j++) W[j] = 0;
        W[2 * m->ref] = 127;
    } else {
        const uint32_t s_sum = ((uint32_t)CP_W_SUM << 14) / (uint32_t)sum, s_top = (127u << 14) / (uint32_t)top;
        const int32_t g = (int32_t)(s_sum < s_top ? s_sum : s_top);
        for (int j = 0; j < 8; j++) w[j] = (w[j] * g + (w[j] >= 0 ? 8192 : -8192)) / 16384;
        /* rounding can add up to 4 over the budget: taken off the largest, or the sum may wrap */
        for (;;) {
            uint32_t s = 0, big = 0;
            for (uint32_t j = 0; j < 8u; j++) { s += cp_abs(w[j]); if (cp_abs(w[j]) > cp_abs(w[big])) big = j; }
            if (s <= CP_W_SUM) break;
            w[big] += w[big] > 0 ? -1 : 1;
        }
        for (int j = 0; j < 8; j++) W[j] = (int8_t)w[j];
    }
    int32_t br = 0, bi = 0;
    for (int a = 0; a < 4; a++) { br += W[2 * a] - W[2 * a + 1]; bi += W[2 * a] + W[2 * a + 1]; }
    m->b[0] = (br * (int32_t)dc) >> 2;
    m->b[1] = (bi * (int32_t)dc) >> 2;
}

/* A block's weights and DC bias into m->W and m->b */
static inline void cp_mrc4_weights(cp_mrc4_t *m, const uint32_t *src, uint32_t n, uint32_t stride, uint32_t dc)
{
    /* a start takes them twice: against the strongest antenna, then against the sum */
    int times = m->have ? 1 : 2;
    if (!m->have) {
        (void)cp_mrc4_first(m, 0);
        do cp_mrc4_sums(&m->t, m->W, src, n, stride, dc); while (!cp_mrc4_first(m, 1));
        m->have = 1;
    }
    while (times--) {
        cp_mrc4_sums(&m->t, m->W, src, n, stride, dc);
        cp_mrc4_judge(m);
        cp_mrc4_scale(m, dc);
    }
}

#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
/* Zero-spill Thumb-2 Cortex-M7 DSP inner loop. 30.1 cycles/sample at 20 MHz (stride 4) with the weights, the peak scan and the handshake, measured. */
typedef struct {
    uint32_t w[4];      /* wr01, wi01, wr23, wi23 */
    int32_t  b[2];      /* DC bias and rounding b0, b1 */
} cp_mrc4_ctx_t;

#define CP_MRC4_DOT                                                                         \
    "ldrd    r12, r14, [sp, #0]\n\t"            /* yi = b0, yq = b1 */                      \
    "sxtb16  r10, r8\n\t"                       /* i01 (fills ldrd shadow) */               \
    "sxtb16  r11, r8,  ror #8\n\t"              /* q01 */                                   \
    "smlad   r12, r10, r4, r12\n\t"             /* yi += i01.wr01 */                        \
    "smlad   r14, r11, r4, r14\n\t"             /* yq += q01.wr01 */                        \
    "smlad   r14, r10, r5, r14\n\t"             /* yq += i01.wi01 */                        \
    "smuad   r10, r11, r5\n\t"                  /* tmp = q01.wi01 */                        \
    "sxtb16  r8,  r9\n\t"                       /* i23 (fills smuad shadow) */              \
    "sxtb16  r11, r9,  ror #8\n\t"              /* q23 (fills smuad shadow) */              \
    "sub     r12, r12, r10\n\t"                 /* yi -= tmp */                             \
    "smlad   r12, r8,  r6, r12\n\t"             /* yi += i23.wr23 */                        \
    "smlad   r14, r11, r6, r14\n\t"             /* yq += q23.wr23 */                        \
    "smlad   r14, r8,  r7, r14\n\t"             /* yq += i23.wi23 */                        \
    "smuad   r10, r11, r7\n\t"                  /* tmp2 = q23.wi23 */

/* The sum's bits 8 up, clipped to a byte each (the weights carry `up`).
 * ssat r14 does not depend on r10, so it runs in the smuad latency shadow instead of a nop. */
#define CP_MRC4_SAMPLE                                                                      \
    CP_MRC4_DOT                                                                             \
    "ssat    r14, #8, r14, asr #8\n\t"          /* independent of r10: hides smuad stall */ \
    "sub     r12, r12, r10\n\t"                 /* yi -= tmp2 */                            \
    "ssat    r12, #8, r12, asr #8\n\t"                                                      \
    "bfi     r12, r14, #8, #8\n\t"                                                          \
    "strh    r12, [r1], #2\n\t"

__attribute__((noinline, naked))
static void cp_mrc4_asm(const uint32_t *src, uint8_t *dst, uint8_t *end, const cp_mrc4_ctx_t *ctx,
                        uint32_t stride4)
{
    __asm__ volatile(
        "push    {r4-r11, lr}\n\t"
        "ldr     r14, [sp, #36]\n\t"            /* stride4 */
        "ldmia   r3, {r4, r5, r6, r7, r8, r9}\n\t" /* wr01, wi01, wr23, wi23, b0, b1 */
        "push    {r8, r9}\n\t"                  /* [sp, #0] = b0, [sp, #4] = b1 */
        "cmp     r1,  r2\n\t"
        "bhs     9f\n\t"
        "cmp     r14, #0\n\t"
        "beq     2f\n\t"
        /* stride == 4 (20 MHz: 4x unrolled = 2 cache lines / iter, tail loop for remaining samples) */
        "1:\n\t"
        "sub     r14, r2,  r1\n\t"
        "cmp     r14, #8\n\t"
        "blo     3f\n\t"
        "pld     [r0, #1024]\n\t"
        "ldmia   r0!, {r8, r9, r10, r11}\n\t"
        "shadd8  r8,  r8,  r10\n\t"
        "shadd8  r9,  r9,  r11\n\t"
        CP_MRC4_SAMPLE
        "ldmia   r0!, {r8, r9, r10, r11}\n\t"
        "shadd8  r8,  r8,  r10\n\t"
        "shadd8  r9,  r9,  r11\n\t"
        CP_MRC4_SAMPLE
        "pld     [r0, #1024]\n\t"
        "ldmia   r0!, {r8, r9, r10, r11}\n\t"
        "shadd8  r8,  r8,  r10\n\t"
        "shadd8  r9,  r9,  r11\n\t"
        CP_MRC4_SAMPLE
        "ldmia   r0!, {r8, r9, r10, r11}\n\t"
        "shadd8  r8,  r8,  r10\n\t"
        "shadd8  r9,  r9,  r11\n\t"
        CP_MRC4_SAMPLE
        "b       1b\n\t"
        "3:\n\t"
        "cmp     r1,  r2\n\t"
        "bhs     9f\n\t"
        "ldmia   r0!, {r8, r9, r10, r11}\n\t"
        "shadd8  r8,  r8,  r10\n\t"
        "shadd8  r9,  r9,  r11\n\t"
        CP_MRC4_SAMPLE
        "b       3b\n\t"
        /* stride == 2 (10 MHz: 2x unrolled) */
        "2:\n\t"
        "pld     [r0, #512]\n\t"
        "ldmia   r0!, {r8, r9}\n\t"
        CP_MRC4_SAMPLE
        "cmp     r1,  r2\n\t"
        "bhs     9f\n\t"
        "ldmia   r0!, {r8, r9}\n\t"
        CP_MRC4_SAMPLE
        "cmp     r1,  r2\n\t"
        "blo     2b\n\t"
        "9:\n\t"
        "add     sp,  sp,  #8\n\t"
        "pop     {r4-r11, pc}\n\t"
    );
}
#endif

/* n samples with one set of weights, 2n bytes of [I Q]. Zero-spill Cortex-M7 Thumb-2 DSP SIMD when available. */
static inline void cp_mrc4_block(const cp_mrc4_t *m, const uint32_t *src, uint32_t n, uint32_t stride, uint32_t up, uint8_t *dst)
{
    const int8_t *const W = m->W;
    const int32_t g = 1 << up, b0 = m->b[0] * g + 128, b1 = m->b[1] * g + 128;
#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
#define CP_PAIR(a, b) ((uint32_t)(uint16_t)(W[a] * g) | ((uint32_t)(uint16_t)(W[b] * g) << 16))
    const cp_mrc4_ctx_t ctx = { .w = { CP_PAIR(0, 2), CP_PAIR(1, 3), CP_PAIR(4, 6), CP_PAIR(5, 7) }, .b = { b0, b1 } };
    cp_mrc4_asm(src, dst, dst + 2u * n, &ctx, stride == 4u ? 1u : 0u);
#else
    const int32_t w0r = W[0], w0i = W[1], w1r = W[2], w1i = W[3];
    const int32_t w2r = W[4], w2i = W[5], w3r = W[6], w3i = W[7];
    for (uint32_t k = 0; k < n; k++) {
        const uint32_t *x = src + k * stride;
        uint32_t u0 = x[0], u1 = x[1];
        if (stride == 4u) {
            u0 = cp_shadd8(u0, x[2]);
            u1 = cp_shadd8(u1, x[3]);
        }
        const int32_t x0i = (int8_t)u0,       x0q = (int8_t)(u0 >> 8);
        const int32_t x1i = (int8_t)(u0 >> 16), x1q = (int8_t)(u0 >> 24);
        const int32_t x2i = (int8_t)u1,       x2q = (int8_t)(u1 >> 8);
        const int32_t x3i = (int8_t)(u1 >> 16), x3q = (int8_t)(u1 >> 24);

        const int32_t yi = b0 + g * (w0r * x0i - w0i * x0q + w1r * x1i - w1i * x1q
                              + w2r * x2i - w2i * x2q + w3r * x3i - w3i * x3q);
        const int32_t yq = b1 + g * (w0r * x0q + w0i * x0i + w1r * x1q + w1i * x1i
                              + w2r * x2q + w2i * x2i + w3r * x3q + w3i * x3i);

        dst[2u * k] = cp_byte(yi);
        dst[2u * k + 1u] = cp_byte(yq);
    }
#endif
}

/* Combines n samples of 4-antenna 8-bit I/Q from `src` (stride 2 or 4 words) into 2n bytes of [I Q] at `dst`: every
 * CP_W_BLOCK samples with weights of their own. Returns the samples' peak, scanned in a separate sparse pass. */
static inline uint32_t cp_mrc4_run(cp_mrc4_t *m, const uint32_t *src, uint32_t n, uint32_t stride,
                                   uint32_t dc, uint32_t up, uint32_t fg_top4,
                                   uint8_t *dst,
                                   uint32_t *out_full, uint32_t *out_looked)
{
    /* Sparse fastgain peak scan (every 32nd sample, as the AP does for IQ8X4, kept out of the hot sample loop) */
    uint32_t pk = 0u, full = 0u, looked = 0u;
    for (uint32_t k = 0; k < n; k += 32u) {
        const uint32_t *x = src + k * stride;
        const uint32_t u0 = x[0], u1 = x[1];
        for (uint32_t j = 0; j < 4u; j++) {
            const int32_t vx = (int8_t)(u0 >> (8u * j));
            const int32_t vy = (int8_t)(u1 >> (8u * j));
            const uint32_t ax = (uint32_t)(vx < 0 ? -vx : vx);
            const uint32_t ay = (uint32_t)(vy < 0 ? -vy : vy);
            if (ax > pk) pk = ax;
            if (ay > pk) pk = ay;
            full += (ax >= fg_top4) + (ay >= fg_top4);
        }
        looked += 8u;
    }

    for (uint32_t at = 0u; at < n; at += CP_W_BLOCK) {
        const uint32_t len = n - at < CP_W_BLOCK ? n - at : CP_W_BLOCK;
        if (m->how == CP_W_FRESH) m->have = 0;
        if (m->how != CP_W_KEEP || !m->have) cp_mrc4_weights(m, src + at * stride, len, stride, dc);
        cp_mrc4_block(m, src + at * stride, len, stride, up, dst + 2u * at);
    }

    if (out_full) *out_full = full;
    if (out_looked) *out_looked = looked;
    return pk << 4;
}

#endif /* TG_ANALOG_CP_MRC4_H */
