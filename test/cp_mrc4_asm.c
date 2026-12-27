// SPDX-License-Identifier: AGPL-3.0-or-later
/* The CP's combining loop (hook/cp_mrc4.h, ARM assembly, the code that runs in the radio) against the same arithmetic in
 * plain C: both strides, every `up`, odd lengths, inputs over the whole range, nothing written past the end. Built for ARM
 * without a C library and run in qemu-arm: exit code 0 when every byte agrees. */
#include <stdint.h>
#include <stddef.h>
#include "../hook/cp_mrc4.h"

#if !defined(__ARM_FEATURE_DSP) || !__ARM_FEATURE_DSP
#error "this build has not got the assembly"
#endif

#define N 515
static uint32_t x = 88172645u;
static uint32_t rnd(void) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; return x; }
void *memset(void *d, int c, size_t n) { uint8_t *p = d; while (n--) *p++ = (uint8_t)c; return d; }
void *memcpy(void *d, const void *s, size_t n) { uint8_t *p = d; const uint8_t *q = s; while (n--) *p++ = *q++; return d; }
static int part(const uint32_t *s, uint32_t stride, int j)        /* I or Q number j of a sample */
{
    const int a = (int8_t)(s[j / 4] >> (8 * (j & 3)));
    return stride == 4u ? (a + (int8_t)(s[2 + j / 4] >> (8 * (j & 3)))) >> 1 : a;
}
static uint8_t byte(int32_t y) { y >>= 8; return (uint8_t)(y > 127 ? 127 : y < -128 ? -128 : y); }
static void sys_exit(int code) { register int r0 __asm__("r0") = code; register int r7 __asm__("r7") = 1; __asm__ volatile("svc 0" :: "r"(r0), "r"(r7)); }
/* What the weights are made of, in plain C, against the loop with the core's packed instructions */
static uint32_t sums(const cp_mrc4_t *m, const uint32_t *s, uint32_t n, uint32_t stride, int dc)
{
    cp_sums_t t;
    uint64_t q[4] = { 0 }, y2 = 0;
    uint32_t p[4] = { 0 }, cnt = 0, bad = 0;
    int32_t cr[4] = { 0 }, ci[4] = { 0 };
    for (uint32_t k = 0; k < n; k += CP_W_STEP, cnt++) {
        int32_t v[8], yi = 0, yq = 0;
        for (int j = 0; j < 8; j++) v[j] = 4 * part(s + stride * k, stride, j) + dc;
        for (int a = 0; a < 4; a++) { yi += m->W[2 * a] * v[2 * a] - m->W[2 * a + 1] * v[2 * a + 1]; yq += m->W[2 * a] * v[2 * a + 1] + m->W[2 * a + 1] * v[2 * a]; }
        yi >>= 4; yq >>= 4;
        y2 += (uint32_t)(yi * yi + yq * yq);
        for (int a = 0; a < 4; a++) {
            const uint32_t e = (uint32_t)(v[2 * a] * v[2 * a] + v[2 * a + 1] * v[2 * a + 1]);
            p[a] += e; q[a] += (uint64_t)e * e; cr[a] += v[2 * a] * yi + v[2 * a + 1] * yq; ci[a] += v[2 * a + 1] * yi - v[2 * a] * yq;
        }
    }
    cp_mrc4_sums(&t, m->W, s, n, stride, (uint32_t)dc);
    for (int a = 0; a < 4; a++) bad += t.p[a] != p[a] || t.q[a] != q[a] || t.cr[a] != cr[a] || t.ci[a] != ci[a];
    return bad + (t.n != cnt) + (t.y != y2);
}
int main(void)
{
    static uint32_t ring[4 * N];
    static uint8_t out[2 * N + 8];
    uint32_t bad = 0;
    cp_mrc4_t m;
    cp_mrc4_reset(&m);
    for (uint32_t t = 0; t < 3000u; t++) {
        const uint32_t stride = (t & 1u) ? 4u : 2u, up = (t >> 1) & 3u, n = 1u + rnd() % N, shift = rnd() % 8u, at = 2u * (rnd() & 1u);
        for (int i = 0; i < 4 * N; i++) {
            uint32_t w = 0;
            for (int j = 0; j < 4; j++) w |= (uint32_t)(uint8_t)((int8_t)(rnd() >> 24) >> shift) << (8 * j);
            ring[i] = w;
        }
        for (uint32_t i = 0; i < sizeof out; i++) out[i] = 0xa5;
        cp_mrc4_run(&m, ring, n, stride, 3u, up, 100u, out + at, 0, 0);
        for (uint32_t k = 0; k < n; k++) {
            int32_t yi = m.b[0] * (1 << up) + 128, yq = m.b[1] * (1 << up) + 128;
            for (int a = 0; a < 4; a++) {
                const int I = part(ring + stride * k, stride, 2 * a), Q = part(ring + stride * k, stride, 2 * a + 1);
                yi += (m.W[2 * a] * I - m.W[2 * a + 1] * Q) * (1 << up);
                yq += (m.W[2 * a] * Q + m.W[2 * a + 1] * I) * (1 << up);
            }
            bad += out[at + 2 * k] != byte(yi) || out[at + 2 * k + 1] != byte(yq);
        }
        for (uint32_t i = at + 2 * n; i < sizeof out; i++) bad += out[i] != 0xa5;
        bad += sums(&m, ring, n, stride, 2 + (int)(t & 1u));
        if (at) bad += out[0] != 0xa5 || out[1] != 0xa5;
    }
    return bad != 0;
}
void _start(void) { sys_exit(main()); for (;;) { } }
