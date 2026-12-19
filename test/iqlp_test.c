// SPDX-License-Identifier: AGPL-3.0-or-later
/* view/iqlp.c (a low-pass on the combined I/Q before its phase) and mrc4_iq: the I/Q mrc4 gives have mrc4_phase's
 * phase bytes; the filtered phase is the input's 3 samples late; frames of any size give the same stream; noise beyond
 * the picture's band leaves less in the phase; and a checksum of every byte, to compare the NEON build with this one */
#include "../view/iqlp.h"
#include "../view/mrc4.h"
#include "../view/iq_pack.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s: ", #c); printf(__VA_ARGS__); puts(""); } } while (0)

static uint8_t lut[IQP_LUT_SIZE];
static uint32_t rng = 0x2545f491u;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }
static double gauss(void) { const double u = (rnd() + 1.0) / 4294967297.0, v = (rnd() + 1.0) / 4294967297.0; return sqrt(-2 * log(u)) * cos(2 * M_PI * v); }

static uint8_t phase_of(int32_t yi, int32_t yq) {
    const int32_t sg = yq < 0 ? -1 : 0, fi = yi ^ sg, fq = yq ^ sg;
    const uint32_t big = (uint32_t)(fi < 0 ? -fi : fi) | (uint32_t)fq;
    uint32_t sh = 0;
    if (big > 63u) sh = 32u - (uint32_t)__builtin_clz(big) - 6u;
    return (uint8_t)(lut[((uint32_t)(fi >> sh) & 127u) << 6 | ((uint32_t)(fq >> sh) & 63u)] ^ ((uint32_t)sg & 128u));
}

#define N 60000
static int16_t yi[N], yq[N];
static uint8_t a[N], b[N];
static iqlp_t lp;

/* the whole stream through the filter in frames of `fr` samples */
static void filter(int fr, uint8_t *out) {
    iqlp_reset(&lp);
    for (int o = 0; o < N; o += fr) {
        const int n = N - o < fr ? N - o : fr;
        memcpy(iqlp_i(&lp), yi + o, (size_t)n * 2); memcpy(iqlp_q(&lp), yq + o, (size_t)n * 2);
        iqlp_phase(&lp, n, lut, out + o);
    }
}

/* rms of the step's error against a tone of `f` turns a sample, from sample 100 on, in 1/256 turn */
static double step_error(const uint8_t *p, double f) {
    double s = 0; int n = 0;
    for (int k = 100; k < N; k++) { const double e = (int8_t)(uint8_t)(p[k] - p[k - 1]) - f * 256; s += e * e; n++; }
    return sqrt(s / n);
}

int main(void) {
    iqp_build_phase_lut(lut);
    uint32_t sum = 0;

    /* mrc4_iq: the phase of its I/Q is mrc4_phase's byte, frame after frame (weights and reference carry over) */
    {
        static int8_t s[8 * 3966];
        static uint8_t ph[3966];
        static int16_t i[3966], q[3966];
        mrc4_t m1, m2; mrc4_reset(&m1); mrc4_reset(&m2); m1.dc = m2.dc = 3;
        long bad = 0;
        for (int f = 0; f < 40; f++) {
            const double gain[4] = { 3 + (f % 7), 20, 8 + f, 40 - f / 2 };
            for (int k = 0; k < 3966; k++) {
                const double t = 2 * M_PI * (0.05 * k + 0.3 * sin(k * 0.01));
                for (int c = 0; c < 4; c++) {
                    const double v = gain[c] * cos(t + c), w = gain[c] * sin(t + c);
                    s[8 * k + 2 * c] = (int8_t)lrint(fmax(-128, fmin(127, v + 4 * gauss())));
                    s[8 * k + 2 * c + 1] = (int8_t)lrint(fmax(-128, fmin(127, w + 4 * gauss())));
                }
            }
            mrc4_phase(&m1, s, 3966, lut, ph);
            mrc4_iq(&m2, s, 3966, i, q);
            for (int k = 0; k < 3966; k++) { bad += phase_of(i[k], q[k]) != ph[k]; sum = sum * 31u + (uint16_t)i[k] + 7u * (uint16_t)q[k]; }
        }
        CHECK(bad == 0, "%ld of mrc4_iq's samples have another phase than mrc4_phase's", bad);
    }

    /* a tone at 1 MHz with noise over the whole 15.36 MS/s */
    const double f = 1e6 / 15.36e6;
    for (int k = 0; k < N; k++) {
        yi[k] = (int16_t)lrint(3000 * cos(2 * M_PI * f * k) + 1500 * gauss());
        yq[k] = (int16_t)lrint(3000 * sin(2 * M_PI * f * k) + 1500 * gauss());
    }
    filter(3966, a);
    filter(8, b);
    CHECK(!memcmp(a, b, N), "frames of 3966 and of 8 samples give other streams");
    filter(IQLP_MAX, b);
    CHECK(!memcmp(a, b, N), "frames of 3966 and of the most a call takes give other streams");
    for (int k = 0; k < N; k++) b[k] = phase_of(yi[k], yq[k]);
    const double raw = step_error(b, f), low = step_error(a, f);
    printf("tone with noise: step error %.2f without, %.2f with the low-pass (1/256 turn)\n", raw, low);
    CHECK(low < 0.8 * raw, "the low-pass left %.2f of %.2f", low, raw);
    for (int k = 0; k < N; k++) sum = sum * 31u + a[k];

    /* a clean tone at 2 MHz: the filtered phase is the input's, 3 samples late */
    const double f2 = 2e6 / 15.36e6;
    for (int k = 0; k < N; k++) { yi[k] = (int16_t)lrint(9000 * cos(2 * M_PI * f2 * k)); yq[k] = (int16_t)lrint(9000 * sin(2 * M_PI * f2 * k)); }
    filter(3966, a);
    int worst = 0;
    for (int k = 10; k < N; k++) { const int e = abs((int8_t)(uint8_t)(a[k] - phase_of(yi[k - 3], yq[k - 3]))); if (e > worst) worst = e; }
    CHECK(worst <= 1, "a clean 2 MHz tone: the phase is off by up to %d / 256 from the input 3 samples before", worst);
    for (int k = 0; k < N; k++) sum = sum * 31u + a[k];

    /* the radio's combined [I Q] int8 (IQP_FMT_IQ8_MRC4): loaded a frame at a time, the phase without the filter is the
     * input's and not late, and with it the same as of the samples scaled up by hand */
    {
        static int8_t iq[2 * N];
        for (int k = 0; k < 2 * N; k++) iq[k] = (int8_t)(rnd() >> 24);
        for (int k = 0; k < N; k++) { const int by = 128 >> (k / 8171 & 3); yi[k] = (int16_t)(iq[2 * k] * by); yq[k] = (int16_t)(iq[2 * k + 1] * by); }
        filter(3966, a);
        iqlp_reset(&lp);
        int bad = 0;
        for (int o = 0, n; o < N; o += n) {
            n = N - o < 8171 ? N - o : 8171;
            iqlp_load8(&lp, iq + 2 * o, n, o / 8171 & 3);
            iqlp_bare(&lp, n, lut, b + o);
            for (int k = o; k < o + n; k++) { bad += b[k] != phase_of(yi[k], yq[k]); sum = sum * 31u + b[k]; }
            iqlp_phase(&lp, n, lut, b + o);
        }
        CHECK(bad == 0, "%d samples have another phase without the filter", bad);
        CHECK(!memcmp(a, b, N), "int8 frames through the filter give another stream than int16 ones");
    }

    /* at full scale, where the filter's sums saturate: a phase byte does not depend on where a part begins, with the filter
     * or without (the vector code takes 16 samples, the rest go one by one; the checksum compares the two) */
    {
        static uint8_t whole[48], parts[48];
        int bad[2] = { 0, 0 };
        for (int t = 0; t < 2000; t++) {
            iqlp_reset(&lp);
            for (int k = 0; k < 48; k++) { const uint32_t r = rnd() >> 16; iqlp_i(&lp)[k] = r & 1 ? -32768 : 32767; iqlp_q(&lp)[k] = (int16_t)(-(int)(r >> 1 & 1)); }
            for (int bare = 0; bare < 2; bare++) {
                if (bare) iqlp_bare_part(&lp, 0, 48, lut, whole); else iqlp_phase_part(&lp, 0, 48, lut, whole);
                for (int k = 0; k < 48; k += 8)
                    if (bare) iqlp_bare_part(&lp, k, k + 8, lut, parts); else iqlp_phase_part(&lp, k, k + 8, lut, parts);
                bad[bare] += memcmp(whole, parts, sizeof whole) != 0;
                for (int k = 0; k < 48; k++) sum = sum * 31u + whole[k];
            }
        }
        CHECK(!bad[0] && !bad[1], "at full scale %d filtered and %d bare blocks have other phases in parts", bad[0], bad[1]);
    }

    printf("checksum %08x\n", sum);
    if (fails) return 1;
    puts("iqlp: ok");
    return 0;
}
