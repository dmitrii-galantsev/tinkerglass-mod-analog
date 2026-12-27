// SPDX-License-Identifier: AGPL-3.0-or-later
#include "../hook/cp_mrc4.h"
#include "../hook/cp_offload.h"
#include "../view/fastgain.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static uint32_t rng = 0x12345678u;
static double urand(void) { rng = rng * 1664525u + 1013904223u; return (rng >> 8) / 16777216.0; }
static double grand(void) {
    const double u1 = urand() + 1e-12, u2 = urand();
    return sqrt(-2.0 * log(u1)) * cos(6.283185307179586 * u2);
}

static int8_t clamp8(double v) {
    int x = (int)lrint(v);
    if (x > 127) x = 127;
    if (x < -128) x = -128;
    return (int8_t)x;
}

static uint32_t pack4(int8_t a, int8_t b, int8_t c, int8_t d) {
    return (uint32_t)(uint8_t)a | ((uint32_t)(uint8_t)b << 8)
         | ((uint32_t)(uint8_t)c << 16) | ((uint32_t)(uint8_t)d << 24);
}

/* Circular phase error RMS (in 1/256 turn) of a constant-frequency tone */
static double tone_rms(const uint8_t *ph, int n, double step)
{
    double sc = 0, ss = 0;
    for (int k = 0; k < n; k++) {
        const double d = (ph[k] - step * k) * (6.283185307179586 / 256.0);
        sc += cos(d); ss += sin(d);
    }
    const double base = atan2(ss, sc) * (256.0 / 6.283185307179586);
    double e2 = 0;
    for (int k = 0; k < n; k++) {
        double d = fmod(fmod(ph[k] - (base + step * k), 256.0) + 384.0, 256.0) - 128.0;
        e2 += d * d;
    }
    return sqrt(e2 / n);
}

/* The phase of [I Q] int8, 256 a turn: what view/iqlp.c makes of it */
static uint8_t phase8(int i, int q) { return (uint8_t)lrint(atan2(q, i) * (256.0 / 6.283185307179586)); }
static const uint8_t *phases(const uint8_t *iq, int n)
{
    static uint8_t ph[8192];
    for (int k = 0; k < n; k++) ph[k] = phase8((int8_t)iq[2 * k], (int8_t)iq[2 * k + 1]);
    return ph;
}

int main(void)
{
    /* ---- 4 equal antennas with arbitrary phase offsets -> ~6 dB SNR gain ---- */
    enum { N = 4096 };
    static uint32_t buf[N * 4];
    static uint8_t out_cp[2 * N], out_one[N];
    const double amp[4] = { 40.0, 40.0, 40.0, 40.0 };
    const double off[4] = { 0.0, 1.1, -2.2, 2.7 };
    const double noise = 14.0;
    const double step = 3.0; /* 3/256 turn per sample */

    for (int k = 0; k < N; k++) {
        const double phi = k * step * (6.283185307179586 / 256.0);
        int8_t s[8];
        for (int a = 0; a < 4; a++) {
            s[2 * a]     = clamp8(amp[a] * cos(phi + off[a]) + noise * grand());
            s[2 * a + 1] = clamp8(amp[a] * sin(phi + off[a]) + noise * grand());
        }
        buf[2 * k]     = pack4(s[0], s[1], s[2], s[3]);
        buf[2 * k + 1] = pack4(s[4], s[5], s[6], s[7]);
        out_one[k] = phase8(s[0], s[1]);
    }

    cp_mrc4_t m;
    cp_mrc4_reset(&m);
    uint32_t full = 0, looked = 0;
    /* Warm up weights on first call, measure on second */
    (void)cp_mrc4_run(&m, buf, N, 2u, 0u, 0u, FG_TOP >> 4, out_cp, &full, &looked);
    const uint32_t pk = cp_mrc4_run(&m, buf, N, 2u, 0u, 0u, FG_TOP >> 4, out_cp, &full, &looked);
    const double rms_one = tone_rms(out_one, N, step);
    const double rms_four = tone_rms(phases(out_cp, N), N, step);
    const double gain_db = 20.0 * log10(rms_one / rms_four);
    CHECK(gain_db > 5.0 && gain_db < 7.0);
    CHECK(pk > 0u && looked == (N / 32u) * 8u);

    /* ---- 1 strong antenna + 3 noise-only antennas -> no degradation ---- */
    for (int k = 0; k < N; k++) {
        const double phi = k * step * (6.283185307179586 / 256.0);
        int8_t s[8];
        s[0] = clamp8(50.0 * cos(phi) + noise * grand());
        s[1] = clamp8(50.0 * sin(phi) + noise * grand());
        for (int a = 1; a < 4; a++) {
            s[2 * a]     = clamp8(noise * grand());
            s[2 * a + 1] = clamp8(noise * grand());
        }
        buf[2 * k]     = pack4(s[0], s[1], s[2], s[3]);
        buf[2 * k + 1] = pack4(s[4], s[5], s[6], s[7]);
        out_one[k] = phase8(s[0], s[1]);
    }
    cp_mrc4_reset(&m);
    (void)cp_mrc4_run(&m, buf, N, 2u, 0u, 0u, FG_TOP >> 4, out_cp, NULL, NULL);
    (void)cp_mrc4_run(&m, buf, N, 2u, 0u, 0u, FG_TOP >> 4, out_cp, NULL, NULL);
    const double rms_s1 = tone_rms(out_one, N, step);
    const double rms_s4 = tone_rms(phases(out_cp, N), N, step);
    CHECK(rms_s4 <= rms_s1 * 1.12);

    /* ---- stride 4 (20 MHz shadd8) + DC bias ---- */
    for (int k = 0; k < N; k++) {
        const double phi = k * step * (6.283185307179586 / 256.0);
        int8_t s[8];
        for (int a = 0; a < 4; a++) {
            s[2 * a]     = clamp8(40.0 * cos(phi + off[a]));
            s[2 * a + 1] = clamp8(40.0 * sin(phi + off[a]));
        }
        const uint32_t w0 = pack4(s[0], s[1], s[2], s[3]);
        const uint32_t w1 = pack4(s[4], s[5], s[6], s[7]);
        buf[4 * k] = w0; buf[4 * k + 1] = w1;
        buf[4 * k + 2] = w0; buf[4 * k + 3] = w1;
    }
    cp_mrc4_reset(&m);
    (void)cp_mrc4_run(&m, buf, N, 4u, 3u, 0u, FG_TOP >> 4, out_cp, NULL, NULL);
    CHECK(tone_rms(phases(out_cp, N), N, step) < 1.5);

    /* ---- the exact bytes: both records of a pair count, the bias and the rounding are in, `up` makes them finer ---- */
    for (int t = 0; t < 4; t++) {
        for (int k = 0; k < N; k++) for (int j = 0; j < 4; j++) {
            int8_t r[4];
            for (int c = 0; c < 4; c++) r[c] = (int8_t)(grand() * 6.0);
            buf[4 * k + j] = pack4(r[0], r[1], r[2], r[3]);
        }
        cp_mrc4_reset(&m);
        (void)cp_mrc4_run(&m, buf, N, 4u, 3u, (uint32_t)t, FG_TOP >> 4, out_cp, NULL, NULL);
        int bad = 0;
        for (int k = 0; k < N; k++) {
            double yi = 0, yq = 0;
            for (int a = 0; a < 4; a++) {
                const uint32_t w = buf[4 * k + a / 2], v = buf[4 * k + 2 + a / 2];
                const int sh = 16 * (a & 1);
                const double I = floor(((int8_t)(w >> sh) + (int8_t)(v >> sh)) / 2.0), Q = floor(((int8_t)(w >> (sh + 8)) + (int8_t)(v >> (sh + 8))) / 2.0);
                yi += m.W[2 * a] * I - m.W[2 * a + 1] * Q; yq += m.W[2 * a] * Q + m.W[2 * a + 1] * I;
            }
            double br = 0, bi = 0;          /* 3/4 of a step back on every part */
            for (int a = 0; a < 4; a++) { br += m.W[2 * a] - m.W[2 * a + 1]; bi += m.W[2 * a] + m.W[2 * a + 1]; }
            const double ei = (yi + br * 0.75) * (1 << t) / 256 - (int8_t)out_cp[2 * k], eq = (yq + bi * 0.75) * (1 << t) / 256 - (int8_t)out_cp[2 * k + 1];
            bad += fabs(ei) > 0.54 || fabs(eq) > 0.54;
        }
        CHECK(bad == 0);
    }

    /* ---- antennas that turn against each other as in flight (60 Hz): the weights follow from block to block ---- */
    {
        enum { M = 2 * N, FRAMES = 40 };
        static uint32_t two[2 * M];
        static uint8_t o[2 * M];
        double e = 0;
        cp_mrc4_reset(&m);
        for (int f = 0; f < FRAMES; f++) {
            for (int k = 0; k < M; k++) {
                const double phi = k * step * (6.283185307179586 / 256.0), t = (f * (double)M + k) / 15.36e6 * 60.0 * 6.283185307179586;
                int8_t s[8];
                for (int a = 0; a < 4; a++) { s[2 * a] = clamp8(40.0 * cos(phi + a * t)); s[2 * a + 1] = clamp8(40.0 * sin(phi + a * t)); }
                two[2 * k] = pack4(s[0], s[1], s[2], s[3]); two[2 * k + 1] = pack4(s[4], s[5], s[6], s[7]);
            }
            (void)cp_mrc4_run(&m, two, M, 2u, 0u, 0u, FG_TOP >> 4, o, NULL, NULL);
            /* the part of it that adds up, in the last samples: their weights are the ones in m */
            double y = 0, all = 0;
            for (int k = M - 1024; k < M; k++) y += hypot((int8_t)o[2 * k], (int8_t)o[2 * k + 1]) / 1024;
            for (int a = 0; a < 4; a++) all += 40.0 * hypot(m.W[2 * a], m.W[2 * a + 1]) / 256.0;
            if (f >= 10) e += y / all / (FRAMES - 10);
        }
        printf("turning antennas: %.2f of the sum\n", e);
        CHECK(e > 0.9);
    }

    /* ---- another antenna in one receiver's place (headband.h): as many samples with the opposite phase. Only looked at, it
     * leaves the weights alone; changed for good, its first block already has the right ones ---- */
    {
        static uint32_t was[2 * N], now[2 * N];
        for (int k = 0; k < N; k++) {
            const double phi = k * step * (6.283185307179586 / 256.0);
            int8_t s[8], t[8];
            for (int a = 0; a < 4; a++) {
                s[2 * a] = clamp8(30.0 * cos(phi + off[a])); s[2 * a + 1] = clamp8(30.0 * sin(phi + off[a]));
                t[2 * a] = a == 2 ? (int8_t)-s[2 * a] : s[2 * a]; t[2 * a + 1] = a == 2 ? (int8_t)-s[2 * a + 1] : s[2 * a + 1];
            }
            was[2 * k] = pack4(s[0], s[1], s[2], s[3]); was[2 * k + 1] = pack4(s[4], s[5], s[6], s[7]);
            now[2 * k] = pack4(t[0], t[1], t[2], t[3]); now[2 * k + 1] = pack4(t[4], t[5], t[6], t[7]);
        }
        double level[3];
        int8_t before[8];
        for (uint32_t how = CP_W_SMOOTH; how <= CP_W_FRESH; how++) {
            cp_mrc4_reset(&m);
            for (int f = 0; f < 8; f++) (void)cp_mrc4_run(&m, was, N, 2u, 0u, 0u, FG_TOP >> 4, out_cp, NULL, NULL);
            memcpy(before, m.W, sizeof before);
            const int32_t p = m.p[2];
            m.how = how;
            (void)cp_mrc4_run(&m, now, N, 2u, 0u, 0u, FG_TOP >> 4, out_cp, NULL, NULL);
            level[how] = hypot((int8_t)out_cp[0], (int8_t)out_cp[1]);
            if (how == CP_W_KEEP) CHECK(!memcmp(before, m.W, sizeof before) && m.p[2] == p);
        }
        CHECK(level[CP_W_FRESH] > 1.8 * level[CP_W_KEEP] && level[CP_W_SMOOTH] > 1.8 * level[CP_W_KEEP]);
        /* a stream that begins with a look still gets weights */
        cp_mrc4_reset(&m);
        m.how = CP_W_KEEP;
        (void)cp_mrc4_run(&m, was, N, 2u, 0u, 0u, FG_TOP >> 4, out_cp, NULL, NULL);
        CHECK(hypot((int8_t)out_cp[0], (int8_t)out_cp[1]) > 0.9 * level[CP_W_FRESH]);
        /* what both cores share: the control block, then the stream's in the same 4 KiB, and the pieces in their buffer */
        CHECK(sizeof(cp_ctrl_t) <= CP_STREAM_ADDR - CP_CTRL_ADDR && CP_STREAM_ADDR + sizeof(cp_stream_t) <= CP_CTRL_ADDR + 4096u);
        CHECK(CP_STREAM_SLOTS * IQP_SMALL_BYTES <= CP_OUT_MAX && CP_OUT_ADDR + CP_OUT_MAX <= 0x611fe000u);
        CHECK(sizeof(struct iqp_frame_hdr) + IQP_IQ8_MRC4_PRELUDE + 2u * IQP_SMALL_N + 4u <= IQP_SMALL_BYTES && IQP_SMALL_URB % IQP_SMALL_BYTES == 0u);
    }

    /* ---- antennas with noise of their own (as measured on a Goggles 3), a bias, turning phases: within 0.3 dB of the best
     * sum there is, which weights by the signal alone miss by more than 1 dB; in pieces as the radio's ---- */
    {
        static const double noise2[4] = { 4.8, 14.0, 12.5, 9.5 }, amp2[4] = { 2.6, 2.2, 1.6, 2.4 };
        double got = 0, first = 0, want = 0, plain = 0, ss = 0, sn = 0;
        cp_mrc4_reset(&m);
        rng = 0x0badcafeu;
        for (int f = 0; f < 400; f++) {
            double re[4], im[4];
            for (int a = 0; a < 4; a++) { const double t = off[a] + f * 0.013 * (a - 1.5); re[a] = amp2[a] * cos(t); im[a] = amp2[a] * sin(t); }
            for (int k = 0; k < (int)IQP_SMALL_N; k += (int)CP_W_STEP) {
                const double phi = 6.283185307179586 * urand();
                int8_t s[8];
                for (int a = 0; a < 4; a++) {
                    const double sd = sqrt(noise2[a] / 2);
                    s[2 * a]     = (int8_t)floor(re[a] * cos(phi) - im[a] * sin(phi) + sd * grand() - 0.25);
                    s[2 * a + 1] = (int8_t)floor(re[a] * sin(phi) + im[a] * cos(phi) + sd * grand() - 0.25);
                }
                buf[2 * k] = pack4(s[0], s[1], s[2], s[3]); buf[2 * k + 1] = pack4(s[4], s[5], s[6], s[7]);
            }
            cp_mrc4_weights(&m, buf, IQP_SMALL_N, 2u, 3u);
            if (f && f < 100) continue;
            double yr = 0, yi = 0, n = 0;
            for (int a = 0; a < 4; a++) {
                yr += m.W[2 * a] * re[a] - m.W[2 * a + 1] * im[a]; yi += m.W[2 * a] * im[a] + m.W[2 * a + 1] * re[a];
                n += (m.W[2 * a] * m.W[2 * a] + m.W[2 * a + 1] * m.W[2 * a + 1]) * noise2[a];
            }
            if (!f) first = 10 * log10((yr * yr + yi * yi) / n);
            else got += 10 * log10((yr * yr + yi * yi) / n) / 300;
        }
        for (int a = 0; a < 4; a++) { const double S = amp2[a] * amp2[a]; want += S / noise2[a]; ss += S; sn += S * noise2[a]; }
        want = 10 * log10(want); plain = 10 * log10(ss * ss / sn);
        printf("unequal noise: %.2f dB, the best is %.2f, by the signal alone %.2f, in the first block %.2f\n", got, want, plain, first);
        CHECK(first > plain - 0.5);
        CHECK(got > want - 0.3 && got > plain + 0.5);
    }

    /* ---- a start with two strong antennas and two weak ones: the first block counts the strong ones ---- */
    {
        static const double lvl[4] = { 20, 20, 6, 3 };
        rng = 0x0badcafeu;
        for (int k = 0; k < (int)IQP_SMALL_N; k++) {
            const double phi = 6.283185307179586 * urand();
            int8_t s[8];
            for (int a = 0; a < 4; a++) { s[2 * a] = clamp8(lvl[a] * cos(phi + off[a]) + grand()); s[2 * a + 1] = clamp8(lvl[a] * sin(phi + off[a]) + grand()); }
            buf[2 * k] = pack4(s[0], s[1], s[2], s[3]); buf[2 * k + 1] = pack4(s[4], s[5], s[6], s[7]);
        }
        cp_mrc4_reset(&m);
        cp_mrc4_weights(&m, buf, IQP_SMALL_N, 2u, 0u);
        double w[4];
        for (int a = 0; a < 4; a++) w[a] = hypot(m.W[2 * a], m.W[2 * a + 1]);
        printf("first weights %.0f %.0f %.0f %.0f of 20, 20, 6, 3\n", w[0], w[1], w[2], w[3]);
        CHECK(w[0] > 2 * w[2] && w[1] > 2 * w[2] && w[2] > w[3]);
    }

    /* ---- a burst (a Wi-Fi beacon, far stronger than the signal and not the same on every antenna) spoils neither the blocks
     * after it nor all of its own; one that stays is the signal ---- */
    {
        static const double lvl[4] = { 4.5, 5.0, 4.0, 7.0 }, burst[4] = { 11.0, 13.0, 42.0, 2.0 };
        for (int len = 3; len <= 40; len += 37) {
        double rms[2][2] = { { 0 } };
        for (int with = 0; with < 2; with++) {
            cp_mrc4_reset(&m);
            rng = 0x13579bdfu;
            for (int f = 0; f <= 50 + len; f++) {
                for (int k = 0; k < (int)IQP_SMALL_N; k++) {
                    const double phi = k * step * (6.283185307179586 / 256.0), g1 = grand(), g2 = grand();
                    int8_t s[8];
                    for (int a = 0; a < 4; a++) {
                        const double B = with && f >= 50 && f < 50 + len ? burst[a] * 0.7 : 0.0;
                        s[2 * a]     = clamp8(lvl[a] * cos(phi + off[a]) + B * g1 + 2.0 * grand());
                        s[2 * a + 1] = clamp8(lvl[a] * sin(phi + off[a]) + B * g2 + 2.0 * grand());
                    }
                    buf[2 * k] = pack4(s[0], s[1], s[2], s[3]); buf[2 * k + 1] = pack4(s[4], s[5], s[6], s[7]);
                }
                (void)cp_mrc4_run(&m, buf, IQP_SMALL_N, 2u, 0u, 1u, FG_TOP >> 4, out_cp, NULL, NULL);
                if (f == 49 + len) rms[with][0] = tone_rms(phases(out_cp, IQP_SMALL_N), IQP_SMALL_N, step);
                if (f == 50 + len) rms[with][1] = tone_rms(phases(out_cp, IQP_SMALL_N), IQP_SMALL_N, step);
            }
        }
        printf("in a burst of %d %.1f, right after it %.1f, without one %.1f (1/256 turn)\n", len, rms[1][0], rms[1][1], rms[0][1]);
        CHECK(rms[1][0] < 3.0 * rms[0][0] && rms[1][1] < 1.05 * rms[0][1]);
        }
        for (int k = 0; k < N; k++) { buf[2 * k] = pack4((int8_t)(k & 1 ? 90 : -90), 0, 1, 0); buf[2 * k + 1] = 0; }
        for (int f = 0; f <= (int)CP_W_BURST; f++) (void)cp_mrc4_run(&m, buf, IQP_SMALL_N, 2u, 0u, 0u, FG_TOP >> 4, out_cp, NULL, NULL);
        CHECK(hypot(m.W[0], m.W[1]) > 100.0);
    }

    /* ---- a signal of a step or two loses nothing to the output's rounding ---- */
    {
        double fine[2];
        for (int f = 0; f < 2; f++) {
            rng = 0x2468ace1u;
            for (int k = 0; k < N; k++) {
                const double phi = k * step * (6.283185307179586 / 256.0);
                int8_t s[8];
                for (int a = 0; a < 4; a++) { s[2 * a] = clamp8(4.0 * cos(phi + off[a]) + grand()); s[2 * a + 1] = clamp8(4.0 * sin(phi + off[a]) + grand()); }
                buf[2 * k] = pack4(s[0], s[1], s[2], s[3]); buf[2 * k + 1] = pack4(s[4], s[5], s[6], s[7]);
            }
            cp_mrc4_reset(&m);
            const uint32_t p0 = cp_mrc4_run(&m, buf, N, 2u, 0u, 0u, FG_TOP >> 4, out_cp, NULL, NULL);
            CHECK(cp_up(p0 >> 4) == 3u);
            (void)cp_mrc4_run(&m, buf, N, 2u, 0u, f ? cp_up(p0 >> 4) : 0u, FG_TOP >> 4, out_cp, NULL, NULL);
            fine[f] = tone_rms(phases(out_cp, N), N, step);
        }
        CHECK(fine[1] < 0.9 * fine[0]);
    }
    for (uint32_t pk = 0; pk < 43; pk++) CHECK((252u * pk << cp_up(pk)) / 256 < 127u);

    /* ---- every antenna at the end of its range: the sum's top byte does not wrap ---- */
    for (int t = 0; t < 16; t++) {
        int8_t v[8];
        for (int j = 0; j < 8; j++) v[j] = (t * 37 + j * 5) >> (j & 3) & 1 ? 127 : -128;
        for (int k = 0; k < N; k++) { buf[2 * k] = pack4(v[0], v[1], v[2], v[3]); buf[2 * k + 1] = pack4(v[4], v[5], v[6], v[7]); }
        cp_mrc4_reset(&m);
        (void)cp_mrc4_run(&m, buf, N, 2u, 3u, 0u, FG_TOP >> 4, out_cp, NULL, NULL);
        const int8_t *const r = v + 2 * m.ref;
        const int yi = (int8_t)out_cp[0], yq = (int8_t)out_cp[1];
        CHECK(yi * r[0] > 0 && yq * r[1] > 0 && abs(yi) > 50 && abs(yq) > 50);
    }

    if (fails) return 1;
    printf("cp_mrc4: ok (4-ant gain %.2f dB)\n", gain_db);
    return 0;
}
