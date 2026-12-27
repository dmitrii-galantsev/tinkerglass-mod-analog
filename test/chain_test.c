// SPDX-License-Identifier: AGPL-3.0-or-later
/* The cleaner and the decoder as view.c chains them for four antennas combined on CP (IQP_FMT_IQ8_MRC4): channel filter
 * and phase, offset, antenna join, then noise steps and the decoder in pieces, the fields as field_grow copies them.
 *   chain_test gen <dir>                 synthetic streams (NTSC and PAL, colour, clean, noisy, weak, with an offset)
 *   chain_test run <file> [-k click] [-z] [-L 0] [-F] [-p 1|2]   one line: hashes of the phase bytes and of the fields
 *     -F: weak_recovery on (follow.c)
 *     -p: the cleaner hands a frame on in pieces: 1 the phase in parts of any size, then the offset measured, then the
 *     pieces (the same bytes as without -p), 2 with it measured after the frame once it is known (view.c's order)
 * The same program built as plain C (-DCVBS_NO_NEON) and for aarch64 (NEON) must print the same lines (chain.test.ts). */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../view/iq_pack.h"
#include "../view/iqlp.h"
#include "../view/follow.h"
#include "../view/offset.h"
#include "../view/antenna.h"
#include "../view/video.h"
#include "../view/fm_cvbs_demod.h"
#include "../view/picture.h"

#define FS    15360000.0
#define FRAME 8176
#define PIECE 2048u

/* ---- the signal ---- */
static int pal;
#define FSC   (pal ? 4433618.75 : 1e6 * 315.0 / 88.0)
#define LINE  (pal ? 64e-6 : 227.5 / FSC)
#define FIELD ((pal ? 312.5 : 262.5) * LINE)
static uint32_t rng = 0x2468ace1u;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }
static double gauss(void) {
    const double u1 = ((rnd() & 0xffffff) + 1) / 16777217.0;
    return sqrt(-2 * log(u1)) * cos(2 * M_PI * (rnd() & 0xffffff) / 16777216.0);
}

/* IRE at time t: bars, a ramp, a sweep up to 3.5 MHz that moves from field to field, and a moving colour */
static double composite(double t) {
    const double tf = fmod(t, FIELD), h = fmod(t, LINE), us = h * 1e6, wt = 2 * M_PI * FSC * t;
    const long field = (long)(t / FIELD), line = (long)(tf / LINE);
    if (tf < 3 * LINE) return fmod(tf, LINE / 2) < 27.1e-6 ? -40 : 0;
    if (us < 4.7) return -40;
    const double v = pal && ((long)(t / LINE) & 1) ? -1 : 1;
    if (us > 5.6 && us < 7.8) return pal ? 21.4 * (-cos(wt) - v * sin(wt)) / sqrt(2) : -20 * cos(wt);
    if (tf < 20 * LINE || us < 10.5 || us > 62) return 0;
    const double x = (us - 10.5) / 51.5;
    const int band = (int)(line * 4 / (pal ? 312 : 262));
    if (band == 0) {
        static const double Y[7] = { 75, 66, 52, 44, 30, 22, 8 }, A[7] = { 0, 30, 45, 40, 40, 45, 30 }, P[7] = { 0, 2.9, 4.4, 3.8, 0.7, 1.7, 0.2 };
        const int b = (int)(x * 7);
        return Y[b] + A[b] * (cos(P[b]) * cos(wt) - v * sin(P[b]) * sin(wt));
    }
    if (band == 1) return 7.5 + 92 * x;
    if (band == 2) return 50 + 40 * sin(2 * M_PI * (1e5 + 3.5e6 * x * x) * h + 0.3 * field);
    const double p = 1.0 + 0.1 * field;
    return 40 + 30 * sin(2 * M_PI * (x * 9 + 0.05 * field)) + 15 * (cos(p) * cos(wt) - v * sin(p) * sin(wt));
}

/* A stream file: frames of [n, up, 1 = I/Q (2n bytes) or 0 = phase bytes (n)] */
static void gen(const char *dir, const char *name, int is_pal, double secs, int iq, double amp, double sigma, double dc, int clicks) {
    char path[512];
    snprintf(path, sizeof path, "%s/%s", dir, name);
    FILE *f = fopen(path, "wb");
    if (!f) { perror(path); exit(1); }
    pal = is_pal;
    double phase = 0;
    static int8_t buf[2 * FRAME];
    const long N = (long)(secs * FS);
    for (long n = 0, s = 0; n < N; s++) {
        const int hdr[3] = { FRAME, (int)(s / 7 % 4), iq };     /* `up` steps through 0 .. 3 */
        for (int i = 0; i < FRAME; i++, n++) {
            phase += -0.3 + 0.858 / 40 * composite(n / FS);
            if (iq) {
                const double sc = (double)(1 << hdr[1]);      /* the samples are `up` bits finer; louder ones clip */
                const double re = sc * (amp * cos(phase) + dc) + sigma * gauss(), im = sc * (amp * sin(phase) - dc / 2) + sigma * gauss();
                const long r = lrint(re), q = lrint(im);
                buf[2 * i] = (int8_t)(r > 127 ? 127 : r < -128 ? -128 : r);
                buf[2 * i + 1] = (int8_t)(q > 127 ? 127 : q < -128 ? -128 : q);
            } else {
                double p = phase + sigma * gauss();
                if (clicks && rnd() % 1024 < 3) p += (rnd() & 1) ? M_PI : -M_PI;
                buf[i] = (int8_t)(uint8_t)(int)lround(p * 256 / (2 * M_PI));
            }
        }
        fwrite(hdr, sizeof hdr, 1, f);
        fwrite(buf, iq ? 2 : 1, FRAME, f);
    }
    fclose(f);
}

/* ---- the chain ---- */
static uint64_t h_ph = 1469598103934665603ull, h_f = 1469598103934665603ull;
static void fnv(uint64_t *h, const void *p, size_t n) { const uint8_t *b = p; for (size_t i = 0; i < n; i++) { *h ^= b[i]; *h *= 1099511628211ull; } }

static fm_cvbs_demod_t D;
static field_t FB;
static struct { int lines; uint32_t hsync0; unsigned jumps, steps; } V;
static int nfields;

static void field_begin(void) { V.lines = 0; V.hsync0 = D.hsync_count; FB.h = D.out_h == 288 ? 288 : 240; }
static void field_grow(int lines) {
    if (lines <= V.lines) return;
    if (lines > FB.h) lines = FB.h;
    const size_t n = (size_t)(lines - V.lines);
    memcpy(FB.y[V.lines], D.out_y[V.lines], n * FIELD_W);
    for (int p = 0; p < 2; p++) memcpy(FB.c[p][V.lines], D.out_c[p][V.lines], n * FIELD_W / 2);
    memcpy(FB.noise + V.lines, D.line_noise + V.lines, n);
    V.lines = lines;
}
static void field_end(void) {
    const unsigned lines = D.hsync_count - V.hsync0;
    const int clear = lines > 200 && V.jumps * 100ull < V.steps * (uint64_t)NOISE_CLEAR;
    V.jumps = V.steps = 0;
    field_grow(FB.h);
    fnv(&h_f, &FB.h, sizeof FB.h);
    fnv(&h_f, FB.noise, (size_t)FB.h);
    fnv(&h_f, FB.y, (size_t)FB.h * FIELD_W);
    for (int p = 0; p < 2; p++) fnv(&h_f, FB.c[p], (size_t)FB.h * FIELD_W / 2);
    fnv(&h_f, &clear, sizeof clear);
    nfields++;
}

static int piece_end(int from, int n) { return n - from > (int)PIECE + 16 ? from + (int)PIECE : n; }

static int run(const char *path, int despike, int odd, int lowpass, int follow, int pieces) {
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return 1; }
    fseek(f, 0, SEEK_END);
    const long size = ftell(f);
    rewind(f);
    uint8_t *all = malloc((size_t)size);
    if (fread(all, 1, (size_t)size, f) != (size_t)size) return 1;
    fclose(f);
    /* the stream, then cut again: frames of odd sizes reach every kernel's tail */
    int iq = 0;
    long total = 0;
    for (long o = 0; o < size;) { int hdr[3]; memcpy(hdr, all + o, sizeof hdr); iq = hdr[2]; total += hdr[0]; o += (long)sizeof hdr + hdr[0] * (iq ? 2 : 1); }
    const int w = iq ? 2 : 1;
    uint8_t *s = malloc((size_t)(total * w));
    int *up = malloc(sizeof(int) * (size_t)total);
    for (long o = 0, at = 0; o < size;) {
        int hdr[3];
        memcpy(hdr, all + o, sizeof hdr);
        o += (long)sizeof hdr;
        memcpy(s + at * w, all + o, (size_t)(hdr[0] * w));
        for (int k = 0; k < hdr[0]; k++) up[at + k] = hdr[1];
        o += hdr[0] * w; at += hdr[0];
    }
    static const int sizes[] = { 8176, 4095, 37, 1000, 16, 8, 3, 2048, 8191, 17, 33, 1, 7000 };
    static uint8_t lut[IQP_LUT_SIZE], ph[IQLP_MAX], raw[IQLP_MAX];
    static iqlp_t lp;
    iqp_build_phase_lut(lut);
    iqlp_reset(&lp);
    static follow_t fl;
    follow_reset(&fl);
    antenna_join_t join = { 0 };
    for (int a = 0; a < 4; a++) offset_forget(a);
    fm_cvbs_init(&D, (uint32_t)FS, 1);
    D.despike = despike; D.steady_black = 1; D.flywheel = 1;
    field_begin();
    for (long at = 0, j = 0; at < total; j++) {
        int n = odd ? sizes[j % (sizeof sizes / sizeof *sizes)] : FRAME;
        if (n > total - at) n = (int)(total - at);
        for (int k = 1; k < n; k++) if (up[at + k] != up[at]) n = k;       /* a frame has one `up` */
        const uint8_t *p = s + at;
        D.hidden_noise = (float)follow_noise(&fl) * (float)(2 * M_PI / 65536);
        if (iq && pieces) {
            iqlp_load8(&lp, (const int8_t *)(s + 2 * at), n, up[at]);
            const int first = pieces == 1 || !offset_known(0);
            float d[2];
            for (int done = 0, to; done < n; done = to) {
                to = first ? n : piece_end(done, n);
                static const int parts[] = { 2048, 8, 37, 1000, 1, 16 };
                for (int a = done, b, i = 0; a < to; a = b) {
                    b = pieces == 1 && to - a > parts[i % 6] ? a + parts[i % 6] : to;
                    i++;
                    if (follow) follow_part(&fl, &lp, a, b, lowpass, lut, raw);
                    else if (lowpass) iqlp_phase_part(&lp, a, b, lut, raw); else iqlp_bare_part(&lp, a, b, lut, raw);
                }
                if (first) offset_measure(raw, n, 0, 1, d);
                for (int a = done, b; a < to; a = b) {          /* with the offset known, a piece at a time all the same */
                    b = piece_end(a, to);
                    offset_map(raw + a, ph + a, b - a, 0);
                    antenna_join(&join, ph + a, b - a, (int)(j / 50 % 2), 1);
                }
            }
            if (follow) follow_kept(&fl, &lp, n); else if (lowpass) iqlp_kept(&lp, n);
            if (!first) offset_measure(raw, n, 0, 1, d);
            p = ph;
        } else if (iq) {
            iqlp_load8(&lp, (const int8_t *)(s + 2 * at), n, up[at]);
            if (follow) { follow_part(&fl, &lp, 0, n, lowpass, lut, ph); follow_kept(&fl, &lp, n); }
            else if (lowpass) iqlp_phase(&lp, n, lut, ph); else iqlp_bare(&lp, n, lut, ph);
            float d[2];
            offset_remove(ph, n, 0, 1, d);
            antenna_join(&join, ph, n, (int)(j / 50 % 2), 1);    /* now and then another antenna: its turn */
            p = ph;
        }
        fnv(&h_ph, p, (size_t)n);
        for (unsigned left = (unsigned)n, k; left; left -= k, p += k) {
            k = left < PIECE ? left : PIECE;
            V.jumps += noise_steps(p, (int)k); V.steps += k;
            if (fm_cvbs_process_phase8(&D, p, k) > 0) { field_end(); field_begin(); }
            else field_grow(D.cur_line - (D.out_h == 288 ? 23 : 20));
        }
        at += n;
    }
    fnv(&h_f, &D.hsync_count, sizeof D.hsync_count); fnv(&h_f, &D.line_ctr, sizeof D.line_ctr);
    fnv(&h_f, &D.hsync_on_time, sizeof D.hsync_on_time); fnv(&h_f, &V.jumps, sizeof V.jumps);
    printf("fields %d lines %u %s colour %d phase %016llx fields %016llx\n", nfields, D.hsync_count, D.detected_std == CVBS_STD_PAL ? "PAL" : "NTSC",
           D.color_locked, (unsigned long long)h_ph, (unsigned long long)h_f);
    return 0;
}

int main(int argc, char **argv) {
    if (argc == 3 && !strcmp(argv[1], "gen")) {
        for (int p = 0; p < 2; p++) {
            char name[64];
            const char *s = p ? "pal" : "ntsc";
            snprintf(name, sizeof name, "%s_phase", s); gen(argv[2], name, p, 0.3, 0, 0, 0.03, 0, 0);
            snprintf(name, sizeof name, "%s_clicks", s); gen(argv[2], name, p, 0.3, 0, 0, 0.45, 0, 1);
            snprintf(name, sizeof name, "%s_strong", s); gen(argv[2], name, p, 0.3, 1, 90, 3, 2, 0);
            snprintf(name, sizeof name, "%s_weak", s); gen(argv[2], name, p, 0.3, 1, 12, 9, 1.5, 0);
        }
        return 0;
    }
    if (argc < 3 || strcmp(argv[1], "run")) { fprintf(stderr, "usage: chain_test gen <dir> | run <file> [-k click] [-z] [-L 0] [-F] [-p 1|2]\n"); return 2; }
    int despike = CVBS_CLICK_IMPULSES, odd = 0, lowpass = 1, follow = 0, pieces = 0;
    for (int i = 3; i < argc; i++) {
        if (!strcmp(argv[i], "-k") && i + 1 < argc) despike = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-z")) odd = 1;
        else if (!strcmp(argv[i], "-L") && i + 1 < argc) lowpass = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-F")) follow = 1;
        else if (!strcmp(argv[i], "-p") && i + 1 < argc) pieces = atoi(argv[++i]);
    }
    return run(argv[2], despike, odd, lowpass, follow, pieces);
}
