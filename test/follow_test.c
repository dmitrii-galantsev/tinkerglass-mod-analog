// SPDX-License-Identifier: AGPL-3.0-or-later
/* view/follow.c (setting weak_recovery) on synthetic NTSC and PAL with noise over the whole 15.36 MS/s, as the combined
 * stream of four antennas has it: at a strong signal and without a carrier its bytes are the channel filter's, later; at a
 * weak one the decoder makes fewer errors of them; blocks and parts of any size give the same bytes; gaps; a signal that
 * goes and comes back; the decoder's bandwidth (weak_picture) stays where the signal puts it and nothing swings; and a
 * checksum of every byte, to compare the NEON build with this one. The C/N here is in 10 MHz, as the follower measures it.
 *   follow_test            everything
 *   follow_test bytes      the checksum's part alone (qemu is slow) */
#include "../view/follow.h"
#include "../view/fm_cvbs_demod.h"
#include "../view/iq_pack.h"
#include "../view/video.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s: ", #c); printf(__VA_ARGS__); puts(""); } } while (0)
#define FS 15360000.0
#define MOVED (FOLLOW_LATE - 3)         /* the follower's bytes come this much after the filter's */

static uint8_t lut[IQP_LUT_SIZE];
static uint32_t rng = 0x2545f491u;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }
static double gauss(void) { const double u = (rnd() + 1.0) / 4294967297.0, v = (rnd() + 1.0) / 4294967297.0; return sqrt(-2 * log(u)) * cos(2 * M_PI * v); }
static uint32_t sum;
static void add(const uint8_t *p, int n) { for (int k = 0; k < n; k++) sum = sum * 31u + p[k]; }

/* ---- a picture: bars, a ramp, letters' edges and a sweep, colour ---- */
static double composite(double t, int pal)
{
    const double fsc = pal ? 4433618.75 : 1e6 * 315.0 / 88.0, line = pal ? 64e-6 : 227.5 / fsc, field = (pal ? 312.5 : 262.5) * line;
    const double tf = fmod(t, field), h = fmod(t, line), us = h * 1e6, wt = 2 * M_PI * fsc * t;
    if (tf < 3 * line) return fmod(tf, line / 2) < 27.1e-6 ? -40 : 0;
    if (us < 4.7) return -40;
    const double v = pal && ((long)(t / line) & 1) ? -1 : 1;
    if (us > 5.6 && us < 7.8) return pal ? 21.4 * (-cos(wt) - v * sin(wt)) / sqrt(2) : -20 * cos(wt);
    if (tf < 20 * line || us < 10.5 || us > 62) return 0;
    const double x = (us - 10.5) / 51.5;
    const int band = (int)(tf / field * 4);
    if (band == 0) return 10 + 80 * floor(x * 7) / 6;
    if (band == 1) return 7.5 + 92 * x;
    if (band == 2) return ((int)(us * 2.5) % 5 == 0) ? 95 : 25;         /* strokes of 0.4 us */
    return 45 + 20 * sin(2 * M_PI * x * 9) + 15 * (cos(0.7) * cos(wt) - v * sin(0.7) * sin(wt));
}

/* I and Q as the filter's int16: the carrier's amplitude 3000, the noise by cn(k) dB; `gone`: no carrier there */
typedef double (*level_t)(long k);
static int16_t *I, *Q;
static void make(long n, int pal, double hz_per_ire, double offset_hz, level_t cn)
{
    I = realloc(I, (size_t)n * 2); Q = realloc(Q, (size_t)n * 2);
    double ph = 0;
    for (long k = 0; k < n; k++) {
        ph += 2 * M_PI * (offset_hz + hz_per_ire * composite(k / FS, pal)) / FS;
        const double c = cn(k), a = c < -50 ? 0 : 3000, s = c < -50 ? 2000 : a * pow(10, -c / 20) * sqrt(FS / 1e7 / 2);
        const double i = a * cos(ph) + s * gauss(), q = a * sin(ph) + s * gauss();
        I[k] = (int16_t)lrint(fmax(-32768, fmin(32767, i))); Q[k] = (int16_t)lrint(fmax(-32768, fmin(32767, q)));
    }
}

static follow_t F;
static iqlp_t S;
/* the stream through the filter alone or the follower, in blocks of `block` handed on in parts of `part`; went: where it
 * followed, exact with parts of FOLLOW_SPAN */
static void run(long n, int follow, int filter, int block, int part, uint8_t *out, uint8_t *went)
{
    iqlp_reset(&S);
    follow_reset(&F);
    for (long o = 0; o < n; o += block) {
        const int m = n - o < block ? (int)(n - o) : block;
        memcpy(iqlp_i(&S), I + o, (size_t)m * 2); memcpy(iqlp_q(&S), Q + o, (size_t)m * 2);
        for (int k = 0, e; k < m; k = e) {
            e = m - k < part ? m : k + part;
            if (went) memset(went + o + k, F.go, (size_t)(e - k));
            if (follow) follow_part(&F, &S, k, e, filter, lut, out + o);
            else if (filter) iqlp_phase_part(&S, k, e, lut, out + o);
            else iqlp_bare_part(&S, k, e, lut, out + o);
        }
        if (follow) follow_kept(&F, &S, m); else iqlp_kept(&S, m);
    }
}

/* ---- the decoder behind it ---- */
static fm_cvbs_demod_t D;
typedef struct { double off; double late; int fields, turned; double wk; double steps; } seen_t;
static uint8_t pic[64][CVBS_OUT_H_MAX][CVBS_OUT_W];
/* into `to` the fields, if given; r.off: the rms luma error against `ref`, of the fields as far on as fits best (one can
 * go missing while it locks) */
static seen_t decode(const uint8_t *ph, long n, const uint8_t *went, double hidden, uint8_t (*to)[CVBS_OUT_H_MAX][CVBS_OUT_W], uint8_t (*ref)[CVBS_OUT_H_MAX][CVBS_OUT_W])
{
    double e2[5] = { 0 }; long en[5] = { 0 };
    seen_t r = { 0 };
    fm_cvbs_init(&D, (uint32_t)FS, 1);
    D.despike = CVBS_CLICK_IMPULSES; D.steady_black = 1; D.flywheel = 1;
    unsigned steps = 0; int was = 0;
    for (long o = 0; o + 1024 <= n; o += 1024) {
        D.hidden_noise = went && went[o + 1023] ? (float)hidden : 0;
        steps += noise_steps(ph + o, 1024);
        if (fm_cvbs_process_phase8(&D, ph + o, 1024) <= 0) continue;
        if (r.fields < 64 && to) memcpy(to[r.fields], D.out_y, sizeof *to);
        if (ref && r.fields >= 8 && r.fields < 16) for (int at = 0; at < 5; at++)
            for (int y = 20; y < 220; y++) for (int x = 40; x < CVBS_OUT_W - 40; x++) { const double d = (double)D.out_y[y][x] - ref[r.fields + at - 2][y][x]; e2[at] += d * d; en[at]++; }
        if (r.fields > 6) { r.turned += (D.wk != 0) != was; r.wk += D.wk; }
        was = D.wk != 0;
        r.fields++;
    }
    for (int at = 0; at < 5; at++) if (en[at] && (!r.off || sqrt(e2[at] / (double)en[at]) < r.off)) r.off = sqrt(e2[at] / (double)en[at]);
    r.late = 100 - 100.0 * D.hsync_on_time / (D.line_ctr ? D.line_ctr : 1);
    r.wk /= r.fields > 7 ? r.fields - 7 : 1;
    r.steps = 100.0 * steps / (double)n;
    return r;
}

static double g_cn;
static double steady(long k) { (void)k; return g_cn; }
static long g_len;
static double away(long k) { return k > g_len / 3 && k < 2 * g_len / 3 ? -99 : g_cn; }     /* no signal in the middle */
static double better(long k) { return k < g_len / 2 ? 5 : 25; }
static double fading(long k) { return 14 + 14 * cos(2 * M_PI * 3 * (double)k / (double)g_len); }

int main(int argc, char **argv)
{
    (void)argv;
    const int all = argc < 2;
    iqp_build_phase_lut(lut);
    const long n = all ? 4600000 : 400000;      /* 18 fields */
    uint8_t *a = malloc((size_t)n), *b = malloc((size_t)n), *w = calloc(1, (size_t)n);

    /* the same bytes in blocks and parts of any size, while it switches in and out, with and without the filter */
    {
        const long m = 400000;
        g_len = m;
        make(m, 0, 31000, -300e3, fading);
        for (int filter = 0; filter < 2; filter++) {
            run(m, 1, filter, 8192, 2048, a, w);
            long on = 0;
            for (long k = 0; k < m; k++) on += w[k];
            CHECK(on > m / 4 && on < 3 * m / 4, "it follows in %ld of %ld samples", on, m);
            static const int sizes[][2] = { { 8176, 2048 }, { 2016, 1000 }, { 3001, 77 }, { 509, 509 }, { 7, 7 }, { 8192, 1 } };
            for (unsigned s = 0; s < sizeof sizes / sizeof *sizes; s++) {
                run(m, 1, filter, sizes[s][0], sizes[s][1], b, NULL);
                CHECK(!memcmp(a, b, (size_t)m), "blocks of %d in parts of %d give other bytes", sizes[s][0], sizes[s][1]);
            }
            add(a, (int)m);
        }
        /* a mean C/N low enough for products two samples apart */
        g_cn = 0; make(m, 1, 40000, 200e3, steady);
        run(m, 1, 1, 8176, 8176, a, NULL);
        CHECK(F.lag == 2, "products %d apart at 0 dB", F.lag);
        run(m, 1, 1, 3001, 77, b, NULL);
        CHECK(!memcmp(a, b, (size_t)m), "with lag 2, blocks of 3001 give other bytes");
        add(a, (int)m);
        /* what no radio sends: full scale, steps, silence */
        for (long k = 0; k < m; k++) {
            const uint32_t r = rnd();
            const int kind = (int)(k / 9000 % 5);
            I[k] = kind == 0 ? (int16_t)(r & 1 ? 32767 : -32768) : kind == 1 ? 0 : kind == 2 ? (int16_t)r : kind == 3 ? -32768 : (int16_t)((int16_t)r >> 12);
            Q[k] = kind == 0 ? (int16_t)(r & 2 ? 32767 : -32768) : kind == 1 ? 0 : kind == 2 ? (int16_t)(r >> 16) : kind == 3 ? -32768 : (int16_t)((int16_t)(r >> 16) >> 12);
        }
        run(m, 1, 1, 8176, 8176, a, NULL); run(m, 1, 1, 777, 300, b, NULL);
        CHECK(!memcmp(a, b, (size_t)m), "at full scale, blocks of 777 give other bytes");
        add(a, (int)m);
    }
    printf("checksum %08x\n", sum);
    if (!all) return fails != 0;

    /* strong: the filter's bytes, or the bare ones */
    g_cn = 20; make(n, 0, 31000, -300e3, steady);
    for (int filter = 0; filter < 2; filter++) {
        const int late = filter ? MOVED : FOLLOW_LATE;
        run(n, 0, filter, 8176, 8176, a, NULL); run(n, 1, filter, 8176, 2048, b, NULL);
        CHECK(!memcmp(a + 100, b + 100 + late, (size_t)(n - 100 - late)), "at 20 dB its bytes are not those without it (filter %d)", filter);
    }
    /* and again once a weak signal has become strong */
    g_len = n;
    make(n, 0, 31000, -300e3, better);
    run(n, 0, 1, 8176, 8176, a, NULL); run(n, 1, 1, 8192, 2048, b, w);
    long out = n / 2;
    while (out < n && w[out]) out++;
    printf("a strong signal: out %.2f ms after it came\n", (out - n / 2) / FS * 1e3);
    CHECK(w[n / 2 - 100] && out - n / 2 < 5 * FOLLOW_SPAN, "it followed for %ld samples of a strong signal", out - n / 2);
    CHECK(!memcmp(a + out + 100, b + out + 100 + MOVED, (size_t)(n - out - 100 - MOVED)), "after it has switched out its bytes are not the filter's");

    /* a Wi-Fi beacon of 0.4 ms, far stronger: following goes on right behind it */
    g_cn = 5; make(400000, 0, 31000, -300e3, steady);
    for (int k = 200000; k < 206144; k++) {
        const double x = I[k] + 16000 * cos(0.6 * k), y = Q[k] + 16000 * sin(0.6 * k);
        I[k] = (int16_t)fmax(-32768, fmin(32767, x)); Q[k] = (int16_t)fmax(-32768, fmin(32767, y));
    }
    run(400000, 1, 1, 8192, 2048, b, w);
    long off = 0;
    for (long k = 206144; k < 400000; k++) off += !w[k];
    printf("after a beacon it does not follow for %.2f ms\n", off / FS * 1e3);
    CHECK(w[199999] && off <= 3 * FOLLOW_SPAN, "after a beacon of 0.4 ms it does not follow %ld samples", off);

    /* no signal: the filter's bytes; back within a millisecond */
    g_cn = 5; make(n, 0, 31000, -300e3, away);
    run(n, 0, 1, 8176, 8176, a, NULL); run(n, 1, 1, 8192, 2048, b, w);
    for (out = n / 3; out < n && w[out]; ) out++;
    long in = 2 * n / 3;
    while (in < n && !w[in]) in++;
    long other = 0, between = 0;
    for (long k = out + 100; k < 2 * n / 3; k++) { other += w[k]; between += b[k] != a[k - MOVED]; }
    printf("the signal goes: out after %.2f ms; it is back: in after %.2f ms\n", (out - n / 3) / FS * 1e3, (in - 2 * n / 3) / FS * 1e3);
    CHECK(out - n / 3 < 8 * FOLLOW_SPAN && in - 2 * n / 3 < 8 * FOLLOW_SPAN && !other && !between, "in noise alone it follows %ld samples, %ld bytes are not the filter's", other, between);
    /* one it did not follow: as the measured C/N falls it passes the levels where it would */
    g_cn = 8; make(n, 0, 31000, -300e3, away);
    run(n, 1, 1, 8192, 2048, b, w);
    long before = 0; other = 0;
    for (long k = 100000; k < n / 3; k++) before += w[k];
    for (long k = n / 3; k < 2 * n / 3; k++) other += w[k];
    printf("a signal of 8 dB goes: %.2f ms followed in noise alone\n", other / FS * 1e3);
    CHECK(!before && other <= 3 * FOLLOW_SPAN, "of a signal of 8 dB it follows %ld samples, and %ld once it is gone", before, other);
    decode(b, n, w, 0, NULL, NULL);
    CHECK(D.hsync_locked && D.v_locked, "the decoder has no picture after the signal came back");

    /* a gap: the bytes after it do not depend on the blocks, and it goes on following */
    {
        g_cn = 5; make(200000, 0, 31000, -300e3, steady);
        uint8_t *o[2] = { a, b };
        for (int t = 0; t < 2; t++) {
            const int block = t ? 1000 : 8000;
            iqlp_reset(&S); follow_reset(&F);
            for (long at = 0; at < 200000; at += block) {
                if (at == 104000) at += 40000;              /* these never came */
                if (at == 144000) { iqlp_reset(&S); follow_gap(&F); }
                memcpy(iqlp_i(&S), I + at, (size_t)block * 2); memcpy(iqlp_q(&S), Q + at, (size_t)block * 2);
                follow_part(&F, &S, 0, block, 1, lut, o[t] + at);
                if (at == 144000) CHECK(F.go, "it stopped following at a gap");
                follow_kept(&F, &S, block);
            }
        }
        CHECK(!memcmp(a, b, 104000) && !memcmp(a + 144000, b + 144000, 56000), "after a gap, blocks of 1000 give other bytes");
    }

    /* what it is for: the picture. And a transmitter that deviates 1.3 times as far, off the channel's middle */
    static uint8_t (*clean)[CVBS_OUT_H_MAX][CVBS_OUT_W] = pic;
    static const struct { int pal; double dev, off, cn, less; } at[] = {
        { 0, 31000, -300e3, 9, 1.01 }, { 0, 31000, -300e3, 5, 0.75 }, { 0, 31000, -300e3, 2, 0.6 }, { 1, 31000, -300e3, 5, 0.75 },
        { 0, 40000, -500e3, 5, 0.85 }, { 0, 40000, 600e3, 3, 0.8 },
    };
    for (unsigned t = 0; t < sizeof at / sizeof *at; t++) {
        g_cn = 45; make(n, at[t].pal, at[t].dev, at[t].off, steady);
        run(n, 0, 1, 8176, 8176, a, NULL); decode(a, n, NULL, 0, clean, NULL);
        g_cn = at[t].cn; make(n, at[t].pal, at[t].dev, at[t].off, steady);
        run(n, 0, 1, 8176, 8176, a, NULL); run(n, 1, 1, 8192, 2048, b, w);
        const seen_t p = decode(a, n, NULL, 0, NULL, clean), q = decode(b, n, w, follow_noise(&F) * 2 * M_PI / 65536, NULL, clean);
        printf("%s, %.0f kHz/IRE, %4.0f kHz off, %2.0f dB: luma error %5.1f -> %5.1f, lines not on time %5.1f -> %4.1f %%, wk %3.0f -> %3.0f, steps %4.1f -> %4.1f %%\n",
               at[t].pal ? "PAL " : "NTSC", at[t].dev / 1e3, at[t].off / 1e3, at[t].cn, p.off, q.off, p.late, q.late, p.wk, q.wk, p.steps, q.steps);
        CHECK(q.off < at[t].less * p.off && q.late <= p.late + 0.2, "too little gained");
        /* the noise is gone from the tips, but not the reason to narrow the decoder's bandwidth (from 80 on it is as narrow as it gets) */
        CHECK(fmin(q.wk, 80) > 0.6 * fmin(p.wk, 80), "the decoder's bandwidth opened: %.0f after %.0f", q.wk, p.wk);
    }

    /* nothing swings: at any steady level it and the decoder's bandwidth stay as they are */
    static const int levels[] = { -8, -4, -2, 0, 4, 7, 8, 9, 13, 20 };       /* it lets go between -4 and -2.5, and between 7 and 9 */
    for (unsigned t = 0; t < sizeof levels / sizeof *levels; t++) {
        const int db = levels[t];
        g_cn = db; make(n / 2, 0, 31000, -300e3, steady);
        run(n / 2, 1, 1, 8192, 2048, b, w);
        int turns = 0;
        for (long k = 40000; k < n / 2; k++) turns += w[k] != w[k - 1];
        const seen_t q = decode(b, n / 2, w, follow_noise(&F) * 2 * M_PI / 65536, NULL, NULL);
        printf("%3d dB: C/N measured %5.1f, follows %d, in and out %d times, bandwidth narrowed and opened %d times\n", db, F.cn / 85.04, F.go, turns, q.turned);
        CHECK(F.go == (db >= 0 && db <= 4) || db == 7 || db == -2 || db == -4, "at %d dB it follows: %d", db, F.go);
        CHECK(turns <= (db == -4 || db == -2 ? 20 : 2), "at %d dB it went in and out %d times", db, turns);
        CHECK(q.turned <= 1 || db < 0, "at %d dB the decoder's bandwidth changed %d times", db, q.turned);
        CHECK(db < 0 || fabs(F.cn / 85.04 - db) < 1.2, "measured %.1f dB at %d", F.cn / 85.04, db);
    }
    if (fails) return 1;
    puts("follow: ok");
    return 0;
}
