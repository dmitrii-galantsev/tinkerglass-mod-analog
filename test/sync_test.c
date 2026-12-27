// SPDX-License-Identifier: AGPL-3.0-or-later
/* The decoder's line and field flywheel on a synthetic NTSC signal whose timing is known exactly: after a fade into
 * pure noise, a transmitter restart at another phase, a radio pause and the setting switched off and on, every line
 * start lies on the camera's grid again and every line in its row. Off, the flywheel gives the old decoder. */
#include "../view/fm_cvbs_demod.c"
#include "../view/headband.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define FS 15360000.0
static const double PL = FS / 15734.2657;      /* samples a line */
static const double US = FS / 1e6;
static double n0 = 400.3;                       /* where the camera's line 0 begins (sync falling edge, 50 %) */
static fm_cvbs_demod_t d;
static long fed;                                /* stream position of the next sample */
static double phase;
static uint64_t rs = 88172645463325252ull;
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static double urand(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (double)(rs >> 11) / 9007199254740992.0; }

static double vi_late;                          /* us the vertical interval's pulses come late */
static double sag;                              /* the level's swing over a field, in sync heights (AC coupling) */
static int broads = 6;                          /* the broad pulses of a field sync */
static int bright;                              /* the right edge of the picture is white from line 100 to 170 */

/* frequency in radians a sample: blanking -0.65, sync 0.45 below, picture up to 1.1 above (as measured on our recordings) */
static double picture(double n) {
    const double t = (n - n0) / PL;
    const long hl = (long)floor(2 * t);
    const long j = ((hl % 1050) + 1050) % 1050, fj = j % 525;
    double x = (2 * t - (double)hl) * PL / 2 / US;                 /* us into the half line */
    if (fj < 18 && (x -= vi_late) < 0) return -0.65;
    const int eq = fj < 6 || (fj >= 6 + broads && fj < 18), broad = fj >= 6 && fj < 6 + broads, start = j % 2 == 0, normal = fj >= 18;
    if ((eq && x < 2.3) || (broad && x < 27.1) || (normal && start && x < 4.7)) return -0.65 - 0.45;
    const double lx = start ? x : x + PL / 2 / US;
    if (bright && normal && fj >= 200 && fj < 340 && lx > 45 && lx < 62.0) return 0.45;
    if (normal && fj >= 42 && lx > 10.9 && lx < 62.0) return -0.65 + 1.1 * (((int)((lx - 10.9) / 6.4) & 1) ? 0.3 : 0.8);
    return -0.65;
}

static double video(double n) {
    return picture(n) + (sag > 0 ? 0.45 * sag / 2 * sin(2 * M_PI * (n - n0) / (262.5 * PL)) : 0);
}

static double fake[2];                          /* where a broad pulse comes that is none of the camera's; 0: none */

static int piece = 2048;                        /* samples per call of the decoder */
static int run(long n, int noise) {
    static uint8_t ph[2048];
    int fields = 0;
    while (n > 0) {
        const int k = n < piece ? (int)n : piece;
        for (int i = 0; i < k; i++) {
            const double at = (double)(fed + i);
            const int f = (at >= fake[0] && at < fake[0] + 20 * US) || (at >= fake[1] && at < fake[1] + 20 * US);
            phase += (f && fake[0] > 0 ? -0.65 - 0.45 : video(at)) + 0.08 * (urand() + urand() + urand() - 1.5);
            ph[i] = noise ? (uint8_t)(urand() * 256) : (uint8_t)((long)lrint(phase * 256 / (2 * M_PI)) & 255);
        }
        fields += fm_cvbs_process_phase8(&d, ph, (uint32_t)k);
        fed += k;
        n -= k;
    }
    return fields;
}

/* The current line's start against the grid: horizontal error in samples, and its row against the camera's */
static double off_h;
static int off_v, have_off;
static void where(double *h, int *row) {
    const double s = (double)(fed - d.ph_pend_n - d.vb_len) + d.line_start - off_h;
    const long k = lround((s - n0) / PL);
    *h = s - (n0 + (double)k * PL);
    const long u = ((2 * k - 6) % 525 + 525) % 525;             /* half lines since the field's broad pulses */
    *row = (int)(((d.cur_line - (u + 1) / 2 - off_v) % 263 + 263 + 131) % 263) - 131;
}

/* For `ms`, every 2048 samples: the line start within 3 samples of the grid and, in the picture, in its row */
static int bad;
static void steady(double ms, const char *what) {
    long n = (long)(ms * FS / 1000);
    bad = 0;
    double worst = 0;
    while (n > 0) {
        run(2048, 0);
        n -= 2048;
        double h; int row;
        where(&h, &row);
        const int drawn = d.cur_line >= 20 && d.cur_line < 260;      /* the vertical interval is not drawn */
        if (fabs(h) > 3 || (drawn && row != 0)) bad++;
        if (fabs(h) > fabs(worst)) worst = h;
    }
    if (d.flywheel) CHECK(bad == 0, "%s: %d checks off the grid (worst %.1f samples)", what, bad, worst);
}

static void calibrate(void) {
    double hs = 0;
    off_h = 0; off_v = 0;
    double h; int row;
    for (int i = 0; i < 64; i++) {
        run(2048, 0);
        where(&h, &row);
        hs += h;
    }
    off_h = hs / 64;                    /* the decoder's line start lies a fixed distance after the 50 % point */
    where(&h, &row);
    off_v = row;                        /* and its line numbers a fixed distance from the camera's */
    have_off = 1;
}

static void scenario(int flywheel) {
    memset(&d, 0, sizeof d);
    fm_cvbs_init(&d, (uint32_t)FS, 1);
    d.flywheel = flywheel;
    fed = 0; phase = 0; n0 = 400.3; rs = 88172645463325252ull;
    run((long)(0.25 * FS), 0);
    if (flywheel) CHECK(d.hsync_locked && d.v_locked, "not locked after 250 ms of a clean picture");
    calibrate();
    steady(100, "clean");

    /* the signal gone for 60 ms: 3 or 4 fields go by, and the picture comes back in place */
    const int during = run((long)(0.060 * FS), 1);
    if (flywheel) CHECK(during == 3 || during == 4, "%d fields in a 60 ms fade", during);
    run((long)(0.017 * FS), 0);
    steady(150, "after a 60 ms fade");

    /* the transmitter restarts at another phase: taken within 8 fields */
    n0 = (double)fed + 123456.7;
    run((long)(0.135 * FS), 0);
    steady(150, "after a restart");

    /* a radio pause of 20 ms: the timing runs on across it */
    const long gap = (long)(0.020 * FS);
    const int in_gap = fm_cvbs_skip(&d, (uint32_t)gap);
    fed += gap;
    phase += 0;                         /* a pause loses samples, the transmitter goes on */
    for (long i = fed - gap; i < fed; i++) phase += video((double)i);
    CHECK(in_gap >= 1 && in_gap <= 2, "%d fields reported in a 20 ms pause", in_gap);
    run((long)(0.017 * FS), 0);
    steady(150, "after a pause");

    /* the setting switched off and on again while running */
    d.flywheel = !flywheel;
    run((long)(0.2 * FS), 0);
    d.flywheel = flywheel;
    run((long)(0.25 * FS), 0);
    steady(100, "after the setting was switched");
}

/* A camera whose vertical interval's pulses come 0.5 us late: the top of the picture lies straight above the rest */
static void loose_vertical_interval(void) {
    memset(&d, 0, sizeof d);
    fm_cvbs_init(&d, (uint32_t)FS, 1);
    fed = 0; phase = 0; n0 = 400.3; rs = 88172645463325252ull;
    vi_late = 0.5;
    run((long)(0.3 * FS), 0);
    double top = 0, rest = 0;
    int nt = 0, nr = 0;
    for (int i = 0; i < 3000; i++) {
        run(2048, 0);
        double h; int row;
        where(&h, &row);
        if (d.cur_line >= 20 && d.cur_line < 30) { top += h; nt++; }
        else if (d.cur_line >= 150 && d.cur_line < 250) { rest += h; nr++; }
    }
    vi_late = 0;
    CHECK(nt > 20 && nr > 20, "%d lines at the top, %d below", nt, nr);
    const double bend = top / nt - rest / nr;
    CHECK(fabs(bend) < 0.2, "late vertical interval: the top of the picture %.2f samples off", bend);
}

/* As recorded from a camera (2026-12-20): the level swings by 0.85 of a sync's height in every field, and the picture is
 * white up to its right edge in some lines. Neither is timing: every line starts where the camera sent it */
static void level_is_no_timing(void) {
    memset(&d, 0, sizeof d);
    fm_cvbs_init(&d, (uint32_t)FS, 1);
    fed = 0; phase = 0; n0 = 400.3; rs = 88172645463325252ull;
    sag = 0.85; bright = 1;
    run((long)(0.3 * FS), 0);
    double sum[26] = { 0 }, lo = 1e9, hi = -1e9;
    int n[26] = { 0 };
    for (int i = 0; i < 6000; i++) {
        run(2048, 0);
        double h; int row;
        where(&h, &row);
        if (d.cur_line >= 20 && d.cur_line < 260) { sum[d.cur_line / 10] += h; n[d.cur_line / 10]++; }
    }
    sag = 0; bright = 0;
    for (int b = 2; b < 26; b++) {
        CHECK(n[b] > 20, "%d lines from line %d on", n[b], 10 * b);
        const double at = sum[b] / n[b];
        lo = at < lo ? at : lo; hi = at > hi ? at : hi;
    }
    CHECK(hi - lo < 0.5, "a swinging level and a white right edge: the picture bends by %.2f samples", hi - lo);
}

/* A line starts where it does however the samples are cut into calls: an edge is measured when all it takes is there */
static void cut_anyhow(void) {
    enum { N = 1500 };
    static double at[2][N];
    sag = 0.85;
    for (int c = 0; c < 2; c++) {
        piece = c ? 16 : 2048;
        memset(&d, 0, sizeof d);
        fm_cvbs_init(&d, (uint32_t)FS, 1);
        fed = 0; phase = 0; n0 = 400.3; rs = 88172645463325252ull;
        run((long)(0.1 * FS / 2048) * 2048, 0);
        for (int i = 0; i < N; i++) {
            run(2048, 0);
            at[c][i] = (double)(fed - d.ph_pend_n - d.vb_len) + d.line_start;
        }
    }
    piece = 2048; sag = 0;
    double worst = 0;
    for (int i = 0; i < N; i++) worst = fmax(worst, fabs(at[1][i] - at[0][i]));
    CHECK(worst < 0.01, "in pieces of 16 samples a line starts %.3f samples elsewhere", worst);
}

/* Half a second of noise before the transmitter is on: whatever the flywheel locked onto in it is given up */
static void starts_in_noise(void) {
    memset(&d, 0, sizeof d);
    fm_cvbs_init(&d, (uint32_t)FS, 1);
    fed = 0; phase = 0; rs = 1234567ull;
    run((long)(0.5 * FS), 1);
    n0 = (double)fed + 777.7;
    run((long)(0.3 * FS), 0);
    steady(150, "after starting in noise");
}

/* A lock taken in 150 to 500 ms of noise runs on the line period of the standard seen before it, never the other's.
 * Found in noise, the pulses are often nearer PAL's period: on a flight's recording (2026-12-17) an NTSC picture came
 * back sheared, dark and grey. Here 5 of these 12 noises did that before; on this clean signal it lasts a few ms. */
static void period_after_noise(void) {
    for (int s = 0; s < 12; s++) {
        memset(&d, 0, sizeof d);
        fm_cvbs_init(&d, (uint32_t)FS, 1);
        fed = 0; phase = 0; n0 = 400.3; rs = 88172645463325252ull + (uint64_t)s * 7919;
        run((long)(0.25 * FS), 0);
        run((long)((150 + (s % 8) * 50) * 1e-3 * FS), 1);
        double worst = 0;
        for (int k = 0; k < 40; k++) {
            run(2048, 0);
            const double ppm = fabs(d.p_est / PL - 1) * 1e6;
            if (d.hsync_locked && ppm > worst) worst = ppm;
        }
        CHECK(worst <= CVBS_H_PPM + 1, "noise %d: locked %.0f ppm off NTSC's line period", s, worst);
    }
}

/* Gaps at the edges of a field: one ending before line 0 (cur_line below 0 after a field sync taken early) leaves
 * the buffer's write offset in it; one starting after the predicted field sync, before that field has ended,
 * keeps the field's phase */
static void field_edge_gaps(void) {
    static fm_cvbs_demod_t t;
    memset(&d, 0, sizeof d);
    fm_cvbs_init(&d, (uint32_t)FS, 1);
    fed = 0; phase = 0; n0 = 400.3; rs = 88172645463325252ull;
    run((long)(0.25 * FS), 0);
    calibrate();
    t = d; t.cur_line = -1;
    fm_cvbs_skip(&t, 200);
    CHECK(t.vb_len >= 0 && t.cur_line == -1, "a gap ending before line 0: vb_len %d, line %d", t.vb_len, t.cur_line);
    t = d; t.cur_line = -1;
    fm_cvbs_skip(&t, 2000);
    CHECK(t.vb_len >= 0 && t.cur_line >= 0, "a gap across line 0: vb_len %d, line %d", t.vb_len, t.cur_line);

    /* a clean field sync ends its field at once: this one is lost in noise, and the gap comes before the flywheel
     * ends the field */
    int found = 0, near = 0;
    for (long i = 0; i < (long)(0.1 * FS) / 16 && !found; i++) {
        run(16, near);
        const double pos = d.cur_line + (d.vb_len - d.line_start) / d.p_est, exp = d.vs_frac + d.v_len;
        near = near || (d.v_locked && pos > exp - 2.0 && pos < exp - 1.0);
        found = near && d.v_locked && pos > exp + 0.05 && pos < exp + CVBS_V_WIN;
    }
    CHECK(found, "no moment between a predicted field sync and its field's end");
    const double frac = fmod(d.vs_frac + d.v_len, 1.0);
    const long gap = (long)(0.003 * FS);
    const int fields = fm_cvbs_skip(&d, (uint32_t)gap);
    for (long i = fed; i < fed + gap; i++) phase += video((double)i);
    fed += gap;
    CHECK(fields == 1 && fabs(d.vs_frac - frac) < 1e-3, "a gap after a predicted field sync: %d fields, phase %.3f, not %.3f",
          fields, d.vs_frac, frac);
    run((long)(0.017 * FS), 0);
    steady(150, "after a gap at a field's end");
}

/* Two pulses as wide as a field sync at line 154, one to three fields apart, while the camera's own come on time: the
 * picture stays. (It jumped for a field: one frame of a flight's recording, 2026-12-14, from just that line.) */
static void false_field_syncs(void) {
    for (int fields = 1; fields <= 3; fields++) {
        memset(&d, 0, sizeof d);
        fm_cvbs_init(&d, (uint32_t)FS, 1);
        fed = 0; phase = 0; n0 = 400.3; rs = 88172645463325252ull;
        run((long)(0.25 * FS), 0);
        calibrate();
        while (d.cur_line != 100) run(16, 0);
        const double line0 = (double)(fed - d.ph_pend_n - d.vb_len) + d.line_start - 100 * PL;
        fake[0] = line0 + 154.3 * PL;
        fake[1] = fake[0] + fields * 262.5 * PL;
        run((long)(70 * PL), 0);
        CHECK(d.v_cand == 1, "the first false pulse was not seen as one: %d", d.v_cand);
        const uint32_t seen = d.vsync_count;
        steady(150, fields == 1 ? "false field syncs, one field apart" : fields == 2 ? "two fields apart" : "three fields apart");
        CHECK(d.vsync_count - seen >= 10, "the second was not seen: %u field syncs", d.vsync_count - seen);
        fake[0] = fake[1] = 0;
    }
}

/* A camera whose field sync has not the standard six broad pulses: the picture stays where it was locked */
static void other_broads(void) {
    static const char *const what[] = { "four broad pulses", "five broad pulses", "six broad pulses", "seven broad pulses" };
    for (broads = 4; broads <= 7; broads++) {
        memset(&d, 0, sizeof d);
        fm_cvbs_init(&d, (uint32_t)FS, 1);
        fed = 0; phase = 0; n0 = 400.3; rs = 88172645463325252ull;
        run((long)(0.25 * FS), 0);
        calibrate();
        steady(300, what[broads - 4]);
    }
    broads = 6;
}

/* The camera's fields move by whole lines, its lines stay: the other phase is still taken, and soon */
static void fields_move(void) {
    for (int lines = 30; lines <= 230; lines += 50) {
        memset(&d, 0, sizeof d);
        fm_cvbs_init(&d, (uint32_t)FS, 1);
        fed = 0; phase = 0; n0 = 400.3; rs = 88172645463325252ull;
        run((long)(0.25 * FS), 0);
        calibrate();
        n0 += lines * PL;
        run((long)(0.06 * FS), 0);
        steady(100, "after the fields moved by whole lines");
    }
}

/* Where the decoder says the fields are: the looks at the headband's antennas (headband.h) that the radio times by it fall
 * between the broad pulses and the picture, also 100 ms later */
static void fields_known(void) {
    int32_t ago = 0; float period = 0;
    memset(&d, 0, sizeof d);
    fm_cvbs_init(&d, (uint32_t)FS, 1);
    fed = 0; phase = 0; n0 = 400.3; rs = 88172645463325252ull;
    CHECK(!fm_cvbs_field(&d, &ago, &period), "a field before there is a signal");
    run((long)(0.3 * FS), 0);
    for (int k = 0; k < 40; k++) {
        run(40000, 0);
        CHECK(fm_cvbs_field(&d, &ago, &period), "no field with a clean picture");
        const uint32_t a0 = hb_a0(64, (uint32_t)lrintf(period / 16)), a1 = hb_a1(15, (uint32_t)(fed - ago));
        uint32_t room;
        const uint32_t now = (uint32_t)fed + (uint32_t)(0.1 * FS) * (uint32_t)(k & 1), w = hb_wait(now, hb_at(a1, now), a0 >> 16, &room);
        for (int end = 0; end < 2; end++) {
            const double half = fmod(2 * ((double)now + w + (end ? room + HB_LASTS : 0) - n0) / PL, 525);     /* broad 6..12, picture from 42 */
            CHECK(half > 12 && half < 36, "a look %s at half line %.1f", end ? "ends" : "begins", half);
        }
    }
    d.flywheel = 0;
    CHECK(!fm_cvbs_field(&d, &ago, &period), "fields known without the flywheel");
}

/* steady_black: the levels come back with the picture after a second of snow; noise lines that passed the height test
 * by chance used to keep them from being learnt again, and the picture came back late and dark (review R1) */
static double picture_mean(void) {
    double s = 0; long n = 0;
    for (int l = 40; l < 200; l++) for (int x = 100; x < 540; x++) {
#ifdef CVBS_OUT_YUV
        s += d.out_y[l][x];
#else
        s += (d.fb[l * CVBS_OUT_W + x] >> 8) & 0xff;     /* green */
#endif
        n++; }
    return s / n;
}
static void levels_after_snow(void) {
    memset(&d, 0, sizeof d);
    fm_cvbs_init(&d, (uint32_t)FS, 1);
    d.steady_black = 1;
    fed = 0; phase = 0; rs = 7654321ull; n0 = 400.3;
    run((long)(0.4 * FS), 0);
    const double before = picture_mean();
    CHECK(d.lv_n > 0, "levels learnt from the clean picture");
    run((long)(1.2 * FS), 1);
    CHECK(d.lv_n == 0, "forgotten in snow: %d lines", d.lv_n);
    n0 = (double)fed + 333.3;
    run((long)(0.1 * FS), 0);           /* six fields */
    const double after = picture_mean();
    CHECK(fabs(after - before) < 4, "the picture after the snow at its level: %.1f, before %.1f", after, before);
}

/* A weak camera: `field` half lines a field, `broad` broad pulses with as many equalizing ones on either side, a carrier
 * `cn` dB over the noise of the whole band. `extra` half lines are at the sync tip that are no field sync, from `extra_at`. */
static int half_lines_in, weak_broad, weak_extra;
static double weak_pl, extra_at[2];
static double weak_picture(double n) {
    const double t = 2 * (n - n0) / weak_pl;
    const long hl = (long)floor(t), fj = ((hl % half_lines_in) + half_lines_in) % half_lines_in;
    const double x = (t - (double)hl) * weak_pl / 2 / US, lx = hl % 2 == 0 ? x : x + weak_pl / 2 / US;
    for (int k = 0; k < 2; k++)
        if (weak_extra && (double)hl >= extra_at[k] && (double)hl < extra_at[k] + weak_extra) return x < 27.1 ? -1.1 : -0.65;
    if (fj < 3 * weak_broad) return x < (fj / weak_broad == 1 ? 27.1 : 2.3) ? -1.1 : -0.65;
    if (lx < 4.7) return -1.1;
    return fj >= 42 && lx > 10.9 && lx < 62.0 ? -0.65 + 1.1 * (((int)((lx - 10.9) / 6.4) & 1) ? 0.1 : 0.8) : -0.65;
}

static void weak_run(double ms, double cn) {
    static uint8_t ph[2048];
    static float g[1 << 16];                    /* drawn once and taken from at random, for the time it saves */
    if (g[0] == 0) for (int i = 0; i < 1 << 16; i++) g[i] = (float)(sqrt(-2 * log(urand() + 1e-300)) * cos(2 * M_PI * urand()));
    const float s = (float)sqrt(0.5 * pow(10, -cn / 10));
    for (long n = (long)(ms * FS / 1000); n > 0; n -= 2048) {
        for (int i = 0; i < 2048; i++) {
            phase = fmod(phase + weak_picture((double)(fed + i)), 2 * M_PI);
            urand();
            const float re = cosf((float)phase) + s * g[rs >> 48], im = sinf((float)phase) + s * g[(rs >> 32) & 0xffff];
            ph[i] = (uint8_t)(lrintf(atan2f(im, re) * (float)(128 / M_PI)) & 255);
        }
        fm_cvbs_process_phase8(&d, ph, 2048);
        fed += 2048;
    }
}

/* Half lines from the camera's field sync to where the decoder has it; field_sync() finds one half a half line in */
static double weak_off(void) {
    const double line = (double)(fed - d.ph_pend_n - d.vb_len) + d.line_start;
    const double at = 2 * (line + (d.vs_frac - (float)d.cur_line) * d.p_est - n0) / weak_pl - weak_broad - 0.5;
    return at - half_lines_in * floor(at / half_lines_in + 0.5);
}

static void weak_start(int field, int pal) {
    memset(&d, 0, sizeof d);
    fm_cvbs_init(&d, (uint32_t)FS, 1);
    d.steady_black = 1;
    fed = 0; phase = 0; n0 = 400.3 + 100 * PL; rs = 88172645463325252ull;
    half_lines_in = field; weak_broad = pal ? 5 : 6; weak_extra = 0;
    weak_pl = pal ? FS / 15625.0 : PL;
}

/* The fields of a signal too weak for field_sync(): found, and where the camera has them, interlaced or not. Half lines at the
 * sync tip that are no field sync (too many, or not where the camera's are) move nothing, and fields that did move are followed. */
static void weak_fields(void) {
    static const struct { int field, pal; const char *name; } cam[] = {
        {525, 0, "NTSC"}, {524, 0, "NTSC, 262 lines"}, {526, 0, "NTSC, 263 lines"}, {625, 1, "PAL"}, {624, 1, "PAL, 312 lines"},
    };
    for (unsigned c = 0; c < sizeof cam / sizeof *cam; c++) {
        weak_start(cam[c].field, cam[c].pal);
        weak_run(60, 20);                   /* the levels, the standard, the line lock */
        d.v_locked = d.v_have = 0;
        n0 += 77 * weak_pl;
        weak_run(170, 1.5);
        int off = 0, n = 0;
        for (; n < 60; n++) {
            weak_run(2, 1.5);
            off += !d.v_locked || fabs(weak_off()) > 0.6;
        }
        printf("weak %-16s %2d of %d looks off, %.1f lines a field, %.2f half lines off\n", cam[c].name, off, n, d.v_len, weak_off());
        CHECK(off == 0 && fabs(2 * d.v_len - cam[c].field) < 0.1, "%s in noise: the fields are off in %d of %d looks", cam[c].name, off, n);
    }
    for (int len = 6; len <= 12; len += 6) {
        weak_start(525, 0);
        weak_run(100, 20);
        weak_run(60, 1.5);
        weak_extra = len;
        extra_at[0] = floor(2 * ((double)fed - n0) / PL / 525 + 1) * 525 + 300;
        extra_at[1] = extra_at[0] + 525;
        int off = 0;
        for (int k = 0; k < 50; k++) { weak_run(2, 1.5); off += !d.v_locked || fabs(weak_off()) > 0.6; }
        CHECK(off == 0, "%d half lines at the sync tip in two pictures: the fields are off in %d of 50 looks", len, off);
    }
    weak_start(525, 0);
    weak_run(100, 20);
    weak_run(60, 1.5);
    n0 += 90 * PL;
    weak_run(100, 1.5);
    CHECK(d.v_locked && fabs(weak_off()) < 0.6, "the fields moved in noise, and are not followed: %.1f half lines off", weak_off());
}

int main(void) {
    scenario(1);
    false_field_syncs();
    other_broads();
    fields_move();
    fields_known();
    loose_vertical_interval();
    level_is_no_timing();
    cut_anyhow();
    starts_in_noise();
    period_after_noise();
    field_edge_gaps();
    levels_after_snow();
    weak_fields();
    scenario(0);                        /* the old decoder: runs through, its errors are not judged */
    if (fails) return 1;
    puts("sync: ok");
    return 0;
}
