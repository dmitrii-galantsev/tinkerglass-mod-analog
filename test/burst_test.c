// SPDX-License-Identifier: AGPL-3.0-or-later
/* The NTSC colour reference followed over lines (burst_ref in view/fm_cvbs_demod.c), on made-up bursts: a camera whose
 * crystal is off, a burst that sways, jumps, gaps, long noise, snow. And the whole decoder on a synthetic picture:
 *   burst_test             the reference's tests
 *   burst_test rows        how far the rows' hue is off on a weak signal (degrees, rms), for both settings of CVBS_BURST_REF
 *   burst_test hash        a hash of the pictures of a strong NTSC signal, and of a strong and a weak PAL one once the
 *                          standard is known */
#include "../view/fm_cvbs_demod.c"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static uint32_t rng = 0x2468ace1u;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }
static double gauss(void) {
    const double u1 = ((rnd() & 0xffffff) + 1) / 16777217.0;
    return sqrt(-2 * log(u1)) * cos(2 * M_PI * (rnd() & 0xffffff) / 16777216.0);
}
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s: ", #c); printf(__VA_ARGS__); puts(""); } } while (0)

static fm_cvbs_demod_t d;

#if CVBS_BURST_REF
/* ---- the bursts of a camera, line by line ---- */
#define AMP  0.2
#define WEAK 75      /* tip_noise at about CNR 2 */
static struct { double phase, drift, sway, extra; } cam;   /* rad, rad a line; `extra`: a turn on top of the sway */
static uint32_t line;                                      /* counts every line; 240 of 262 have a picture */

static void start(double drift) {
    memset(&d, 0, sizeof d);
    d.wk = 50;
    rng = 0x2468ace1u;
    cam.phase = 1; cam.drift = drift; cam.sway = cam.extra = 0;
    line = 1000;
}
/* The next line of a picture: `amp` 0 is noise alone. Returns whether it is colour; *err: the reference against the
 * picture's hue, which has 0.8 of the burst's sway; *two: the same for the mean of two lines' bursts. */
static int next(double amp, double tip, double *err, double *two) {
    static double pr, pi_;
    static uint32_t last;
    do { line++; cam.phase += cam.drift; } while (line % 262 >= 240);
    const double sigma = amp > 0 ? sqrt(1.2e-6) * tip : AMP, a = cam.phase + cam.sway + cam.extra;
    const double r = amp * cos(a) + sigma * gauss(), i = amp * sin(a) + sigma * gauss(), pic = cam.phase + 0.8 * (cam.sway + cam.extra);
    float er = 1, ei = 0;
    d.line_ctr = line;
    const int on = burst_ref(&d, (float)r, (float)i, (float)tip, &er, &ei);
    if (err) *err = remainder(atan2(ei, er) - pic, 2 * M_PI);
    if (two) *two = remainder((last == line - 1 ? atan2(i + pi_, r + pr) : atan2(i, r)) - pic, 2 * M_PI);
    pr = r; pi_ = i; last = line;
    return on;
}
static double deg(double q, int n) { return 180 / M_PI * sqrt(q / n); }
/* Lines until the reference is right (within 20 degrees and in colour, 40 lines running), or `most` */
static int settle(double tip, int most) {
    int run = 0;
    for (int k = 0; k < most; k++) {
        double e;
        run = next(AMP, tip, &e, NULL) && fabs(e) < 0.35 ? run + 1 : 0;
        if (run >= 40) return k - 39;
    }
    return most;
}
static int worst_settle(double tip, int most, double jump, double drift, void (*before)(void)) {
    int worst = 0;
    for (int k = 0; k < 8; k++) {
        start(0.03);
        rng += (uint32_t)k * 7919u;
        for (int i = 0; i < 1500 + 31 * k; i++) next(AMP, tip, NULL, NULL);
        if (before) before();
        cam.phase += jump;
        cam.drift += drift;
        const int s = settle(tip, most);
        if (s > worst) worst = s;
    }
    return worst;
}

static void drifting(void) {
    start(0.045);       /* 113 Hz */
    double q = 0, q2 = 0, big = 0, on = 0;
    const int n = 8000;
    for (int i = 0; i < n + 600; i++) {
        double e, t;
        const int o = next(AMP, WEAK, &e, &t);
        if (i >= 600) { q += e * e; q2 += t * t; big += fabs(e) > M_PI / 6; on += o; }
    }
    printf("crystal 113 Hz off, CNR 2: hue %.1f deg rms, over 30 deg %.2f %%, colour %.1f %%; the mean of two bursts %.1f deg\n", deg(q, n), 100 * big / n, 100 * on / n, deg(q2, n));
    CHECK(deg(q, n) < 8 && big < 0.005 * n && on > 0.99 * n, "drift: %.1f deg", deg(q, n));
    CHECK(deg(q2, n) > 15, "the test's noise is a weak signal's: %.1f deg", deg(q2, n));
}

/* 0.25 rad of sway all the time, and every 500 lines a fade that turns the burst by 1.5 rad for 60 lines */
static void swaying(void) {
    start(-0.03);
    double q = 0, q2 = 0, big = 0;
    const int n = 12000;
    for (int i = 0; i < n + 600; i++) {
        double e, t;
        cam.sway = cam.sway * exp(-1 / 60.) + 0.25 * sqrt(1 - exp(-2 / 60.)) * gauss();
        cam.extra = i % 500 < 60 ? 1.5 * sin(M_PI * (i % 500) / 60.) : 0;
        next(AMP, 30, &e, &t);
        if (i >= 600) { q += e * e; q2 += t * t; big += fabs(e) > M_PI / 6; }
    }
    printf("swaying, CNR 9: hue %.1f deg rms, over 30 deg %.2f %%; the mean of two bursts %.1f deg\n", deg(q, n), 100 * big / n, deg(q2, n));
    CHECK(deg(q, n) < 10 && big < 0.02 * n, "sway: %.1f deg, %.2f %%", deg(q, n), 100 * big / n);
}

static void jumping(void) {
    const int same = worst_settle(WEAK, 3000, 2.8, 0, NULL), down = worst_settle(WEAK, 3000, 2.8, -0.12, NULL), up = worst_settle(WEAK, 3000, 1.5, 0.05, NULL), clean = worst_settle(6, 3000, 2.8, -0.12, NULL);
    printf("lines until the hue is right: phase jump %d, another camera %d and %d, the same on a clean signal %d\n", same, down, up, clean);
    CHECK(same <= 300 && down <= 700 && up <= 700, "jump on a weak signal: %d, %d, %d lines", same, down, up);
    CHECK(clean <= 300, "jump on a clean signal: %d lines", clean);
}

/* 60 lines without a picture (the drift turns the burst by 2 rad meanwhile), and samples missing (the phase is lost) */
static void hole(void) { line += 60; cam.phase += 60 * cam.drift; }
static void missing(void) { burst_ref_break(&d, 0); }
static void other_lock(void) { burst_ref_break(&d, 1); }
static void gaps(void) {
    const int skip = worst_settle(WEAK, 1000, 0, 0, hole), miss = worst_settle(WEAK, 1000, 2.8, 0, missing), lock = worst_settle(WEAK, 1000, 2.8, -0.12, other_lock);
    printf("lines until the hue is right: after 60 lines left out %d, after missing samples %d, after a new line lock %d\n", skip, miss, lock);
    CHECK(skip <= 5, "lines left out: %d lines", skip);
    CHECK(miss <= 30, "missing samples: %d lines", miss);
    CHECK(lock <= 160, "a new line lock: %d lines", lock);
}

/* Whatever the bursts say (here a carrier beside the subcarrier for a second, then noise), the drift stays where a
 * camera's can be, and the next camera is found */
static void noise_then_camera(void) {
    double most = 0;
    start(0.9);
    for (int i = 0; i < 15000; i++) { next(AMP, 20, NULL, NULL); if (fabs(d.br.drift) > most) most = fabs(d.br.drift); }
    for (int i = 0; i < 30000; i++) { next(0, 200, NULL, NULL); if (fabs(d.br.drift) > most) most = fabs(d.br.drift); }
    cam.drift = 0.03;
    const int s = settle(WEAK, 3000);
    printf("a foreign carrier, then 2 s of noise: drift at most %.2f rad a line, then a camera is right after %d lines\n", most, s);
    CHECK(most <= 0.3001, "drift %.2f", most);
    CHECK(s <= 700, "after noise: %d lines", s);
}

static void no_burst(void) {
    start(0.03);
    for (int i = 0; i < 2000; i++) next(AMP, WEAK, NULL, NULL);
    int fade = 0, snow = 0, mono = 0;
    for (int i = 0; i < 120000; i++) { const int on = next(0, 200, NULL, NULL); if (i < 400) fade += on; else snow += on; }
    start(0.03);        /* a camera without colour: nothing but the link's noise where the burst would be */
    for (int i = 0; i < 120000; i++) {
        do line++; while (line % 262 >= 240);
        float er, ei;
        d.line_ctr = line;
        mono += burst_ref(&d, (float)(0.035 * gauss()), (float)(0.035 * gauss()), 30, &er, &ei);
    }
    printf("lines in colour: %d of the first 400 after the signal went, %d of 119600 of snow, %d of 120000 without a burst\n", fade, snow, mono);
    CHECK(fade <= 60, "colour goes on into snow for %d lines", fade);
    CHECK(snow <= 60 && mono <= 60, "false colour: %d, %d lines", snow, mono);
}
#endif

/* ---- the whole decoder ---- */
#define FS 15360000.0
static int pal;
#define FSC   (pal ? 4433618.75 : 1e6 * 315.0 / 88.0)
#define LINE  (pal ? 64e-6 : 227.5 / (1e6 * 315.0 / 88.0))
#define FIELD ((pal ? 312.5 : 262.5) * LINE)
static double composite(double t, double off) {
    const double tf = fmod(t, FIELD), us = fmod(t, LINE) * 1e6, wt = 2 * M_PI * (FSC + off) * t;
    if (tf < 3 * LINE) return fmod(tf, LINE / 2) < 27.1e-6 ? -40 : 0;
    if (us < 4.7) return -40;
    const double v = pal && ((long)(t / LINE) & 1) ? -1 : 1;
    if (us > 5.6 && us < 7.8) return pal ? 21.4 * (-cos(wt) - v * sin(wt)) / sqrt(2) : -20 * cos(wt);
    if (tf < 20 * LINE || us < 10.5 || us > 62) return 0;
    return 45 + 40 * (cos(2.2) * cos(wt) - v * sin(2.2) * sin(wt));
}
static uint64_t sum = 1469598103934665603ull;
/* Decodes `fields` fields at phase noise `sigma`; the rows' hue against their mean, degrees rms over the last fields */
static double picture(double sigma, double off, int fields) {
    static uint8_t buf[2048];
    static float u[40][200], v[40][200];
    double phase = 0, mu = 0, mv = 0, q = 0;
    int field = 0, n = 0;
    fm_cvbs_init(&d, 15360000, 1);
    rng = 0x2468ace1u;
    for (long k = 0; field < fields;) {
        for (int i = 0; i < 2048; i++, k++) {
            phase += -0.3 + 0.858 / 40 * composite(k / FS, off);
            buf[i] = (uint8_t)(int)lround((phase + sigma * gauss()) * 256 / (2 * M_PI));
        }
        if (fm_cvbs_process_phase8(&d, buf, 2048) <= 0) continue;
        /* until the standard is known (the 4th field) a PAL picture is decoded as NTSC, and lines of it stay for a field */
        if (!pal || field >= 6)
            for (size_t i = 0; i < sizeof d.fb; i += 4) sum = (sum ^ d.fb[i / 4]) * 1099511628211ull;
        if (field >= 8) {
            for (int y = 0; y < 200; y++) {
                double a = 0, b = 0;
                for (int x = 160; x < 480; x++) { const uint32_t p = d.fb[(20 + y) * CVBS_OUT_W + x]; const double r = (p >> 16) & 255, g = (p >> 8) & 255, bl = p & 255, l = .299 * r + .587 * g + .114 * bl; a += .493 * (bl - l); b += .877 * (r - l); }
                u[n][y] = (float)a; v[n][y] = (float)b; mu += a; mv += b;
            }
            n++;
        }
        field++;
    }
    for (int f = 0; f < n; f++) for (int y = 0; y < 200; y++) { const double e = remainder(atan2(v[f][y], u[f][y]) - atan2(mv, mu), 2 * M_PI); q += e * e; }
    return n ? 180 / M_PI * sqrt(q / (200.0 * n)) : 0;
}

int main(int argc, char **argv) {
    if (argc > 1 && !strcmp(argv[1], "rows")) { printf("%.2f\n", picture(0.4, 110, 20)); return 0; }
    if (argc > 1 && !strcmp(argv[1], "hash")) {
        picture(0.05, 60, 10);
        CHECK(!d.wk, "a strong signal, level %d", d.wk);
        pal = 1;
        picture(0.05, 0, 10);
        picture(0.3, 0, 10);
        CHECK(d.wk, "a weak signal");
        printf("%016llx\n", (unsigned long long)sum);
        return fails ? 1 : 0;
    }
#if CVBS_BURST_REF
    drifting();
    swaying();
    jumping();
    gaps();
    noise_then_camera();
    no_burst();
#endif
    return fails ? 1 : 0;
}
