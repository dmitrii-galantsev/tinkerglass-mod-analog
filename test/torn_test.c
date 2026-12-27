// SPDX-License-Identifier: AGPL-3.0-or-later
/* line_noise, by which picture.c takes a line as torn and shows an older one: a burst of noise has it, a clean bright
 * picture has not, also from a transmitter that deviates twice as far as usual, and neither has a lamp shone into the
 * camera (dark lines with spots beyond white). */
#include "../view/fm_cvbs_demod.c"
#include "../view/picture.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

_Static_assert(CLEAN_MOST < BURST_GOES_ON, "a line with clean blanking would still go on a burst");

#define FS      15360000.0
#define FIELDS  8
#define WARM    5
static fm_cvbs_demod_t d;
static int pal, fails, lamp, beacon, lost;
static double weak;                     /* noise once it has locked: a picture at the edge of range */
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s: ", #c); printf(__VA_ARGS__); puts(""); } } while (0)
static int weak_lost, weak_lines;
#define FSC     (pal ? 4433618.75 : 1e6 * 315.0 / 88.0)
#define LINE    (pal ? 64e-6 : 227.5 / FSC)
#define FIELD   ((pal ? 312.5 : 262.5) * LINE)

static uint32_t rng = 0x2468ace1u;
static double uniform(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return ((rng >> 8) + 1) / 16777217.0; }
static double gauss(void) { const double r = sqrt(-2 * log(uniform())); return r * cos(2 * M_PI * uniform()); }

/* IRE at time t: blue sky, white sky, grass, a yellow line, and upright stripes, from the top down */
static double composite(double t) {
    static const double C[5][3] = { { 0.25, 0.55, 1 }, { 1, 1, 1 }, { 0.05, 0.65, 0.45 }, { 0.95, 0.85, 0.3 }, { 1, 1, 1 } };
    const double tf = fmod(t, FIELD), us = fmod(t, LINE) * 1e6, w = 2 * M_PI * FSC * t, s = pal && ((long)(t / LINE) & 1) ? -1 : 1;
    if (tf < 3 * LINE) return fmod(tf, LINE / 2) < 27.1e-6 ? -40 : 0;
    if (us < 4.7) return -40;
    if (us > 5.6 && us < 7.8) return pal ? 21.4 * (-sin(w) + s * cos(w)) / sqrt(2) : -20 * sin(w);
    if (tf < 20 * LINE || us < 10.5 || us > 62) return 0;
    const int band = (int)((tf - 20 * LINE) / (FIELD - 20 * LINE) * 5);
    if (lamp && band == 2) return us > 20 && us < 50 && fmod(us, 4) < 2 ? 140 : 0;
    const double *c = C[band], y = 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2];
    if (band == 4) return fmod(us, 2) < 1 ? 90 : 10;
    return 100 * (y + 0.492 * (c[2] - y) * sin(w) + s * 0.877 * (c[0] - y) * cos(w));
}

/* Torn lines of a field, the most of the fields seen. `burst`: 10 lines of every field, in the grass, are noise with 3 dB less signal in it */
static int torn(double deviation, int burst, int *least) {
    static uint8_t ph[4096];
    double phase = 0;
    int most = 0;
    *least = 1000;
    fm_cvbs_init(&d, 15360000, 1);
    d.flywheel = d.steady_black = 1; lost = 0;
    for (long n = 0, field = 0; field < FIELDS;) {
        for (int i = 0; i < 4096; i++, n++) {
            const double line = fmod(n / FS, FIELD) / LINE, s = burst && line >= 130 && line < 140 ? 1.0 : weak > 0 && field >= WARM - 1 ? weak : 0.022;
            phase += 2 * M_PI / FS * 5e6 / 140 * deviation * (composite(n / FS) - 20);
            const double at = beacon && line >= 130 && line < 160 ? 2 * M_PI * 1.5e6 / FS * (double)n : 0, a = at != 0 ? 10 : 0;
            ph[i] = (uint8_t)(int)floor(atan2(sin(phase) + a * sin(at) + s * gauss(), cos(phase) + a * cos(at) + s * gauss()) * 128 / M_PI);
        }
        if (fm_cvbs_process_phase8(&d, ph, 4096) <= 0 || ++field <= WARM) continue;
        int k = 0, g = 0;
        for (int y = 0; y < d.out_h; y++) g += d.line_lost[y];
        if (g > lost) lost = g;
        if (weak > 0) weak_lost += g, weak_lines += d.out_h;
        if (beacon) CHECK(g >= 28 && g <= 31, "%d lines lost in a beacon of 30", g);
        for (int y = 0; y < d.out_h; y++) k += d.line_noise[y] >= BURST_BEGIN;
        if (k > most) most = k;
        if (k < *least) *least = k;
    }
    CHECK(d.out_h == (pal ? 288 : 240) && d.hsync_locked, "no picture: %d lines", d.out_h);
    return most;
}

int main(void) {
    static const double deviation[] = { 1, 1.3, 2 };
    for (pal = 0; pal < 2; pal++) for (unsigned i = 0; i < sizeof deviation / sizeof *deviation; i++) {
        int least;
        const int clean = torn(deviation[i], 0, &least);
        CHECK(clean == 0, "%s, deviation x%.1f: %d lines of a clean picture are torn", pal ? "PAL" : "NTSC", deviation[i], clean);
        CHECK(lost == 0, "%s, deviation x%.1f: %d lines of a clean picture are lost", pal ? "PAL" : "NTSC", deviation[i], lost);
        const int burst = torn(deviation[i], 1, &least);
        CHECK(least >= 9 && burst <= 12, "%s, deviation x%.1f: %d to %d lines torn by a burst of 10", pal ? "PAL" : "NTSC", deviation[i], least, burst);
        beacon = 1;
        torn(deviation[i], 0, &least);
        beacon = 0;
        lamp = 1;
        const int dark = torn(deviation[i], 0, &least);
        CHECK(dark == 0, "%s, deviation x%.1f: %d lines with a lamp in a dark picture are torn", pal ? "PAL" : "NTSC", deviation[i], dark);
        const int both = torn(deviation[i], 1, &least);
        CHECK(least >= 9 && both <= 12, "%s, deviation x%.1f: %d to %d lines torn by a burst of 10 over the lamp", pal ? "PAL" : "NTSC", deviation[i], least, both);
        lamp = 0;
    }
    /* a weak picture is shown as it is, not the frame before's: single lines of it have a sync that noise has halved */
    for (pal = 0; pal < 2; pal++) for (weak = 0.35; weak < 0.6; weak += 0.1) {
        int least;
        weak_lost = weak_lines = 0;
        torn(1, 0, &least);
        printf("%s, noise %.2f: %.2f %% of the lines lost\n", pal ? "PAL" : "NTSC", weak, 100.0 * weak_lost / weak_lines);
        CHECK(weak_lost * 40 <= weak_lines, "%s, noise %.2f: %d of %d lines of a weak picture are lost", pal ? "PAL" : "NTSC", weak, weak_lost, weak_lines);
    }
    puts(fails ? "FAIL" : "ok");
    return fails != 0;
}
