// SPDX-License-Identifier: AGPL-3.0-or-later
/* picture.c on the host, and built for aarch64 its NEON paths: both must give the checksums in main(). */
#include "../view/picture.c"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#define WEAK_COLOUR_SUM 0x25ed0a45u
#define CALM_SUM 0x6b3cec33u

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s: ", #c); printf(__VA_ARGS__); puts(""); } } while (0)

static field_t f;
static scaler_t s;
static uint32_t argb[FIELD_H * FIELD_W];
#define STRIDE 2048
static int width, height;               /* the picture's: PIC_W x PIC_H, PIC_WIDE x PIC_H, PIC_2X_W x PIC_2X_H, PIC_SMALL_W x PIC_SMALL_H */
static uint8_t out[STRIDE * PIC_H * 3 / 2];
#define Y(row, x)  out[(row) * STRIDE + (x)]
#define UV(row, x) out[(height + (row)) * STRIDE + (x)]

static void scale(void) {
    picture_begin(&s, &f);
    picture_across(&s, &f, 0, f.h);
    picture_down(&s, &f, out, out + STRIDE * height, STRIDE, 0, height);
}
static void fill(uint32_t c) { for (int i = 0; i < FIELD_H * FIELD_W; i++) argb[i] = c; }

/* A field of one grey; lines [from, to) are torn: white, and the decoder says noise */
static void torn_field(calm_t *m, int lower, int grey, int from, int to, int noise) {
    f.h = 240; f.lower = lower;
    memset(f.c, 128, sizeof f.c);
    memset(f.noise, 0, sizeof f.noise);
    for (int l = 0; l < 240; l++) memset(f.y[l], l >= from && l < to ? 235 : grey, FIELD_W);
    for (int l = from; l < to; l++) f.noise[l] = (uint8_t)noise;
    for (int l = 0; l < 240; l += 8) field_calm(m, &f, l, l + 8);
}
static int white(void) { int n = 0; for (int l = 0; l < 240; l++) n += f.y[l][300] > 200; return n; }

static void bursts(void) {
    static calm_t m;
    torn_field(&m, 0, 60, 100, 106, 9);
    CHECK(white() == 6, "the first field has nothing to hold: %d", white());
    for (int i = 0; i < 4; i++) torn_field(&m, i & 1, 60, 0, 0, 0);
    torn_field(&m, 0, 120, 100, 106, 9);
    CHECK(white() == 0, "a burst is hidden: %d", white());
    CHECK(f.y[103][300] == 60 && f.y[106][300] == 60, "by the line of a frame ago, and the line after it: %d %d", f.y[103][300], f.y[106][300]);
    CHECK(f.y[99][300] == 120 && f.y[107][300] == 120, "the lines around it are today's: %d %d", f.y[99][300], f.y[107][300]);
    torn_field(&m, 0, 120, 100, 106, 9);
    CHECK(white() == 0, "a second time: %d", white());
    torn_field(&m, 0, 120, 100, 106, 9);
    CHECK(white() == 6, "not a third time, nothing is held for long: %d", white());
    for (int i = 0; i < 4; i++) torn_field(&m, i & 1, 120, 0, 0, 0);
    torn_field(&m, 0, 120, 100, 106, BURST_BEGIN - 1);
    CHECK(white() == 6, "a bright spot stays: %d", white());
    /* a weak transmitter: noise everywhere. Once it is, nothing is held */
    for (int i = 0; i < 8; i++) torn_field(&m, i & 1, 120, 0, 0, 0);
    torn_field(&m, 0, 120, 0, 240, 9);
    CHECK(white() >= 240 - BURST_LINES * 5 / 4, "the snow comes through at once: %d", white());
    torn_field(&m, 1, 120, 0, 240, 9);
    CHECK(white() == 240, "and then all of it: %d", white());
}

/* Every pixel across by the rule itself: cubic filter (not Native 2x), lines two at a time and one alone */
static void across_by_rule(void) {
    int bad = 0;
    for (int l0 = 0; l0 < f.h; l0 += 3) {
        picture_across(&s, &f, l0, l0 + 2 < f.h ? l0 + 2 : f.h);
        picture_across(&s, &f, l0 + 2 < f.h ? l0 + 2 : f.h, l0 + 3 < f.h ? l0 + 3 : f.h);
        for (int l = l0; l < l0 + 3 && l < f.h; l++) for (int p = 0; p < 3; p++) for (int x = 0, out_w = p ? width / 2 : width, in = p ? FIELD_W / 2 : FIELD_W; x < out_w; x++) {
            const uint8_t *src = p ? f.c[p - 1][l] : f.y[l], *got = p ? s.across_c[p - 1][l % RING] : s.across[l % RING];
            const double at = (x + 0.5) * in / out_w - 0.5;
            const int x0 = (int)floor(at);
            const taps_t t = cubic(at - x0);
            int v[4];
            for (int j = 0; j < 4; j++) { const int k = x0 - 1 + j; v[j] = src[k < 0 ? 0 : k >= in ? in - 1 : k]; }
            bad += got[x] != tap4(v[0], v[1], v[2], v[3], t.w);
        }
    }
    CHECK(!bad, "%d wide: %d pixels not by the rule", width, bad);
}

/* want: the checksum of the pictures below. In 4:3 it is that of the scaler before it had a second width; a change of the filter or of the
 * text's rule on purpose changes both */
static void pictures(int w, int h_out, uint32_t want_sum) {
    uint32_t sum = 2166136261u;
    width = w;
    height = h_out;
    picture_init(w, h_out);
    memset(&s, 0, sizeof s);

    static const struct { uint32_t c; int y, u, v; } flat[] = {
        { 0xff000000, 16, 128, 128 }, { 0xffffffff, 235, 128, 128 }, { 0xffff0000, 63, 102, 240 },
        { 0xff00ff00, 172, 42, 26 }, { 0xff0000ff, 32, 240, 118 } };
    for (unsigned i = 0; i < sizeof flat / sizeof *flat; i++) {
        fill(flat[i].c); f.h = 240; field_lines_from_argb(&f, argb, 0, 240); f.lower = i & 1; scale();
        int ok = 1;
        for (int r = 0; r < height; r++) for (int x = 0; x < width; x++) ok &= abs(Y(r, x) - flat[i].y) <= 1;
        for (int r = 0; r < height / 2; r++) for (int x = 0; x < width; x += 2)
            ok &= abs(UV(r, x) - flat[i].u) <= 1 && abs(UV(r, x + 1) - flat[i].v) <= 1;
        CHECK(ok, "flat %08x: got %d %d %d", flat[i].c, Y(500, 700), UV(250, 700), UV(250, 701));
    }

    /* A field that grows: the same picture as from the whole one, although the lines to come hold rubbish, and no row waits
     * for a line more than its filter needs */
    for (int v = 0; v < 8; v++) {
        static field_t all;
        static scaler_t g;
        static uint8_t want[STRIDE * PIC_H * 3 / 2], got[sizeof want];
        all.h = v & 1 ? 288 : 240; all.lower = v >> 1 & 1;
        for (int l = 0; l < all.h; l++) for (int x = 0; x < FIELD_W; x++) {
            all.y[l][x] = (x / 9 + l / 5) % 4 == 0 ? (x / 3 % 3 ? 235 : 20) : (uint8_t)(rand() % 200 + 20);
            all.c[0][l][x / 2] = (uint8_t)rand(); all.c[1][l][x / 2] = (uint8_t)rand();
        }
        memset(&g, 0, sizeof g);
        picture_begin(&g, &all);
        g.osd = v >> 2 & 1;
        picture_across(&g, &all, 0, all.h);
        picture_down(&g, &all, want, want + STRIDE * height, STRIDE, 0, height);
        f = all;
        memset(f.y, 0x77, sizeof f.y); memset(f.c, 0x77, sizeof f.c);
        memset(&g, 0x77, sizeof g);
        memset(&g.white, 0, sizeof g.white); g.h = 0;
        picture_begin(&g, &f);
        g.osd = v >> 2 & 1;
        int rows = 0, waits = 0;
        for (int l = 0, e; l < f.h; l = e) {
            e = l + 1 + rand() % 6;
            if (e > f.h) e = f.h;
            memcpy(f.y[l], all.y[l], (size_t)(e - l) * FIELD_W);
            for (int p = 0; p < 2; p++) memcpy(f.c[p][l], all.c[p][l], (size_t)(e - l) * FIELD_W / 2);
            picture_across(&g, &f, l, e);
            const int r = picture_ready(&g, &f, rows, e);
            if (r > rows) picture_down(&g, &f, got, got + STRIDE * height, STRIDE, rows, r);
            rows = r;
            if (e < f.h && e - rows * f.h / height > 3) waits++;
        }
        CHECK(rows == height && !waits, "%d lines, lower %d: %d rows, %d times more than 3 lines behind", f.h, f.lower, rows, waits);
        int bad = 0;
        for (int r = 0; r < height * 3 / 2; r++) bad += memcmp(want + r * STRIDE, got + r * STRIDE, width) != 0;
        CHECK(!bad, "%d lines, lower %d, text %d: %d rows differ", f.h, f.lower, g.osd, bad);
    }

    /* A slope seen by both fields of one frame must land on the same rows: no bobbing */
    for (int h = 240; h <= 288; h += 48) {
        int at[2][PIC_H];
        for (int lower = 0; lower < 2; lower++) {
            f.h = h; f.lower = lower;
            for (int l = 0; l < h; l++) memset(f.y[l], 16 + (2 * l + lower) * 200 / (2 * h), FIELD_W);
            memset(f.c, 128, sizeof f.c);
            scale();
            for (int r = 0; r < height; r++) at[lower][r] = Y(r, 720);
        }
        int worst = 0;
        for (int r = 12; r < height - 12; r++) { int d = abs(at[0][r] - at[1][r]); if (d > worst) worst = d; }
        CHECK(worst <= 1, "h=%d: the fields differ by %d", h, worst);
    }

    /* Noise: edges stay inside the picture, and a checksum to compare C with NEON */
    unsigned seed = 1;
    for (int i = 0; i < FIELD_H * FIELD_W; i++) { seed = seed * 1103515245u + 12345u; argb[i] = seed ^ (seed >> 13); }
    for (int h = 240; h <= 288; h += 48) for (int lower = 0; lower < 2; lower++) for (int text = 0; text < 2; text++) {
        memset(out, 7, sizeof out);
        f.h = h; field_lines_from_argb(&f, argb, 0, h); f.lower = lower;
        for (int l = 10; l < h; l += 20) for (int x = 40; x < 600; x += 50) for (int k = 0; k < 6; k++) {       /* the OSD's text: white, black edges */
            memset(&f.y[l + k][x], 16, 9); memset(&f.y[l + k][x + 2], 235, 5);
        }
        picture_begin(&s, &f);
        s.osd = text ? OSD_SURE : -OSD_SURE;
        if (width != PIC_2X_W) across_by_rule();
        picture_across(&s, &f, 0, h);
        picture_down(&s, &f, out, out + STRIDE * height, STRIDE, 0, height);
        int ok = 1;
        for (int r = 0; r < height * 3 / 2; r++) for (int x = width; x < STRIDE; x++) ok &= out[r * STRIDE + x] == 7;
        CHECK(ok, "wrote outside the picture");
        for (int r = 0; r < height * 3 / 2; r++) for (int x = 0; x < width; x++) sum = (sum ^ out[r * STRIDE + x]) * 16777619u;
    }
    CHECK(sum == want_sum, "%dx%d: checksum %08x, not %08x", width, height, sum, want_sum);

    struct timespec a, b;
    clock_gettime(CLOCK_MONOTONIC, &a);
    for (int i = 0; i < 50; i++) { f.h = 240; field_lines_from_argb(&f, argb, 0, 240); scale(); }
    clock_gettime(CLOCK_MONOTONIC, &b);
    fprintf(stderr, "%dx%d: %.2f ms per field\n", width, height, ((b.tv_sec - a.tv_sec) * 1e3 + (b.tv_nsec - a.tv_nsec) / 1e6) / 50);
}

/* ---- grain and sparks ---- */
static uint32_t rs = 12345u;
static int rnd(void) { rs = rs * 1103515245u + 12345u; return (int)(rs >> 16 & 0x7fff); }
static double gauss(void) { double a = (rnd() + 1) / 32769.0, b = rnd() / 32768.0; return sqrt(-2 * log(a)) * cos(6.283185307 * b); }
static int clampi(int v) { return v < 0 ? 0 : v > 255 ? 255 : v; }
/* a field of a picture (pic(l, x)) with noise of sd codes, the decoder's tip noise saying so */
static void noisy_field(int lower, double sd, int (*pic)(int, int, int), int t) {
    f.h = 240; f.lower = lower;
    memset(f.noise, 0, sizeof f.noise); memset(f.click, 0, sizeof f.click);
    for (int l = 0; l < 240; l++) { f.tip[l] = (uint8_t)(sd / 1.9 * 4 > 255 ? 255 : sd / 1.9 * 4);   /* the tip's noise is the picture's / 1.9 */
        for (int x = 0; x < FIELD_W; x++) f.y[l][x] = (uint8_t)clampi(pic(l, x, t) + (int)lrint(sd * gauss()));
        for (int x = 0; x < FIELD_W / 2; x++) f.c[0][l][x] = f.c[1][l][x] = (uint8_t)clampi(128 + (int)lrint(sd * gauss())); }
}
static void calm_all(calm_t *m) { for (int l = 0; l < 240; l += 8) field_calm(m, &f, l, l + 8); }
static int flat_pic(int l, int x, int t) { (void)l; (void)x; (void)t; return 120; }
/* a 20-code step moving 4 pixels a field to the right */
static int step_pic(int l, int x, int t) { (void)l; return x < 200 + 4 * t ? 140 : 120; }
static double rms_vs(int (*pic)(int, int, int), int t) { double e = 0; long n = 0; for (int l = 20; l < 220; l++) for (int x = 40; x < 600; x++) { const double d = f.y[l][x] - pic(l, x, t); e += d * d; n++; } return sqrt(e / n); }

static void grain(void) {
    /* checksum of the mixing over noisy fields at three noise levels: the same on the host and with NEON */
    { static calm_t m; uint32_t sum = 2166136261u; rs = 7;
      for (int i = 0; i < 24; i++) { noisy_field(i & 1, i < 8 ? 2 : i < 16 ? 9 : 30, step_pic, i); calm_all(&m);
          for (int l = 0; l < 240; l++) for (int x = 0; x < FIELD_W; x++) sum = (sum ^ f.y[l][x]) * 16777619u;
          for (int l = 0; l < 240; l++) for (int x = 0; x < FIELD_W / 2; x++) sum = (sum ^ f.c[0][l][x] ^ (uint32_t)f.c[1][l][x] << 8) * 16777619u; }
      CHECK(sum == CALM_SUM, "mixing checksum %08x, not %08x", sum, CALM_SUM); }
    /* a still picture: less grain, clean or noisy (the reach follows the noise) */
    for (int k = 0; k < 2; k++) { static calm_t m; const double sd = k ? 25 : 4; memset(&m, 0, sizeof m); rs = 11;
        for (int i = 0; i < 12; i++) { noisy_field(i & 1, sd, flat_pic, i); calm_all(&m); }
        const double r = rms_vs(flat_pic, 0);
        CHECK(r < sd * (k ? 0.92 : 0.65), "still, noise %.0f: %.2f left", sd, r); }
    /* a moving 20-code step at a weak signal (noise 25): what is left of the last frame behind it is small against the
     * noise (offline: recv/NOTES.md) */
    { static calm_t m; rs = 13; double behind = 0; int nb = 0;
      for (int i = 0; i < 16; i++) { noisy_field(i & 1, 25, step_pic, i); calm_all(&m);
          if (i >= 8) for (int l = 20; l < 220; l++) for (int x = 200 + 4 * i - 2 * 4; x < 200 + 4 * i; x++) { behind += 140 - f.y[l][x]; nb++; } }
      behind /= nb;
      CHECK(behind < 2, "a 20-code step leaves %.1f codes of the last frame behind it", behind); }
}

/* a field with one dark dot (a click) at (l, x), marked or not; mark_only: the mark without the dot */
static void dot_field(calm_t *m, int lower, int grey, int l0, int x0, int dot, int mark) {
    f.h = 240; f.lower = lower;
    memset(f.noise, 0, sizeof f.noise); memset(f.tip, 0, sizeof f.tip); memset(f.click, 0, sizeof f.click);
    memset(f.y, grey, sizeof f.y); memset(f.c, 128, sizeof f.c);
    if (dot) for (int x = x0; x < x0 + 3; x++) f.y[l0][x] = 20;
    if (mark) for (int x = x0 - 2; x < x0 + 5; x++) f.click[l0][x >> 3] |= (uint8_t)(1u << (x & 7));
    calm_all(m);
}
static void sparks(void) {
    static calm_t m;
    for (int i = 0; i < 4; i++) dot_field(&m, i & 1, 200, 0, 0, 0, 0);
    dot_field(&m, 0, 200, 100, 300, 1, 1);
    CHECK(f.y[100][301] > 150, "a marked click is mended: %d", f.y[100][301]);
    dot_field(&m, 1, 200, 100, 300, 1, 0);
    CHECK(f.y[100][301] < 100, "a dot without a mark stays: %d", f.y[100][301]);
    /* a dark stroke the decoder marks in every field (a far-deviating VTX's text) is picture: kept from the second on */
    dot_field(&m, 0, 200, 120, 400, 1, 1);
    dot_field(&m, 1, 200, 0, 0, 0, 0);
    dot_field(&m, 0, 200, 120, 400, 1, 1);
    CHECK(f.y[120][401] < 100, "a mark at the same place as in the last field of this parity: not mended: %d", f.y[120][401]);
    /* nothing mended is carried on: after strong -> marks everywhere -> strong, a thin white line is back at once */
    static calm_t w;
    for (int i = 0; i < 6; i++) { dot_field(&w, i & 1, 60, 0, 0, 0, 0); for (int x = 100; x < 110; x++) f.y[50][x] = 235; }
    for (int i = 0; i < 6; i++) { f.h = 240; f.lower = i & 1; memset(f.noise, 0, sizeof f.noise); memset(f.tip, 0, sizeof f.tip);
        memset(f.click, 0xff, sizeof f.click); memset(f.y, 60, sizeof f.y); memset(f.c, 128, sizeof f.c);
        for (int x = 100; x < 110; x++) f.y[50][x] = 235;
        calm_all(&w);
        CHECK(f.y[50][105] > 200, "a line marked from end to end is left alone, field %d: %d", i, f.y[50][105]); }
}

/* picture_calm: Off is the stock path; the edge limiter takes a camera's paired overshoot off a horizontal edge and
 * leaves thin lines and the OSD's text alone; colour fades in the dark; chunks give the whole field's result; and a
 * checksum to compare C with NEON */
static void calm_lines(calm_t *m, field_t *g, int chunk, int *limits_ok) {
    for (int l = 0, done = 0; l < g->h || done < g->h;) {
        const int e = l + chunk < g->h ? l + chunk : g->h;
        const int fin = field_calm(m, g, l, e);
        if (fin < done || fin > e || (e < g->h && g_picture_calm == PICTURE_CALM_EDGES && fin > e - 2) ||
            (g_picture_calm != PICTURE_CALM_EDGES && fin != e)) *limits_ok = 0;
        done = fin;
        if (l == e) break;
        l = e;
    }
}

static void picture_calm(void) {
    static calm_t m;
    static field_t g, in;
    int limits = 1;
    g_picture_calm = PICTURE_CALM_EDGES;
    memset(&m, 0, sizeof m);
    memset(&g, 0, sizeof g);
    g.h = 240;
    memset(g.y, 100, sizeof g.y);
    memset(g.c, 128, sizeof g.c);
    for (int l = 0; l < 240; l++) {
        /* x 0..199: a camera's peaked edge, 100 above, 61 below */
        memset(&g.y[l][0], l < 50 ? 100 : l == 50 ? 128 : l == 51 ? 34 : 61, 200);
        /* x 208..303: thin bright lines on an even ground (line 200; line 80 with a dark one under it); one on an edge (line 120 above 40); a thin dark line
         * on an edge (line 160, 100 above, 180 below) */
        memset(&g.y[l][208], l == 80 || l == 200 ? 160 : l == 81 ? 40 : 100, 96);
        if (l >= 110 && l < 130) memset(&g.y[l][208], l < 120 ? 100 : l == 120 ? 160 : 40, 96);
        if (l >= 150 && l < 170) memset(&g.y[l][208], l < 160 ? 100 : l == 160 ? 30 : 180, 96);
    }
    /* x 320..639: OSD text, one-line white strokes with black edges above and below, a little dimmer than full white */
    for (int l = 20; l < 220; l += 10) for (int x = 320; x < 640; x += 16) {
        memset(&g.y[l][x], 16, 12); memset(&g.y[l + 1][x], 16, 12); memset(&g.y[l + 1][x + 2], 230, 8);
        memset(&g.y[l + 2][x], 16, 12);
    }
    in = g;
    calm_lines(&m, &g, 8, &limits);
    CHECK(limits, "the limit field_calm returns");
    CHECK(g.y[50][100] == 100 && g.y[51][100] == 61 && g.y[49][100] == 100 && g.y[52][100] == 61,
          "a peaked edge goes flat: %d %d %d %d", g.y[49][100], g.y[50][100], g.y[51][100], g.y[52][100]);
    int moved = 0;
    for (int l = 0; l < 240; l++) for (int x = 208; x < 640; x++) moved += g.y[l][x] != in.y[l][x];
    CHECK(!moved, "thin lines and the OSD stay: %d pixels moved", moved);

    /* colour in the dark: a quarter of it at Y 32 and below, all of it from Y 64 */
    g_picture_calm = PICTURE_CALM_COLOUR;
    memset(&m, 0, sizeof m);
    for (int l = 0; l < 240; l++) memset(g.y[l], l < 120 ? 20 : 64, FIELD_W);
    memset(g.c, 200, sizeof g.c);
    calm_lines(&m, &g, 8, &limits);
    CHECK(g.c[0][60][100] == 146 && g.c[1][60][100] == 146 && g.c[0][180][100] == 200, "dark colour: %d %d %d",
          g.c[0][60][100], g.c[1][60][100], g.c[0][180][100]);

    /* noise, three frames of each mode: chunks of 3 and 8 lines give the whole field's picture; the checksum is C's and
     * NEON's */
    uint32_t sum = 2166136261u;
    for (int mode = PICTURE_CALM_OFF; mode <= PICTURE_CALM_EDGES; mode++) {
        static calm_t a, b, c;
        static field_t fa, fb, fc;
        memset(&a, 0, sizeof a); memset(&b, 0, sizeof b); memset(&c, 0, sizeof c);
        g_picture_calm = mode;
        unsigned seed = 7;
        int bad = 0;
        for (int fr = 0; fr < 6; fr++) {
            fa.h = 240; fa.lower = fr & 1;
            for (int l = 0; l < 240; l++) fa.tip[l] = (uint8_t)(l * 7 % 120);     /* the reach follows the noise */
            for (int l = 0; l < 240; l++) for (int x = 0; x < FIELD_W; x++) {
                seed = seed * 1103515245u + 12345u;
                const int base = (x / 40 + l / 12) % 3 * 60 + 30 + (l % 12 == 0 ? 30 : 0);
                fa.y[l][x] = (uint8_t)(base + (int)(seed >> 28) - 8);
                if (!(x & 1)) fa.c[0][l][x / 2] = (uint8_t)(128 + (int)(seed >> 25 & 63) - 32);
                if (!(x & 1)) fa.c[1][l][x / 2] = (uint8_t)(128 + (int)(seed >> 19 & 63) - 32);
            }
            fb = fa; fc = fa;
            const int lim = field_calm(&a, &fa, 0, 240);
            calm_lines(&b, &fb, 8, &limits);
            calm_lines(&c, &fc, 3, &limits);
            bad += lim != 240 || memcmp(&fa.y, &fb.y, sizeof fa.y) || memcmp(&fa.c, &fb.c, sizeof fa.c) ||
                   memcmp(&fa.y, &fc.y, sizeof fa.y) || memcmp(&fa.c, &fc.c, sizeof fa.c);
            for (int l = 0; l < 240; l++) {
                for (int x = 0; x < FIELD_W; x++) sum = (sum ^ fa.y[l][x]) * 16777619u;
                for (int x = 0; x < FIELD_W / 2; x++) sum = (sum ^ fa.c[0][l][x] ^ (uint32_t)fa.c[1][l][x] << 8) * 16777619u;
            }
        }
        CHECK(!bad, "mode %d: %d frames differ between whole fields and chunks", mode, bad);
    }
    CHECK(limits, "the limit field_calm returns, in chunks");
    CHECK(sum == 0x1c41e6b5u, "picture_calm checksum %08x", sum);
    g_picture_calm = PICTURE_CALM_OFF;
}

/* White text with black edges over a moving picture, as an OSD chip draws it: one field line higher in the lower field.
 * The scaler has to notice by itself and keep the text on the same rows. */
static void text_steady(void) {
    static scaler_t s;
    picture_init(PIC_W, PIC_H);
    memset(&s, 0, sizeof s);
    double at[2] = { 0, 0 };
    for (int k = 0; k < 60; k++) {
        f.h = 240; f.lower = k & 1;
        memset(f.c, 128, sizeof f.c);
        for (int l = 0; l < 240; l++) for (int x = 0; x < FIELD_W; x++) f.y[l][x] = (uint8_t)(70 + ((x + 3 * k) / 16 + l / 12) % 5 * 10);
        for (int top = 30; top < 210; top += 30) for (int l = top; l < top + 9; l++) for (int x = 40; x < 600; x += 24) for (int i = -2; i < 8; i++)
            f.y[l - f.lower][x + i] = i < 0 || i > 5 || l == top || l == top + 8 ? 8 : 235;
        picture_begin(&s, &f);
        picture_across(&s, &f, 0, 240);
        picture_down(&s, &f, out, out + STRIDE * PIC_H, STRIDE, 0, PIC_H);
        double sum = 0, wt = 0;
        for (int r = 100 * PIC_H / 240; r < 140 * PIC_H / 240; r++) for (int x = 0; x < PIC_W; x++) { const int v = Y(r, x) - 190; if (v > 0) { sum += (double)r * v; wt += v; } }
        if (k >= 40) at[f.lower] += sum / wt / 10;
    }
    CHECK(s.osd > 0, "the text is not recognised: %d", s.osd);
    CHECK(fabs(at[1] - at[0]) < 0.5, "text moves %.2f rows between the fields", fabs(at[1] - at[0]));
}

/* A weak signal's colour: a flat colour's faint part survives its noise once it is averaged, grey stays grey, a colour that
 * moves leaves nothing behind it, and a held line shows the frame before's. The noise is as smooth as the decoder leaves it. */
static void weak_field_of(int lower, int spread, int core, int cb, int cr, int from, int to) {
    f.h = 240; f.lower = lower;
    memset(f.noise, 0, sizeof f.noise); memset(f.click, 0, sizeof f.click); memset(f.y, 100, sizeof f.y);
    memset(f.tip, 60, sizeof f.tip); memset(f.colour, spread, sizeof f.colour); memset(f.core, core, sizeof f.core);
    for (int l = 0; l < 240; l++) for (int p = 0; p < 2; p++) {
        double z = 0, w[8] = { 0 };
        for (int x = -8; x < FIELD_W / 2; x++) {
            z -= w[(x + 8) & 7]; w[(x + 8) & 7] = gauss(); z += w[(x + 8) & 7];
            if (x >= 0) f.c[p][l][x] = (uint8_t)clampi(128 + (x >= from && x < to ? (p ? cr : cb) : 0) + (int)lrint(spread / 4.0 * 0.85 * z / sqrt(8)));
        }
    }
}
static double colour_mean(int from, int to, double *spread) {
    double a = 0, b = 0, q = 0; long n = 0;
    for (int l = 20; l < 220; l++) for (int x = from; x < to; x++, n++) { const double u = f.c[0][l][x] - 128.0, v = f.c[1][l][x] - 128.0; a += u; b += v; q += u * u + v * v; }
    a /= n; b /= n; *spread = sqrt(q / n - a * a - b * b);
    return hypot(a, b);
}
static void weak_colour(void) {
    { static calm_t m; uint32_t sum = 2166136261u; rs = 17;         /* the same on the host and with NEON */
      for (int i = 0; i < 24; i++) { weak_field_of(i & 1, 1 + 13 * (i % 4), i % 14, 40 - 3 * i, 5 * i - 60, 3 * i, 200 + i);
          if (i > 15) for (int l = 0; l < 240; l += 7) f.noise[l] = LOST_NOISE;
          g_calm = i % 5 != 4; calm_all(&m); g_calm = 1;
          for (int l = 0; l < 240; l++) for (int x = 0; x < FIELD_W / 2; x++) sum = (sum ^ f.c[0][l][x] ^ (uint32_t)f.c[1][l][x] << 8) * 16777619u; }
      CHECK(sum == WEAK_COLOUR_SUM, "weak colour checksum %08x, not %08x", sum, WEAK_COLOUR_SUM); }
    static calm_t m; double sd; rs = 19;
    /* 6 codes of noise, a colour 12 codes strong (cored field by field as before: 12 - 1.05 x 11, nothing) */
    for (int i = 0; i < 16; i++) { weak_field_of(i & 1, 24, 11, -9, 8, 0, FIELD_W / 2); calm_all(&m); }
    const double kept = colour_mean(20, 300, &sd);
    CHECK(kept > 0.6 * hypot(9, 8) && sd < 4, "a faint colour of %.1f: %.1f left, noise %.1f", hypot(9, 8), kept, sd);
    memset(&m, 0, sizeof m);
    for (int i = 0; i < 16; i++) { weak_field_of(i & 1, 24, 11, 0, 0, 0, 0); calm_all(&m); }
    const double grey = colour_mean(20, 300, &sd);
    CHECK(grey < 0.5 && sd < 2.2, "grey: colour %.1f, noise %.1f", grey, sd);
    /* a strong colour that goes from one frame to the next */
    memset(&m, 0, sizeof m);
    for (int i = 0; i < 12; i++) { weak_field_of(i & 1, 24, 11, -40, 40, 100, 200); calm_all(&m); }
    for (int i = 0; i < 2; i++) { weak_field_of(i & 1, 24, 11, 0, 0, 0, 0); calm_all(&m); }
    const double left = colour_mean(110, 190, &sd);
    CHECK(left < 3, "a colour of 57 that has gone leaves %.1f behind", left);
    /* lost lines show the colour of the frame before */
    memset(&m, 0, sizeof m);
    for (int i = 0; i < 12; i++) { weak_field_of(i & 1, 24, 11, -40, 40, 0, FIELD_W / 2); calm_all(&m); }
    for (int i = 0; i < 2; i++) { weak_field_of(i & 1, 24, 11, 0, 0, 0, 0); memset(f.noise, LOST_NOISE, sizeof f.noise); calm_all(&m); }
    const double held = colour_mean(20, 300, &sd);
    CHECK(held > 45, "lost lines: %.1f of a colour of 57", held);
    /* and look the same when the decoder, with temporal_filter just off, takes the faint colour out itself again */
    double still[2];
    for (int off = 0; off < 2; off++) {
        memset(&m, 0, sizeof m); rs = 23;
        for (int i = 0; i < 12; i++) { weak_field_of(i & 1, 24, 11, 0, 0, 0, 0); calm_all(&m); }
        g_calm = !off;
        for (int i = 0; i < 2; i++) { weak_field_of(i & 1, off ? 0 : 24, 11, 0, 0, 0, 0); memset(f.noise, LOST_NOISE, sizeof f.noise); calm_all(&m); }
        g_calm = 1;
        (void)colour_mean(20, 300, &still[off]);
    }
    CHECK(fabs(still[0] - still[1]) < 0.01, "grey lines held: noise %.1f, with temporal_filter off %.1f", still[0], still[1]);
    /* Switch off temporal colour processing just as a line tears. */
    memset(&m, 0, sizeof m);
    weak_field_of(0, 24, 11, 3, 4, 0, FIELD_W / 2);
    for (int x = 0; x < 256; x++) {
        f.c[0][30][x] = (uint8_t)x;
        f.c[1][30][x] = (uint8_t)(255 - x);
    }
    calm_all(&m);
    uint8_t displayed[2][FIELD_W / 2];
    for (int p = 0; p < 2; p++) memcpy(displayed[p], f.c[p][30], FIELD_W / 2);
    for (int i = 0; i < 2; i++) {
        g_calm = !i;
        weak_field_of(0, i ? 0 : 31, 13, 0, 0, 0, 0);
        f.noise[30] = LOST_NOISE;
        calm_all(&m);
        for (int p = 0; p < 2; p++)
            CHECK(!memcmp(displayed[p], f.c[p][30], FIELD_W / 2), "hold %d plane %d lost displayed colour", i, p);
    }
    g_calm = 1;
    memset(f.colour, 0, sizeof f.colour);
    printf("weak colour: %.1f of 12.0 kept, grey %.1f, %.1f left behind, %.1f held\n", kept, grey, left, held);
}

int main(void) {
    pictures(PIC_W, PIC_H, 0xfab9dd1du);
    pictures(PIC_WIDE, PIC_H, 0xdc6c90a7u);
    pictures(PIC_2X_W, PIC_2X_H, 0x17661987u);
    pictures(PIC_SMALL_W, PIC_SMALL_H, 0x5820bc81u);

    /* Field order */
    parity_t p = { 0 };
    int bad = 0;
    for (int i = 0; i < 200; i++) {
        int got = parity_next(&p, i % 37 == 30 ? 0.5f : (i & 1) ? 0.21f : 0.71f);
        if (i > 20) bad += got != (i & 1);
    }
    CHECK(!bad, "interlaced: %d wrong", bad);
    for (int i = 0; i < 60; i++) { int got = parity_next(&p, 0.21f); if (i > 40) bad += got != 1; }
    CHECK(!bad, "progressive: %d wrong", bad);

    bursts();
    grain();
    weak_colour();
    sparks();
    picture_calm();
    text_steady();

    puts(fails ? "FAIL" : "ok");
    return fails != 0;
}
