// SPDX-License-Identifier: AGPL-3.0-or-later
/* The film look: Off leaves the decoded fields as they were, the curve's shape, the hue under the colour roll-off,
 * the channels it keeps where the stock pack clips them, and the NEON kernel against the C one. Picture calm on the
 * same fields gives the picture it gave with picture tuning's sliders neutral. */
#include "../view/settings.c"
#include "../view/picture.c"
#include "../view/grain.c"
#include "../view/fm_cvbs_demod.c"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* Film Off: the synthetic signal below decoded by upstream 76e1005 (C build). */
#define OFF_SUM  0x5769043eu
/* Off as upstream 21d409b gives it; Colour and Colour + edges on the same decoder (C build). They moved with its
 * 7bcaaa7. */
static const uint32_t CALM_SUM[3] = { 0x38aa5c8bu, 0x1c044e96u, 0x65958cbeu };
/* film_pixels() over the random lines of kernel() */
#define LINE_SUM 0x7ff3ec63u
/* The fitted Soft and Strong (film_fit[]): the flat look designed as candidate G, gain 0.82 around 0.40, knees 0.06 and
 * 0.15, colour 1.00 - 0.30; gain 0.72 around 0.38, knees 0.06 and 0.20, colour 1.00 - 0.35 */
#define TABLE_SUM 0x140d6d56u

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s: ", #c); printf(__VA_ARGS__); puts(""); } } while (0)

static uint32_t rng = 0x2468ace1u;
static uint32_t next(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }
static int rnd(int lo, int hi) { return lo + (int)(next() % (uint32_t)(hi - lo + 1)); }
static uint32_t fnv(uint32_t h, const uint8_t *p, size_t n) {
    for (size_t i = 0; i < n; i++) h = (h ^ p[i]) * 16777619u;
    return h;
}

/* ---- Decoded fields: NTSC at 15.36 MHz over the FM phase stream, a grey ramp from below black to above white in the
 * upper half, colour bars and a white patch in the lower ---- */
#define FS     15360000.0
#define FSC    (1e6 * 315.0 / 88.0)
#define LINE   (227.5 / FSC)
#define FIELD  (262.5 * LINE)
#define FIELDS 14
#define WARM   6

static double composite(double t) {
    const double tf = fmod(t, FIELD), h = fmod(t, LINE), us = h * 1e6, wt = 2 * M_PI * FSC * t;
    if (tf < 3 * LINE) return fmod(tf, LINE / 2) < 27.1e-6 ? -40 : 0;
    if (us < 4.7) return -40;
    if (us > 5.6 && us < 7.8) return -20 * cos(wt);
    if (tf < 20 * LINE || us < 10.5 || us > 62) return 0;
    const double across = (us - 10.5) / 51.5;
    if (tf < 140 * LINE) return -10 + 125 * across;
    if (across > 0.85) return 108;
    const double hue = (int)(across * 6) * M_PI / 3;
    return 55 + 30 * (cos(hue) * cos(wt) - sin(hue) * sin(wt));
}

#define NEUTRAL_TUNE { .contrast = 100, .saturation = 100 }
static const cvbs_tune_t NEUTRAL = NEUTRAL_TUNE;
static cvbs_tune_t moved = NEUTRAL_TUNE;

/* One hash per field after the warm-up; the look is `first` with the sliders as `moved`, and `then` with neutral ones
 * from the field after field `at` ends */
static void fields(int first, int then, int at, uint32_t *sums) {
    static fm_cvbs_demod_t d;
    static uint8_t buf[4096];
    fm_cvbs_init(&d, 15360000, 1);
    d.film = first;
    d.tune = moved;
    double phase = 0;
    rng = 0x2468ace1u;
    for (long n = 0, field = 0; field < FIELDS;) {
        for (int i = 0; i < 4096; i++, n++) {
            phase += -0.3 + 0.858 / 40 * composite(n / FS);
            const double noise = ((int)(next() & 1023) - 512) / 512.0 * 0.04;
            buf[i] = (uint8_t)(int)lround((phase + noise) * 256 / (2 * M_PI));
        }
        if (fm_cvbs_process_phase8(&d, buf, 4096) <= 0) continue;
        if (field >= WARM) {
            uint32_t h = fnv(2166136261u, &d.out_y[0][0], sizeof d.out_y);
            sums[field - WARM] = fnv(h, &d.out_c[0][0][0], sizeof d.out_c);
        }
        field++;
        if (field == at) {
            d.film = then;
            d.tune = NEUTRAL;
        }
    }
}

static void decoded(void) {
    static uint32_t off[FIELDS - WARM], look[3][FIELDS - WARM], live[FIELDS - WARM];
    fields(CVBS_FILM_OFF, CVBS_FILM_OFF, -1, off);
    uint32_t all = 2166136261u;
    for (int i = 0; i < FIELDS - WARM; i++) all = fnv(all, (const uint8_t *)&off[i], sizeof off[i]);
    printf("film Off fields %08x\n", all);
    CHECK(all == OFF_SUM, "film Off fields %08x, main's %08x", all, OFF_SUM);
    for (int f = 0; f < 3; f++) {
        fields(CVBS_FILM_SOFT + f, CVBS_FILM_SOFT + f, -1, look[f]);
        for (int i = 0; i < FIELDS - WARM; i++) CHECK(look[f][i] != off[i], "film %d field %d is the Off one", f + 1, i);
        for (int g = 0; g < f; g++)
            for (int i = 0; i < FIELDS - WARM; i++)
                CHECK(look[f][i] != look[g][i], "film %d matches %d at field %d", f + 1, g + 1, i);
    }
    /* The field after a live change to Off is Off's, nothing stays. */
    for (int f = CVBS_FILM_STRONG; f <= CVBS_FILM_SKY; f++) {
        fields(f, CVBS_FILM_OFF, WARM + 3, live);
        for (int i = 0; i < 3; i++) CHECK(live[i] == look[f - 1][i], "film %d field %d before the change", f, i);
        for (int i = 4; i < FIELDS - WARM; i++) CHECK(live[i] == off[i], "field %d after film %d is not Off's", i, f);
    }
    moved.contrast = 85;
    fields(CVBS_FILM_OFF, CVBS_FILM_OFF, WARM + 3, live);
    for (int i = 0; i < 3; i++) CHECK(live[i] != off[i], "the contrast slider does nothing in field %d", i);
    for (int i = 4; i < FIELDS - WARM; i++) CHECK(live[i] == off[i], "field %d after the slider is back is not Off's", i);
    moved = NEUTRAL;
}

static analog_settings_t conf(const char *text) {
    char path[] = "/tmp/tg-film-XXXXXX";
    const int fd = mkstemp(path);
    if (fd < 0 || write(fd, text, strlen(text)) != (ssize_t)strlen(text)) abort();
    close(fd);
    analog_settings_t s;
    settings_read(path, &s);
    unlink(path);
    return s;
}

/* The fields above, set up from a saved file as view.c does, through field_calm() and field_grain() as the scaler takes
 * them. g_left: the noise left in the ramp, codes rms */
static double g_amp = 0.04, g_left;
static uint32_t calm_fields(const char *text) {
    static fm_cvbs_demod_t d;
    static calm_t m;
    static grain_t gr;
    static field_t f;
    static uint8_t buf[4096];
    const analog_settings_t s = conf(text);
    int lowpass = 0, follow = 0;
    fm_cvbs_init(&d, 15360000, 1);
    settings_apply(&s, &d.despike, &d.steady_black, &g_calm, &lowpass, &follow, &d.flywheel, &g_hold_lost, &g_grain);
    settings_look(&s, &g_picture_calm, &d.chroma_lp, &d.film, &d.tune);
    d.late_core = g_calm;
    memset(&m, 0, sizeof m);
    double phase = 0;
    uint32_t sum = 2166136261u;
    rng = 0x2468ace1u;
    for (long n = 0, field = 0; field < FIELDS;) {
        for (int i = 0; i < 4096; i++, n++) {
            phase += -0.3 + 0.858 / 40 * composite(n / FS);
            const double noise = ((int)(next() & 1023) - 512) / 512.0 * g_amp;
            buf[i] = (uint8_t)(int)lround((phase + noise) * 256 / (2 * M_PI));
        }
        if (fm_cvbs_process_phase8(&d, buf, 4096) <= 0) continue;
        f.h = d.out_h == 288 ? 288 : 240;
        f.lower = field & 1;
        memcpy(f.y, d.out_y, sizeof f.y);
        memcpy(f.c, d.out_c, sizeof f.c);
        memcpy(f.noise, d.line_noise, sizeof f.noise);
        memcpy(f.tip, d.tip_noise, sizeof f.tip);
        memcpy(f.click, d.click, sizeof f.click);
        memcpy(f.colour, d.line_colour, sizeof f.colour);
        memcpy(f.core, d.line_core, sizeof f.core);
        for (int l = 0, done = 0; l < f.h; l += 8) {
            const int final = field_calm(&m, &f, l, l + 8 < f.h ? l + 8 : f.h);
            field_grain(&gr, &f, done, final);
            done = final;
        }
        if (field >= WARM) sum = fnv(fnv(sum, &f.y[0][0], sizeof f.y), &f.c[0][0][0], sizeof f.c);
        field++;
    }
    double v = 0;
    for (int x = 200; x < 280; x++) {
        double a = 0, q = 0;
        for (int l = 20; l < 110; l++) { a += f.y[l][x]; q += (double)f.y[l][x] * f.y[l][x]; }
        v += (q / 90 - a / 90 * a / 90) / 80;
    }
    g_left = sqrt(v);
    return sum;
}

/* picture_calm alone, from the owner's file and from one without the keys picture tuning had: the picture of
 * picture tuning On with neutral sliders, for each value */
static void calm_kept(void) {
    static const char *const mode[3] = { "Off", "Colour", "Colour + edges" };
    for (int i = 0; i < 3; i++) {
        char old[256], now[64];
        snprintf(old, sizeof old, "picture_tuning=On\nsaturation=100\ncontrast=100\nbrightness=0\ngamma=100\npicture_calm=%s\n", mode[i]);
        snprintf(now, sizeof now, "picture_calm=%s\n", mode[i]);
        const uint32_t a = calm_fields(old), b = calm_fields(now);
        printf("picture_calm %s fields %08x\n", mode[i], a);
        CHECK(a == CALM_SUM[i] && b == CALM_SUM[i], "picture_calm %s fields %08x and %08x, before %08x", mode[i], a, b, CALM_SUM[i]);
    }
}

/* The film and the contrast slider scale the noise with the picture: the grain filter has to take out its share of it */
static void grain_with_a_look(void) {
    static const char *const look[] = { "", "film=Soft\n", "film=Strong\n", "film=Skyzone\n", "contrast=150\n", "contrast=50\n" };
    g_amp = 0.12;
    for (int i = 0; i < 6; i++) {
        double left[2];
        for (int on = 0; on < 2; on++) {
            char text[64];
            snprintf(text, sizeof text, "%sgrain_filter=%d\n", look[i], on);
            calm_fields(text);
            left[on] = g_left;
        }
        printf("noise with \"%.*s\": %.2f, with grain_filter %.2f\n", (int)strcspn(look[i], "\n"), look[i], left[0], left[1]);
        CHECK(left[1] < 0.7 * left[0], "grain_filter leaves %.2f of %.2f codes, look %d", left[1], left[0], i);
    }
    g_amp = 0.04;
}

/* A weak signal's colour comes with its noise still in (line_colour): every picture_calm takes the faint part out */
static void weak_calm(void) {
    static calm_t m;
    static field_t f;
    for (int mode = PICTURE_CALM_OFF; mode <= PICTURE_CALM_EDGES; mode++) {
        g_picture_calm = mode;
        memset(&m, 0, sizeof m);
        long left = 0;
        for (int field = 0; field < FIELDS; field++) {
            f.h = 240;
            f.lower = field & 1;
            memset(f.y, 120, sizeof f.y);
            memset(f.noise, 0, sizeof f.noise);
            memset(f.tip, 40, sizeof f.tip);
            memset(f.colour, 24, sizeof f.colour);
            memset(f.core, 8, sizeof f.core);
            for (int p = 0; p < 2; p++)
                for (int l = 0; l < f.h; l++)
                    for (int x = 0; x < FIELD_W / 2; x++) f.c[p][l][x] = (uint8_t)rnd(122, 134);
            for (int l = 0; l < f.h; l += 8) field_calm(&m, &f, l, l + 8);
            if (field < WARM) continue;
            for (int p = 0; p < 2; p++)
                for (int l = 0; l < f.h; l++)
                    for (int x = 0; x < FIELD_W / 2; x++) left += abs(f.c[p][l][x] - 128);
        }
        const double mean = (double)left / ((FIELDS - WARM) * 2 * 240 * (FIELD_W / 2));
        printf("weak colour, picture_calm %d: %.2f codes left\n", mode, mean);
        CHECK(mean < 1.0, "picture_calm %d leaves %.2f codes of colour noise", mode, mean);
    }
    g_picture_calm = PICTURE_CALM_OFF;
}

/* ---- One line through pixels_line(): pixel x reads luma sample x at gain 1 (Q6 in, Q6 out), group g colour g ---- */
static uint16_t px_base[CVBS_PX_GROUPS], px_cbase[CVBS_PX_GROUPS];
static uint8_t px_idx[CVBS_PX_GROUPS][16], px_cidx[CVBS_PX_GROUPS][16];
static int16_t px_w[CVBS_PX_GROUPS][8];
static int16_t line_y[CVBS_LINE_MAX], line_r[CVBS_CHROMA_MAX], line_g[CVBS_CHROMA_MAX], line_b[CVBS_CHROMA_MAX];
typedef struct { uint8_t y[CVBS_OUT_W], cb[CVBS_OUT_W / 2], cr[CVBS_OUT_W / 2]; } line_out_t;
static fm_cvbs_demod_t looks;
static cvbs_grade_t sky_grade;

static px_cfg_t flat_cfg(int film) {
    for (int g = 0; g < CVBS_PX_GROUPS; g++) {
        px_base[g] = (uint16_t)(8 * g);
        px_cbase[g] = (uint16_t)g;
        for (int j = 0; j < 8; j++) {
            px_idx[g][2 * j] = (uint8_t)(2 * j);
            px_idx[g][2 * j + 1] = (uint8_t)(2 * j + 1);
            px_cidx[g][2 * j] = 0;
            px_cidx[g][2 * j + 1] = 1;
            px_w[g][j] = 0;
        }
    }
    return (px_cfg_t){ .base = px_base, .idx = px_idx, .w = px_w, .cbase = px_cbase, .cidx = px_cidx, .blank = 0,
                       .sy = 1, .my = 16384, .simd = CVBS_NEON,
                       .film = film == CVBS_FILM_SOFT || film == CVBS_FILM_STRONG ? &looks.film_fit[film - 1] : NULL,
                       .grade = film == CVBS_FILM_SKY ? &sky_grade : NULL };
}

static void line(int film, int colour, line_out_t *o) {
    const px_cfg_t c = flat_cfg(film);
    pixels_line(line_y, &c, colour ? line_r : NULL, line_g, line_b, (px_out_t){ o->y, o->cb, o->cr });
}

/* Q6 luma of x in [0, 1] of the way from black to white */
static int16_t q6(double x) { return (int16_t)lround(x * FILM_ONE); }

static void curve(void) {
    static line_out_t o[3];
    for (int x = 0; x < CVBS_OUT_W; x++) line_y[x] = q6(x / (double)(CVBS_OUT_W - 1));
    for (int f = 0; f < 3; f++) line(f, 0, &o[f]);
    for (int f = 1; f < 3; f++) {
        int drops = 0;
        for (int x = 1; x < CVBS_OUT_W; x++) drops += o[f].y[x] < o[f].y[x - 1];
        CHECK(!drops, "film %d ramp falls %d times", f, drops);
        const int black = o[f].y[0], white = o[f].y[CVBS_OUT_W - 1];
        printf("film %d: black %d, white %d\n", f, black, white);
        CHECK(black > 16 && black <= 40 && white < 235 && white >= 195, "film %d black %d, white %d", f, black, white);
    }
    /* Soft is the weaker: never further from Off than Strong by more than a code, and less in all */
    int further = 0, soft = 0, strong = 0;
    for (int x = 0; x < CVBS_OUT_W; x++) {
        const int ds = o[1].y[x] - o[0].y[x], dg = o[2].y[x] - o[0].y[x];
        further += abs(ds) > abs(dg) + 1;
        soft += abs(ds);
        strong += abs(dg);
    }
    printf("codes moved over the ramp: Soft %d, Strong %d\n", soft, strong);
    CHECK(!further && soft < strong, "Soft is not the weaker: %d further, %d against %d", further, soft, strong);
    /* every luma the table takes: monotone and inside black..white */
    for (int f = 0; f < 2; f++) {
        int bad = 0;
        for (int32_t y = -FILM_OFS - 256, prev = 0; y <= 32767; y++) {
            const int32_t v = film_table(y, &looks.film_fit[f]);
            bad += v < prev || v > FILM_ONE;
            prev = v;
        }
        CHECK(!bad, "film %d table falls or passes white %d times", f + 1, bad);
    }
    const uint32_t tables = fnv(2166136261u, (const uint8_t *)looks.film_fit, sizeof looks.film_fit);
    CHECK(tables == TABLE_SUM, "the looks' tables %08x, the design's %08x", tables, TABLE_SUM);
    /* a ramp over all the luma the table takes, 64 codes below black to 448 above: nothing reaches black or white */
    for (int f = 1; f < 3; f++) {
        int ends = 0, drops = 0;
        for (int x = 0; x < CVBS_OUT_W; x++) line_y[x] = (int16_t)(-FILM_OFS + x * (32767 / (CVBS_OUT_W - 1)));
        line(f, 0, &o[f]);
        for (int x = 0; x < CVBS_OUT_W; x++) ends += o[f].y[x] <= 16 || o[f].y[x] >= 235;
        for (int x = 1; x < CVBS_OUT_W; x++) drops += o[f].y[x] < o[f].y[x - 1];
        printf("film %d: wide ramp from %d to %d\n", f, o[f].y[0], o[f].y[CVBS_OUT_W - 1]);
        CHECK(!ends && !drops, "film %d wide ramp: %d pixels at black or white, falls %d times", f, ends, drops);
    }
}

/* The colour keeps its direction in Cb/Cr: the roll-off scales Cb and Cr of a pixel pair by one gain */
static void hue(void) {
    static line_out_t on, off;
    for (int f = 1; f < 3; f++) {
        double worst = 0;
        for (int lum = 20; lum <= 230; lum += 30) {
            for (int x = 0; x < CVBS_OUT_W; x++) line_y[x] = (int16_t)(lum * 64);
            for (int k = 0; k < CVBS_PX_GROUPS; k++) {
                const double a = k * 2 * M_PI / CVBS_PX_GROUPS, s = 10 + k % 4 * 6;
                const double u = s * cos(a), v = s * sin(a);   /* R - Y = 1.140 V, B - Y = 2.032 U, G - Y from both */
                line_r[k] = (int16_t)lround(1.140 * v * 64);
                line_b[k] = (int16_t)lround(2.032 * u * 64);
                line_g[k] = (int16_t)lround((-0.395 * u - 0.581 * v) * 64);
            }
            line(f, 1, &on);
            line(0, 1, &off);
            for (int k = 0; k < CVBS_PX_GROUPS; k++) {
                const int r = line_r[k], g = line_g[k], b = line_b[k];
                const double want = atan2(112.0 * r - 102.0 * g - 10.0 * b, 112.0 * b - 86.0 * g - 26.0 * r);
                const double cb = on.cb[4 * k] - 128, cr = on.cr[4 * k] - 128, m = hypot(cb, cr);
                if (m < 4) continue;
                double e = fabs(atan2(cr, cb) - want);
                if (e > M_PI) e = 2 * M_PI - e;
                if (e - atan2(1.0, m) > worst) worst = e - atan2(1.0, m);
            }
            if (lum == 140) {
                int far = 0;
                for (int k = 0; k < CVBS_PX_GROUPS; k++) far += abs(on.cb[4 * k] - off.cb[4 * k]) > 1 || abs(on.cr[4 * k] - off.cr[4 * k]) > 1;
                CHECK(far <= CVBS_PX_GROUPS / 20, "film %d changes %d midtone colours", f, far);
            }
            if (lum == 20 || lum == 230) {
                int kept = 0;
                for (int k = 0; k < CVBS_PX_GROUPS; k++)
                    kept += abs(on.cb[4 * k] - 128) + abs(on.cr[4 * k] - 128) >= abs(off.cb[4 * k] - 128) + abs(off.cr[4 * k] - 128);
                CHECK(kept < CVBS_PX_GROUPS / 4, "film %d keeps the colour of %d of %d pixels at luma %d", f, kept, CVBS_PX_GROUPS, lum);
            }
        }
        printf("film %d: hue off by %.2f degrees beyond a code's rounding\n", f, worst * 180 / M_PI);
        CHECK(worst < 0.5 * M_PI / 180, "film %d turns the hue by %.2f degrees", f, worst * 180 / M_PI);
    }
}

/* Tone range: a channel past white or black is clipped by the stock pack, one level whatever it was; the film look
 * takes the channels from the decoder's levels before the pack, so each overshoot keeps its own level, and grey luma
 * past white and black is rolled off, not cut. */
static int levels(const line_out_t *o, int n) {
    int distinct = 0;
    for (int i = 0; i < n; i++) {
        int seen = 0;
        for (int j = 0; j < i; j++) seen |= o->y[8 * j] == o->y[8 * i] && o->cb[4 * j] == o->cb[4 * i] && o->cr[4 * j] == o->cr[4 * i];
        distinct += !seen;
    }
    return distinct;
}

static void tone_range(void) {
    static line_out_t o;
    enum { N = 9 };
    for (int f = 0; f < 3; f++) {
        for (int x = 0; x < CVBS_OUT_W; x++) line_y[x] = (int16_t)(200 * 64);
        for (int k = 0; k < N; k++) {      /* red from 260 to 460 codes */
            line_r[k] = (int16_t)((60 + 25 * k) * 64);
            line_g[k] = line_b[k] = -20 * 64;
        }
        line(f, 1, &o);
        const int bright = levels(&o, N);
        for (int x = 0; x < CVBS_OUT_W; x++) line_y[x] = (int16_t)(40 * 64);
        for (int k = 0; k < N; k++) {      /* blue from 0 down to -160 codes */
            line_r[k] = line_g[k] = 10 * 64;
            line_b[k] = (int16_t)(-(40 + 20 * k) * 64);
        }
        line(f, 1, &o);
        const int dark = levels(&o, N);
        printf("film %d: %d levels of %d for red past white, %d for blue past black\n", f, bright, N, dark);
        if (!f) CHECK(bright == 1 && dark == 1, "the stock pack does not clip here: %d %d", bright, dark);
        if (f) CHECK(bright == N && dark == N, "film %d merges overshoots: %d and %d of %d", f, bright, dark, N);
    }
    /* grey from white to 80 codes past it, and from black to 80 codes below: Off holds each at one level */
    for (int f = 0; f < 3; f++) {
        for (int x = 0; x < CVBS_OUT_W; x++) line_y[x] = (int16_t)(x < 320 ? (255 + x / 4) * 64 : -(x - 320) * 16);
        line(f, 0, &o);
        int top = 1, bottom = 1;
        for (int x = 1; x < 320; x++) top += o.y[x] != o.y[x - 1];
        for (int x = 321; x < CVBS_OUT_W; x++) bottom += o.y[x] != o.y[x - 1];
        printf("film %d: grey past white %d levels, past black %d\n", f, top, bottom);
        if (!f) CHECK(top == 1 && bottom == 1, "the stock pack does not clip grey: %d %d", top, bottom);
        if (f) CHECK(top >= 8 && bottom >= 2, "film %d rolls off too few grey levels: %d past white, %d past black", f, top, bottom);
    }
}

static void sky(void) {
    const cvbs_grade_t *g = &sky_grade;
    int q4[256];
    CHECK(grade_dot(SKY_MATRIX[0], -32, 80) == 3 && grade_dot(SKY_MATRIX[1], -32, 80) == -42 &&
          grade_dot(SKY_MATRIX[2], -32, 80) == 75, "Sky orange anchor changed");
    for (int i = 0; i < 256; i++) {
        const int y = film_clamp(i, 16, 235), a = y & ~15, b = a == 224 ? 235 : a + 16;
        const double mix = (y - a) / (double)(b - a);
        const int want = (int)lround(16 * ((1 - mix) * SKY_KNOTS[a / 16 - 1] + mix * SKY_KNOTS[a / 16]));
        q4[i] = (4 * g->rest[i] + g->slope * y + g->offset) / 4;
        CHECK(q4[i] == want && (!i || (q4[i] >= q4[i-1] && q4[i] - q4[i-1] <= 16)), "Sky Y[%d] = %d, expected %d", i, q4[i], want);
    }
    CHECK(q4[16] == 30 * 16 && q4[128] == 131 * 16 && q4[235] == 219 * 16, "Sky grey anchors changed");
    line_out_t a, b;
    for (int y = 16; y <= 235; y++) {
        int sum = 0;
        for (int phase = 0; phase < 4; phase++) {
            memset(&a, 128, sizeof a);
            memset(a.y, y, sizeof a.y);
            grade_line(g, (px_out_t){ a.y, a.cb, a.cr }, 1, phase);
            for (int x = 0; x < 4; x++) sum += a.y[x];
        }
        CHECK(sum == q4[y], "Sky grey %d lost its fractional level: %d vs %d", y, sum, q4[y]);
    }
    int errors = 0, different = 0;
    for (int u = -128; u <= 127; u++) {
        for (int i = 0; i < CVBS_OUT_W / 2; i++) {
            a.cb[i] = (uint8_t)(128 + u);
            a.cr[i] = (uint8_t)i;
            a.y[2 * i] = (uint8_t)(u + i);
            a.y[2 * i + 1] = (uint8_t)(255 - a.y[2 * i]);
        }
        b = a;
        const int phase = (u + 128) & 3;
        grade_line(g, (px_out_t){ a.y, a.cb, a.cr }, 0, phase);
        grade_line(g, (px_out_t){ b.y, b.cb, b.cr }, 1, phase);
        different += memcmp(&a, &b, sizeof a) != 0;
        for (int i = 0; i < 256; i++) {
            int d[3];
            for (int j = 0; j < 3; j++)
                d[j] = (int)floor(0.5 + (u * SKY_MATRIX[j][0] + (i - 128) * SKY_MATRIX[j][1]) / 256.0);
            const int y = (uint8_t)(u + i);
            const int dy = 6 * u + 5 * (i - 128);
            const int16_t *threshold = GRADE_DITHER[phase] + (2 * i & 3);
            errors += a.y[2 * i] != film_clamp((4 * q4[y] + dy + threshold[0]) >> 6, 16, 235) ||
                      a.y[2 * i + 1] != film_clamp((4 * q4[255 - y] + dy + threshold[1]) >> 6, 16, 235) ||
                      a.cb[i] != film_clamp(128 + d[1], 16, 240) || a.cr[i] != film_clamp(128 + d[2], 16, 240);
        }
    }
    CHECK(!errors && !different, "Sky: %d incorrect pairs, %d lines differ from scalar", errors, different);
    for (int x = 0; x < CVBS_OUT_W; x++) line_y[x] = (int16_t)((x - 100) * 48);
    for (int k = 0; k < CVBS_PX_GROUPS; k++) {
        line_r[k] = (int16_t)(k * 160);
        line_b[k] = (int16_t)(-k * 200);
        line_g[k] = (int16_t)(-k * 40);
    }
    for (int colour = 0; colour < 2; colour++) {
        line(CVBS_FILM_OFF, colour, &a);
        grade_line(g, (px_out_t){ a.y, a.cb, a.cr }, 0, 0);
        line(CVBS_FILM_SKY, colour, &b);
        CHECK(!memcmp(&a, &b, sizeof a), "Sky does not match graded Off, colour=%d", colour);
    }
}

/* Every slider position over both curves: the table holds the exact curve, nothing passes 16 bits, brightness never
 * falls as the signal rises, and the NEON kernel gives the C kernel's bits */
static void sliders(void) {
    static cvbs_grade_t g;
    static line_out_t in, a, b;
    int wrong = 0, falls = 0, different = 0, peak = 0;
    for (int film = CVBS_FILM_OFF; film <= CVBS_FILM_SKY; film += CVBS_FILM_SKY)
        for (int bright = -50; bright <= 50; bright += 5)
            for (int contrast = 50; contrast <= 150; contrast += 5) {
                const cvbs_tune_t t = { (int16_t)bright, (int16_t)contrast, 200, 30 };
                grade_fit(&g, film, &t);
                int before = INT32_MIN;
                for (int y = 16; y <= 235; y++) {
                    const double from = film ? sky_q4(y) / 16.0 : y;
                    const double want = 125.5 + bright * 219 / 400.0 + contrast / 100.0 * (from - 125.5);
                    const int q6 = g.slope * y + 4 * g.rest[y] + g.offset;
                    wrong += fabs(q6 / 64.0 - want) > 0.07;
                    falls += q6 < before;
                    before = q6;
                    const int most = abs(q6) + 112 * (abs(g.luma[0]) + abs(g.luma[1])) + 62;
                    peak = most > peak ? most : peak;
                }
            }
    CHECK(!wrong && !falls && peak < 32768, "sliders: %d levels off, %d falls, peak %d", wrong, falls, peak);
    static const cvbs_tune_t SOME[] = { { 0, 100, 100, 0 }, { 50, 150, 200, 30 }, { -50, 150, 200, -30 }, { 50, 50, 0, 0 },
                                        { -50, 50, 55, 15 }, { 5, 85, 110, -10 } };
    for (unsigned n = 0; n < 2 * sizeof SOME / sizeof *SOME; n++) {
        grade_fit(&g, n & 1 ? CVBS_FILM_SKY : CVBS_FILM_OFF, &SOME[n / 2]);
        for (int k = 0; k < 256; k++) {
            for (size_t i = 0; i < sizeof in; i++) ((uint8_t *)&in)[i] = (uint8_t)next();
            a = b = in;
            grade_line(&g, (px_out_t){ a.y, a.cb, a.cr }, 0, k & 3);
            grade_line(&g, (px_out_t){ b.y, b.cb, b.cr }, 1, k & 3);
            different += memcmp(&a, &b, sizeof a) != 0;
        }
    }
    CHECK(!different, "sliders: %d lines differ between C and NEON", different);

    grade_fit(&g, CVBS_FILM_SOFT, &NEUTRAL);
    CHECK(!g.on, "neutral sliders are not skipped");
    /* a legal line through the neutral grade is itself */
    for (int i = 0; i < CVBS_OUT_W; i++) in.y[i] = (uint8_t)(16 + i % 220);
    for (int i = 0; i < CVBS_OUT_W / 2; i++) { in.cb[i] = (uint8_t)(16 + i % 225); in.cr[i] = (uint8_t)(240 - i % 225); }
    a = in;
    grade_line(&g, (px_out_t){ a.y, a.cb, a.cr }, 1, 2);
    CHECK(!memcmp(&a, &in, sizeof a), "the neutral grade changes a line");

    const cvbs_tune_t grey = { 0, 100, 0, 0 }, turn = { 0, 100, 100, 30 };
    grade_fit(&g, CVBS_FILM_SKY, &grey);
    CHECK(!g.cb[0] && !g.cb[1] && !g.cr[0] && !g.cr[1], "Colour 0 leaves colour");
    grade_fit(&g, CVBS_FILM_OFF, &turn);
    CHECK(grade_dot(g.cb, -26, 112) < -26 && grade_dot(g.cr, -26, 112) < 112, "hue up does not turn red towards yellow");
}

/* An orange with blue below black. At red = 204 the old gamut bound switched on in one Q6 step. */
static void orange(void) {
    for (int f = CVBS_FILM_SOFT; f <= CVBS_FILM_STRONG; f++) {
        const cvbs_film_t *fit = &looks.film_fit[f - 1];
        for (int chroma = 0; chroma <= 1; chroma++) {
            int worst = 0, prev = 0;
            for (int i = -32 * 64; i <= 32 * 64; i++) {
                const int y = 110 * 64 + (chroma ? 0 : i), r = 94 * 64 + (chroma ? i : 0);
                const int b = -185 * r / 94, g = (int)lround(-0.395 / 2.032 * b - 0.581 / 1.140 * r);
                const int dy = (47 * r + 157 * g + 16 * b) / 220;
                int k;
                const int v = film_pixel(y, r, b, dy, &k, fit);
                const int code = film_clamp(16 + ((220 * v + 8192) >> 14), 16, 235);
                if (i > -32 * 64 && abs(code - prev) > worst) worst = abs(code - prev);
                prev = code;
            }
            CHECK(worst <= 2, "film %d orange %s ramp jumps %d codes", f, chroma ? "chroma" : "luma", worst);
        }
    }
}

/* ---- The NEON kernel gives the C kernel's bits: every Q6 luma through the table and the taper, every luma against
 * extreme channel offsets, and random lines of every gain ---- */
static void kernel(void) {
    uint32_t sum = 2166136261u;
    static line_out_t a, gl;
    int grey_diff = 0;
#if CVBS_NEON
    static line_out_t b;
    int table_diff = 0, pixel_diff = 0, luma_diff = 0, line_diff = 0;
    static const int16_t dev[] = { -32768, -16320, -3000, -1, 0, 1, 3000, 16320, 32767 };
    static const int16_t dys[] = { -32768, -500, 0, 500, 32767 };
    enum { DEV = sizeof dev / sizeof *dev, DYS = sizeof dys / sizeof *dys };
    for (int f = 0; f < 2; f++) {
        const cvbs_film_t *fl = &looks.film_fit[f];
        const film_v_t v = film_v(fl);
        for (int32_t y = -32768; y <= 32767; y += 16) {
            int16_t rs[16], ys[16];
            for (int l = 0; l < 16; l++) {
                rs[l] = (int16_t)(y + l > 32767 ? 32767 : y + l);
                ys[l] = (int16_t)film_clamp(rs[l], 0, FILM_ONE);
            }
            const int16x8_t y0 = vld1q_s16(ys), y1 = vld1q_s16(ys + 8);
            int16x8_t fy[2], tp[2];
            film_table_v(vld1q_s16(rs), vld1q_s16(rs + 8), y0, y1, &v, &fy[0], &fy[1], &tp[0], &tp[1]);
            int16_t fys[16], tps[16];
            vst1q_s16(fys, fy[0]); vst1q_s16(fys + 8, fy[1]);
            vst1q_s16(tps, tp[0]); vst1q_s16(tps + 8, tp[1]);
            for (int l = 0; l < 16; l++) {
                int32_t i = (ys[l] * fl->taper_mul) >> 8;
                if (i > CVBS_FILM_BINS - 1) i = CVBS_FILM_BINS - 1;
                const int32_t t = (fl->taper[i] << 7) + (fl->taper[i] >> 1);
                table_diff += fys[l] != film_table(rs[l], fl) || tps[l] != t;
            }
            if ((y & 1023) != 0 && (y < -FILM_OFS || y > FILM_ONE + 1024)) continue;   /* the pixel part: the curve's range */
            for (int h = 0; h < DEV; h++) {
                for (int lo = 0; lo <= h; lo++) {
                    for (int k = 0; k < DYS; k++) {
                        const int16x8_t hv = vdupq_n_s16(dev[h]), lv = vdupq_n_s16(dev[lo]), dv = vdupq_n_s16(dys[k]);
                        int16x8_t k0, k1;
                        int16_t out[16], ks[16];
                        vst1q_s16(out, film_pixel_v(y0, fy[0], hv, lv, dv, tp[0], &v, &k0));
                        vst1q_s16(out + 8, film_pixel_v(y1, fy[1], hv, lv, dv, tp[1], &v, &k1));
                        vst1q_s16(ks, k0); vst1q_s16(ks + 8, k1);
                        for (int l = 0; l < 16; l++) {
                            int32_t kc;
                            const int32_t want = film_pixel(rs[l], dev[h], dev[lo], dys[k], &kc, fl);
                            pixel_diff += out[l] != want || ks[l] != kc;
                        }
                    }
                }
            }
        }
    }
#endif
    for (int round = 0; round < 400; round++) {
        px_cfg_t c = flat_cfg(1 + (round & 1));
        for (int g = 0; g < CVBS_PX_GROUPS; g++) {
            px_cbase[g] = (uint16_t)(g * 3 + rnd(0, 2));
            for (int j = 0; j < 8; j++) {
                px_idx[g][2 * j] = (uint8_t)(2 * rnd(0, 13));
                px_idx[g][2 * j + 1] = (uint8_t)(px_idx[g][2 * j] + 1);
                px_cidx[g][2 * j] = (uint8_t)(2 * rnd(0, 6));
                px_cidx[g][2 * j + 1] = (uint8_t)(px_cidx[g][2 * j] + 1);
                px_w[g][j] = (int16_t)rnd(0, 32767);
            }
        }
        c.blank = (int16_t)rnd(-32768, 32767);
        c.sy = rnd(0, 12);
        c.my = (int16_t)rnd(0, 32767);
        const int wide = round & 2, span = round & 4 ? 32767 : 3000;
        for (int i = 0; i < CVBS_LINE_MAX; i++) line_y[i] = (int16_t)(wide ? rnd(-32768, 32767) : rnd(-2000, 2000));
        for (int i = 0; i < CVBS_CHROMA_MAX; i++) {
            line_r[i] = (int16_t)rnd(-span, span);
            line_g[i] = (int16_t)rnd(-span, span);
            line_b[i] = (int16_t)rnd(-span, span);
        }
        for (int grey = 0; grey < 2; grey++) {
            const int16_t *dr = grey ? NULL : line_r;
            c.simd = 0;
            film_line(line_y, &c, dr, line_g, line_b, (px_out_t){ a.y, a.cb, a.cr });
            sum = fnv(sum, (const uint8_t *)&a, sizeof a);
#if CVBS_NEON
            c.simd = 1;
            film_line(line_y, &c, dr, line_g, line_b, (px_out_t){ b.y, b.cb, b.cr });
            line_diff += memcmp(&a, &b, sizeof a) != 0;
#endif
            if (!grey) continue;
            /* the grey shortcut gives the full kernel's bits with no colour */
            static const film_colour_t none;
            c.simd = 0;
            film_pixels(line_y, &c, &none, c.film, (px_out_t){ gl.y, gl.cb, gl.cr });
            grey_diff += memcmp(&a, &gl, sizeof a) != 0;
#if CVBS_NEON
            film_pixels_neon(line_y, &c, &none, c.film, (px_out_t){ gl.y, gl.cb, gl.cr });
            grey_diff += memcmp(&a, &gl, sizeof a) != 0;
#endif
        }
#if CVBS_NEON
        for (int g = 0; g < CVBS_PX_GROUPS; g++) {
            const int16x8_t y = film_luma_v(line_y, &c, g, vdupq_n_s16(c.blank), vdupq_n_s32(c.my), vdupq_n_s32(c.sy - 15));
            int16_t ys[8];
            vst1q_s16(ys, y);
            for (int j = 0; j < 8; j++) luma_diff += ys[j] != film_luma(line_y + px_base[g] + (px_idx[g][2 * j] >> 1), px_w[g][j], &c);
        }
#endif
    }
    printf("grey lines: %d differ from the full kernel's\n", grey_diff);
    CHECK(!grey_diff, "the grey shortcut differs from the full kernel in %d lines", grey_diff);
    printf("film kernel checksum %08x\n", sum);
    CHECK(sum == LINE_SUM, "film kernel checksum %08x, expected %08x", sum, LINE_SUM);
#if CVBS_NEON
    printf("NEON against C: %d table, %d pixel, %d luma lanes and %d lines differ\n", table_diff, pixel_diff, luma_diff, line_diff);
    CHECK(!table_diff && !pixel_diff && !luma_diff && !line_diff, "the NEON film kernel differs from C");
#endif
}

int main(int argc, char **argv) {
    fm_cvbs_init(&looks, 15360000, 1);
    grade_fit(&sky_grade, CVBS_FILM_SKY, &NEUTRAL);
    sky();
    orange();
    kernel();
    sliders();
    if (argc > 1 && !strcmp(argv[1], "kernel")) return fails ? 1 : 0;    /* under qemu: the NEON part only */
    curve();
    hue();
    tone_range();
    decoded();
    calm_kept();
    grain_with_a_look();
    weak_calm();
    puts(fails ? "FAIL" : "film: ok");
    return fails != 0;
}
