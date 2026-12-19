// SPDX-License-Identifier: AGPL-3.0-or-later
#include "../view/settings.c"
#include "../view/picture.c"
#include "../view/fm_cvbs_demod.c"
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

static int fails;
static int picture, chroma_lp;     /* picture_calm, as settings_apply sets it */
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECK_GRADE(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); puts(""); } } while (0)

static analog_settings_t from(const char *text) {
    char path[] = "/tmp/tg-settings-XXXXXX";
    const int fd = mkstemp(path);
    if (write(fd, text, strlen(text)) != (ssize_t)strlen(text)) abort();
    close(fd);
    analog_settings_t s;
    settings_read(path, &s);
    unlink(path);
    return s;
}

/* A field of one grey, then the same a little brighter: the temporal filter pulls the second towards the first */
static int second_field(int temporal) {
    static calm_t m;
    static field_t f;
    analog_settings_t s = from(temporal ? "temporal_filter=1\n" : "temporal_filter=0\n");
    int despike = 1, steady = 0, lowpass = 0, fly = 1;
    settings_apply(&s, &despike, &steady, &g_calm, &lowpass, &fly, &g_hold_lost, &picture, &chroma_lp);
    memset(&m, 0, sizeof m);
    memset(&f, 0, sizeof f);
    f.h = 240;
    memset(f.y, 100, sizeof f.y);
    memset(f.c, 128, sizeof f.c);
    field_calm(&m, &f, 0, f.h);
    memset(f.y, 104, sizeof f.y);
    field_calm(&m, &f, 0, f.h);
    return f.y[100][300];
}

/* One sample far outside its neighbours: the click filter replaces it */
static int click(int on) {
    static fm_cvbs_demod_t d;
    analog_settings_t s = from(on ? "click_filter=Single samples\n" : "click_filter=Off\n");
    int calm = 1, lowpass = 0, hold = 1;
    memset(&d, 0, sizeof d);
    settings_apply(&s, &d.despike, &d.steady_black, &calm, &lowpass, &d.flywheel, &hold, &picture, &d.chroma_lp);
    int16_t x[9] = { 0, 100, 0, -100, 20000, -100, 0, 100, 0 };
    despike_q13(&d, x, 8, NULL);
    return x[4];
}

#ifdef CVBS_OUT_YUV
/* One line's resampling tables in line_tables_init()'s layout (byte pairs inside the NEON windows):
 * pixel x interpolates luma samples x and x + 1, and takes chroma sample x / 4. */
static uint16_t px_base[CVBS_PX_GROUPS], px_cbase[CVBS_PX_GROUPS];
static uint8_t px_idx[CVBS_PX_GROUPS][16], px_cidx[CVBS_PX_GROUPS][16];
static int16_t px_w[CVBS_PX_GROUPS][8];
static int16_t line_y[CVBS_LINE_MAX], line_r[CVBS_CHROMA_MAX], line_g[CVBS_CHROMA_MAX], line_b[CVBS_CHROMA_MAX];
typedef struct { uint8_t y[CVBS_OUT_W], cb[CVBS_OUT_W / 2], cr[CVBS_OUT_W / 2]; } line_out_t;

static uint32_t rnd_state = 1;
static int rnd(int lo, int hi) {
    rnd_state = rnd_state * 1103515245u + 12345u;
    return lo + (int)((rnd_state >> 8) % (uint32_t)(hi - lo + 1));
}

static px_cfg_t line_cfg(int simd, int weights) {
    for (int g = 0; g < CVBS_PX_GROUPS; g++) {
        px_base[g] = (uint16_t)(8 * g);
        px_cbase[g] = (uint16_t)(2 * g);
        for (int j = 0; j < 8; j++) {
            px_idx[g][2 * j] = (uint8_t)(2 * j);
            px_idx[g][2 * j + 1] = (uint8_t)(2 * j + 1);
            px_cidx[g][2 * j] = (uint8_t)(2 * (j / 4));
            px_cidx[g][2 * j + 1] = (uint8_t)(2 * (j / 4) + 1);
            px_w[g][j] = (int16_t)(weights ? rnd(0, 32767) : 0);
        }
    }
    return (px_cfg_t){ .base = px_base, .idx = px_idx, .w = px_w, .cbase = px_cbase, .cidx = px_cidx,
                       .blank = 0, .sy = 0, .my = 32767, .simd = simd };
}

static px_out_t out_of(line_out_t *o) { return (px_out_t){ o->y, o->cb, o->cr }; }

static int same_line(const line_out_t *a, const line_out_t *b) { return !memcmp(a, b, sizeof *a); }

/* Every pixel the same: luma y and colour offsets r, g, b in Q6 pixel units */
static void grade_pixel(int saturation, int contrast, int brightness, int gamma, int y, int r, int g, int b, int out[3]) {
    static line_out_t o;
    const px_cfg_t c = line_cfg(0, 0);
    for (int i = 0; i < CVBS_LINE_MAX; i++) line_y[i] = (int16_t)y;
    for (int i = 0; i < CVBS_CHROMA_MAX; i++) line_r[i] = (int16_t)r, line_g[i] = (int16_t)g, line_b[i] = (int16_t)b;
    fm_cvbs_grade_set(saturation, contrast, brightness, gamma, CVBS_FILM_OFF);
    pixels_line(line_y, &c, line_r, line_g, line_b, out_of(&o));
    out[0] = o.y[0]; out[1] = o.cb[0]; out[2] = o.cr[0];
}

/* The same grade applied late, to the 8-bit picture */
static int late_y(int y, int contrast, int brightness, int gamma) {
    double v = (y - 16) / 219.0;
    v = v < 0 ? 0 : v > 1 ? 1 : v;
    if (gamma != 100) v = pow(v, 100.0 / gamma);
    if (contrast != 100) v = 0.5 + (v - 0.5) * (contrast / 100.0);
    if (brightness != 0) v += brightness * (0.25 / 100.0);
    v = v < 0 ? 0 : v > 1 ? 1 : v;
    return (int)lround(16 + 219 * v);
}

static void random_line(int y_lo, int y_hi, int c_lim) {
    for (int i = 0; i < CVBS_LINE_MAX; i++) line_y[i] = (int16_t)rnd(y_lo, y_hi);
    for (int i = 0; i < CVBS_CHROMA_MAX; i++)
        line_r[i] = (int16_t)rnd(-c_lim, c_lim), line_g[i] = (int16_t)rnd(-c_lim, c_lim), line_b[i] = (int16_t)rnd(-c_lim, c_lim);
}

static void grade_levels(void) {
    int v[3], neutral[3], half[3];
    grade_pixel(100, 100, 0, 100, 100 * 64, 40 * 64, -20 * 64, 30 * 64, neutral);
    grade_pixel(0, 100, 0, 100, 100 * 64, 40 * 64, -20 * 64, 30 * 64, v);
    CHECK_GRADE(v[1] == 128 && v[2] == 128, "zero saturation left colour: %d %d", v[1], v[2]);
    grade_pixel(50, 100, 0, 100, 100 * 64, 40 * 64, -20 * 64, 30 * 64, half);
    CHECK_GRADE(abs((half[1] - 128) * 2 - (neutral[1] - 128)) <= 2 && abs((half[2] - 128) * 2 - (neutral[2] - 128)) <= 2,
                "half saturation is not linear: %d %d against %d %d", half[1], half[2], neutral[1], neutral[2]);

    grade_pixel(100, 100, 0, 100, 100 * 64, 0, 0, 0, neutral);
    grade_pixel(100, 200, 0, 100, 100 * 64, 0, 0, 0, v);
    CHECK_GRADE(v[0] < neutral[0] && v[1] == 128 && v[2] == 128, "contrast did not darken a low midtone: %d against %d", v[0], neutral[0]);
    grade_pixel(100, 200, 0, 100, 180 * 64, 0, 0, 0, v);
    grade_pixel(100, 100, 0, 100, 180 * 64, 0, 0, 0, neutral);
    CHECK_GRADE(v[0] > neutral[0], "contrast did not brighten a high midtone: %d against %d", v[0], neutral[0]);
    grade_pixel(100, 200, 0, 100, 0, 0, 0, 0, v);
    CHECK_GRADE(v[0] == 16, "contrast moved black to %d", v[0]);
    grade_pixel(100, 200, 0, 100, 255 * 64, 0, 0, 0, v);
    CHECK_GRADE(v[0] == 235, "contrast moved white to %d", v[0]);

    grade_pixel(100, 100, 0, 100, 100 * 64, 0, 0, 0, neutral);
    grade_pixel(100, 100, 0, 200, 100 * 64, 0, 0, 0, v);
    CHECK_GRADE(v[0] > neutral[0], "gamma did not brighten the midtone: %d against %d", v[0], neutral[0]);
    grade_pixel(100, 100, 0, 50, 100 * 64, 0, 0, 0, v);
    CHECK_GRADE(v[0] < neutral[0], "gamma did not darken the midtone: %d against %d", v[0], neutral[0]);
    grade_pixel(100, 100, 100, 100, 100 * 64, 0, 0, 0, v);
    CHECK_GRADE(v[0] > neutral[0], "brightness up gave %d against %d", v[0], neutral[0]);
    grade_pixel(100, 100, -100, 100, 100 * 64, 0, 0, 0, v);
    CHECK_GRADE(v[0] < neutral[0], "brightness down gave %d against %d", v[0], neutral[0]);

    static const int codes[] = { 0, 32, 64, 100, 128, 180, 235, 255 };
    for (unsigned i = 0; i < sizeof codes / sizeof *codes; i++) {
        grade_pixel(100, 100, 0, 100, codes[i] * 64, 0, 0, 0, neutral);
        grade_pixel(100, 80, 20, 130, codes[i] * 64, 0, 0, 0, v);
        const int want = late_y(neutral[0], 80, 20, 130);
        CHECK_GRADE(abs(v[0] - want) <= 2, "early and late tone curves differ at %d: %d against %d", codes[i], v[0], want);
    }

    /* Above white and below black stay distinct instead of being clipped before the grade */
    int low[3], high[3];
    grade_pixel(100, 50, 0, 100, 260 * 64, 0, 0, 0, low);
    grade_pixel(100, 50, 0, 100, 280 * 64, 0, 0, 0, high);
    CHECK_GRADE(low[0] < high[0] && high[0] < 235, "highlight headroom was clipped early: %d %d", low[0], high[0]);
    grade_pixel(100, 50, 0, 100, -40 * 64, 0, 0, 0, low);
    grade_pixel(100, 50, 0, 100, -20 * 64, 0, 0, 0, high);
    CHECK_GRADE(low[0] < high[0] && low[0] > 16, "shadow headroom was clipped early: %d %d", low[0], high[0]);
    grade_pixel(100, 50, 0, 150, 260 * 64, 0, 0, 0, low);
    grade_pixel(100, 50, 0, 150, 280 * 64, 0, 0, 0, high);
    CHECK_GRADE(low[0] < high[0] && high[0] < 235, "gamma clipped the highlight headroom: %d %d", low[0], high[0]);

    for (int i = 0; i < 4; i++) {
        static const int extremes[4][4] = { { 200, 200, 100, 200 }, { 200, 0, -100, 50 }, { 200, 200, -100, 50 }, { 200, 100, 0, 100 } };
        const int *e = extremes[i];
        grade_pixel(e[0], e[1], e[2], e[3], 32767, 32767, -32768, 32767, v);
        CHECK_GRADE(v[0] >= 16 && v[0] <= 235 && v[1] >= 16 && v[1] <= 240 && v[2] >= 16 && v[2] <= 240,
                    "extreme grade left video range: %d %d %d", v[0], v[1], v[2]);
        grade_pixel(e[0], e[1], e[2], e[3], -32768, -32768, 32767, -32768, v);
        CHECK_GRADE(v[0] >= 16 && v[0] <= 235 && v[1] >= 16 && v[1] <= 240 && v[2] >= 16 && v[2] <= 240,
                    "extreme grade left video range: %d %d %d", v[0], v[1], v[2]);
    }
}

/* Neutral settings, after any grade, give pixels_line_neutral()'s output bit for bit; the graded
 * arithmetic without a grade stays within a code of it */
static void grade_neutral(void) {
    static line_out_t got, want;
    for (int simd = 0; simd < 2; simd++) {
        const px_cfg_t c = line_cfg(simd, 1);
        for (int round = 0; round < 20; round++) {
            random_line(-32768, 32767, 32767);
            fm_cvbs_grade_set(rnd(0, 200), rnd(0, 200), rnd(-100, 100), rnd(50, 200), CVBS_FILM_OFF);
            fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
            pixels_line(line_y, &c, line_r, line_g, line_b, out_of(&got));
            pixels_line_neutral(line_y, &c, line_r, line_g, line_b, out_of(&want));
            CHECK_GRADE(same_line(&got, &want), "neutral colour line differs from the ungraded path (simd %d)", simd);
            pixels_line(line_y, &c, 0, 0, 0, out_of(&got));
            pixels_line_neutral(line_y, &c, 0, 0, 0, out_of(&want));
            CHECK_GRADE(same_line(&got, &want), "neutral grey line differs from the ungraded path (simd %d)", simd);
            fm_cvbs_grade_set(0, 100, 0, 100, CVBS_FILM_OFF);
            pixels_line(line_y, &c, line_r, line_g, line_b, out_of(&got));
            CHECK_GRADE(same_line(&got, &want), "zero saturation is not the ungraded grey line (simd %d)", simd);
        }
    }
    const px_cfg_t c = line_cfg(0, 1);
    for (int round = 0; round < 20; round++) {
        random_line(40 * 64, 215 * 64, 30 * 64);
        static grade_colour_t col;
        grade_t g;
        fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
        grade_read(&g);
        grade_colour(&c, line_r, line_g, line_b, &g, &col);
        pixels_line_graded(line_y, &c, &col, &g, out_of(&got));
        pixels_line_neutral(line_y, &c, line_r, line_g, line_b, out_of(&want));
        int worst = 0;
        for (int x = 0; x < CVBS_OUT_W; x++) worst = abs(got.y[x] - want.y[x]) > worst ? abs(got.y[x] - want.y[x]) : worst;
        for (int x = 0; x < CVBS_OUT_W / 2; x++) {
            worst = abs(got.cb[x] - want.cb[x]) > worst ? abs(got.cb[x] - want.cb[x]) : worst;
            worst = abs(got.cr[x] - want.cr[x]) > worst ? abs(got.cr[x] - want.cr[x]) : worst;
        }
        CHECK_GRADE(worst <= 1, "the graded path without a grade is %d codes from the ungraded one", worst);
    }
}

/* Publishing: nothing for an unchanged grade; a change goes out at once, and every way to the same
 * grade gives the same line */
static void grade_publish(void) {
    static line_out_t a, b;
    const px_cfg_t c = line_cfg(0, 0);
    for (int i = 0; i < CVBS_LINE_MAX; i++) line_y[i] = (int16_t)(i * 23 - 4500);
    fm_cvbs_grade_set(100, 70, 10, 140, CVBS_FILM_OFF);
    const unsigned seq = g_grade.seq;
    fm_cvbs_grade_set(100, 70, 10, 140, CVBS_FILM_OFF);
    CHECK_GRADE(g_grade.seq == seq, "an unchanged grade was published again");
    pixels_line(line_y, &c, 0, 0, 0, out_of(&a));
    fm_cvbs_grade_set(40, 70, 10, 140, CVBS_FILM_OFF);
    CHECK_GRADE(g_grade.seq == seq + 2 && g_grade.g.chroma == (int)lround(40 * GRADE_UNIT / 100.0), "a saturation change was not published");
    pixels_line(line_y, &c, 0, 0, 0, out_of(&b));
    CHECK_GRADE(same_line(&a, &b), "a saturation change altered the tone curve");
    fm_cvbs_grade_set(100, 70, 10, 140, CVBS_FILM_OFF);
    pixels_line(line_y, &c, 0, 0, 0, out_of(&b));
    CHECK_GRADE(same_line(&a, &b), "a saturation change back altered the tone curve");

    /* Every path to the same curve gives the same line: through a neutral tone, and A -> B -> A */
    static line_out_t neutral, t2;
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
    pixels_line(line_y, &c, 0, 0, 0, out_of(&neutral));
    pixels_line_neutral(line_y, &c, 0, 0, 0, out_of(&b));
    CHECK_GRADE(same_line(&neutral, &b), "a neutral tone after a curve still graded the line");
    CHECK_GRADE(!same_line(&neutral, &a), "the test curve does not change the line");
    static const int path[][4] = {
        { 60, 70, 10, 140 }, { 100, 100, 0, 100 }, { 100, 70, 10, 140 }, { 100, 50, -20, 80 }, { 100, 70, 10, 140 },
        { 150, 100, 0, 100 }, { 0, 50, -20, 80 }, { 100, 50, -20, 80 }, { 100, 70, 10, 140 }, { 100, 100, 0, 100 },
        { 100, 100, 0, 100 }, { 100, 70, 10, 140 },
    };
    fm_cvbs_grade_set(100, 50, -20, 80, CVBS_FILM_OFF);
    pixels_line(line_y, &c, 0, 0, 0, out_of(&t2));
    for (unsigned i = 0; i < sizeof path / sizeof *path; i++) {
        const int *s = path[i];
        fm_cvbs_grade_set(s[0], s[1], s[2], s[3], CVBS_FILM_OFF);
        pixels_line(line_y, &c, 0, 0, 0, out_of(&b));
        const line_out_t *want = &neutral;
        if (s[1] == 70) want = &a;
        if (s[1] == 50) want = &t2;
        CHECK_GRADE(same_line(&b, want), "step %u of the reuse path gave the wrong tone curve", i);
    }
    for (int s = 0; s <= 200; s += 5) {
        fm_cvbs_grade_set(s, 100, 0, 100, CVBS_FILM_OFF);
        const int want = (int)lround(s * GRADE_UNIT / 100.0);
        CHECK_GRADE(g_grade.g.chroma == want, "saturation %d: chroma gain %d, not %d", s, g_grade.g.chroma, want);
    }
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
}

/* Lines decoded while another thread changes the grade are each exactly one of the grades: a change
 * costs the writer a few stores, so it comes many times within a line */
static const int stress_grades[][4] = {
    { 100, 100, 0, 100 }, { 100, 60, 25, 130 }, { 100, 150, -40, 70 }, { 40, 150, -40, 70 },
    { 40, 60, 25, 130 }, { 160, 60, 25, 100 }, { 160, 150, -40, 100 }, { 0, 100, 0, 100 },
};
#define STRESS_N ((int)(sizeof stress_grades / sizeof *stress_grades))
static int stress_done;

static void *stress_writer(void *arg) {
    const int updates = *(const int *)arg;
    for (int i = 1; i <= updates; i++) {
        const int *s = stress_grades[i % STRESS_N];
        fm_cvbs_grade_set(s[0], s[1], s[2], s[3], CVBS_FILM_OFF);
    }
    __atomic_store_n(&stress_done, 1, __ATOMIC_RELEASE);
    return NULL;
}

static void grade_concurrent(void) {
    static line_out_t want[STRESS_N], got;
    const px_cfg_t c = line_cfg(0, 1);
    for (int i = 0; i < CVBS_LINE_MAX; i++) line_y[i] = (int16_t)(i * 23 - 4500);
    for (int i = 0; i < CVBS_CHROMA_MAX; i++)
        line_r[i] = (int16_t)(i * 97 % 6000 - 3000), line_g[i] = (int16_t)(i * 61 % 4000 - 2000), line_b[i] = (int16_t)(i * 37 % 7000 - 3500);
    for (int k = 0; k < STRESS_N; k++) {
        fm_cvbs_grade_set(stress_grades[k][0], stress_grades[k][1], stress_grades[k][2], stress_grades[k][3], CVBS_FILM_OFF);
        pixels_line(line_y, &c, line_r, line_g, line_b, out_of(&want[k]));
        for (int j = 0; j < k; j++) CHECK_GRADE(!same_line(&want[j], &want[k]), "stress grades %d and %d look the same", j, k);
    }
    fm_cvbs_grade_set(stress_grades[0][0], stress_grades[0][1], stress_grades[0][2], stress_grades[0][3], CVBS_FILM_OFF);

    int updates = 5003, lines = 0, torn = 0;
    stress_done = 0;
    pixels_line(line_y, &c, line_r, line_g, line_b, out_of(&got));
    CHECK_GRADE(same_line(&got, &want[0]), "the line before the writer started is not the first grade");
    pthread_t th;
    if (pthread_create(&th, NULL, stress_writer, &updates) != 0) { CHECK_GRADE(0, "no writer thread"); return; }
    while (!__atomic_load_n(&stress_done, __ATOMIC_ACQUIRE)) {
        pixels_line(line_y, &c, line_r, line_g, line_b, out_of(&got));
        int k = 0;
        while (k < STRESS_N && !same_line(&got, &want[k])) k++;
        if (k == STRESS_N) torn++;
        lines++;
    }
    pthread_join(th, NULL);
    CHECK_GRADE(!torn, "%d of %d lines decoded during grade changes match no single grade", torn, lines);
    pixels_line(line_y, &c, line_r, line_g, line_b, out_of(&got));
    CHECK_GRADE(updates % STRESS_N != 0 && same_line(&got, &want[updates % STRESS_N]),
                "the line after the writer finished is not its last grade");
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
}

/* The settings this file checks at the edges, with the realistic one beside them */
static const int edge_grades[][4] = {
    { 70, 110, 5, 130 },        /* realistic */
    { 200, 100, 0, 100 },       /* saturation alone at most: the gain no longer fits Q14 in int16 */
    { 200, 200, 100, 200 },     /* everything up */
    { 200, 200, -100, 50 },     /* everything up, darkest */
    { 0, 0, 0, 100 },           /* no colour, no contrast */
    { 0, 200, 100, 50 },
    { 50, 0, -100, 200 },
};
#define EDGE_N ((int)(sizeof edge_grades / sizeof *edge_grades))

/* Independent reference using double precision instead of the polynomial fit. */
static double tone_truth(int y, const int *s) {
    double v = y / (double)GRADE_ONE;
    const double p = 100.0 / s[3];
    if (s[3] != 100 && v >= 1.0) v = 1.0 + (v - 1.0) * p;
    else if (s[3] != 100 && v > 0.0) v = pow(v, p);
    v = 0.5 + (v - 0.5) * (s[1] / 100.0) + s[2] * (0.25 / 100.0);
    return (v < 0 ? 0 : v > 1 ? 1 : v) * GRADE_ONE;
}

/* The float curve against the double one over every int16 luma, and whole lines at the edges: all
 * levels within video range, saturation linear up to 200 %, no contrast a flat grey */
static void grade_edges(void) {
    for (int e = 0; e < EDGE_N; e++) {
        const int *s = edge_grades[e];
        fm_cvbs_grade_set(s[0], s[1], s[2], s[3], CVBS_FILM_OFF);
        grade_t g;
        grade_read(&g);
        double worst = 0;
        int at = 0;
        for (int y = -32768; y <= 32767; y++) {
            const double err = fabs((g.tone != TONE_NONE ? grade_tone(y, &g) : sat16(y)) - (g.tone != TONE_NONE ? tone_truth(y, s) : y));
            if (err > worst) worst = err, at = y;
        }
        printf("grade %d/%d/%+d/%d: tone curve within %.2f Q6 (1/64 code) of double, worst at %d\n", s[0], s[1], s[2], s[3], worst, at);
        CHECK_GRADE(worst <= 1.0, "grade %d/%d/%+d/%d: tone curve %.2f Q6 from double at %d", s[0], s[1], s[2], s[3], worst, at);

        static line_out_t o;
        for (int simd = 0; simd < 2; simd++) {
            const px_cfg_t c = line_cfg(simd, 1);
            for (int round = 0; round < 20; round++) {
                random_line(-32768, 32767, 32767);
                pixels_line(line_y, &c, line_r, line_g, line_b, out_of(&o));
                int bad = 0;
                for (int x = 0; x < CVBS_OUT_W; x++) bad += o.y[x] < 16 || o.y[x] > 235;
                for (int x = 0; x < CVBS_OUT_W / 2; x++) bad += o.cb[x] < 16 || o.cb[x] > 240 || o.cr[x] < 16 || o.cr[x] > 240;
                CHECK_GRADE(!bad, "grade %d/%d/%+d/%d left video range in %d samples", s[0], s[1], s[2], s[3], bad);
            }
        }
    }

    int v[3], neutral[3];
    for (int k = -3; k <= 3; k++) {
        grade_pixel(100, 100, 0, 100, 128 * 64, 20 * k * 64, -7 * k * 64, -25 * k * 64, neutral);
        grade_pixel(200, 100, 0, 100, 128 * 64, 20 * k * 64, -7 * k * 64, -25 * k * 64, v);
        CHECK_GRADE(abs((v[1] - 128) - 2 * (neutral[1] - 128)) <= 2 && abs((v[2] - 128) - 2 * (neutral[2] - 128)) <= 2,
                    "saturation 200 %% is not twice the colour: %d %d against %d %d", v[1], v[2], neutral[1], neutral[2]);
    }
    for (int y = -40; y <= 300; y += 17) {
        grade_pixel(0, 0, 0, 100, y * 64, 40 * 64, -20 * 64, 30 * 64, v);
        CHECK_GRADE(v[0] == 126 && v[1] == 128 && v[2] == 128, "no colour and no contrast gave %d %d %d at %d", v[0], v[1], v[2], y);
    }

    /* The colour coefficients at 200 %, full scale included: each within a step of the exact value and
     * saturated, never wrapped; the NEON loop gives the scalar formula's bits */
    static const int16_t in[16] = { -32768, -32767, -16385, -16384, -1, 0, 1, 16383, 16384, 32767, 100, -100, 5, -5, 3, -3 };
    static int16_t dr[CVBS_CHROMA_MAX], dg[CVBS_CHROMA_MAX], db[CVBS_CHROMA_MAX];
    for (int i = 0; i < CVBS_CHROMA_MAX; i++) dr[i] = in[i % 16], dg[i] = in[(i * 7 + 3) % 16], db[i] = in[(i * 5 + 11) % 16];
    const px_cfg_t c = line_cfg(1, 0);
    static grade_colour_t col;
    int bad = 0, bits = 0;
    for (int s2 = 0; s2 <= 2; s2++) {
        const int gain = s2 * GRADE_UNIT;
        grade_t gr;
        fm_cvbs_grade_set(100 * s2, 100, 0, 100, CVBS_FILM_OFF);
        grade_read(&gr);
        grade_colour(&c, dr, dg, db, &gr, &col);
        for (int i = 0; i < 2 * CVBS_PX_GROUPS + 8; i++) {
            const int32_t r = dr[i], g = dg[i], b = db[i];
            const double k = gain / (double)GRADE_UNIT;
            const double want[3] = { k * (47 * r + 157 * g + 16 * b) / 220, k * (112 * b - 86 * g - 26 * r) / 1024, k * (112 * r - 102 * g - 10 * b) / 1024 };
            const int16_t got[3] = { col.lo[i], col.cb[i], col.cr[i] };
            for (int j = 0; j < 3; j++) {
                const double w = want[j] > 32767 ? 32767 : want[j] < -32768 ? -32768 : want[j];
                bad += fabs(got[j] - w) > 1.0;
            }
            bits += col.lo[i] != grade_q31(47 * r + 157 * g + 16 * b, gr.kl) || col.cb[i] != grade_q31(112 * b - 86 * g - 26 * r, gr.kc) ||
                    col.cr[i] != grade_q31(112 * r - 102 * g - 10 * b, gr.kc);
        }
    }
    CHECK_GRADE(!bad, "colour coefficients up to 200 %% off by more than a step or wrapped in %d samples", bad);
    CHECK_GRADE(!bits, "the colour coefficients' loop differs from their formula in %d samples", bits);
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
}

#if CVBS_NEON
/* The NEON kernel against the C reference, bit for bit: random and edge grades, full-scale and in-range
 * lines, colour and grey */
static void grade_neon(void) {
    static line_out_t got, want;
    int diffs = 0, lines = 0;
    for (int round = 0; round < 400; round++) {
        if (round < 2 * EDGE_N) fm_cvbs_grade_set(edge_grades[round / 2][0], edge_grades[round / 2][1], edge_grades[round / 2][2], edge_grades[round / 2][3], CVBS_FILM_OFF);
        else fm_cvbs_grade_set(rnd(0, 200), rnd(0, 200), rnd(-100, 100), rnd(50, 200), CVBS_FILM_OFF);
        grade_t g;
        grade_read(&g);
        if (round & 1) random_line(-32768, 32767, 32767);
        else random_line(-20 * 64, 280 * 64, 60 * 64);
        const px_cfg_t c = line_cfg(1, 1);
        static grade_colour_t col;
        grade_colour(&c, line_r, line_g, line_b, &g, &col);
        for (int grey = 0; grey < 2; grey++) {
            const grade_colour_t *k = grey ? NULL : &col;
            pixels_line_graded_neon(line_y, &c, k, &g, out_of(&got));
            pixels_line_graded(line_y, &c, k, &g, out_of(&want));
            diffs += !same_line(&got, &want);
            lines++;
        }
    }
    printf("NEON grade kernel: %d of %d lines differ from the C reference\n", diffs, lines);
    CHECK_GRADE(!diffs, "the NEON grade kernel differs from the C reference in %d of %d lines", diffs, lines);
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
}
#endif

static void early_grading(void) {
    grade_levels();
    grade_neutral();
    grade_publish();
    grade_concurrent();
    grade_edges();
#if CVBS_NEON
    grade_neon();
#endif
}
#endif

int main(void) {
    analog_settings_t s;
    settings_read("/nonexistent/analog.conf", &s);
    CHECK(s.saturation == 100 && s.contrast == 100 && s.brightness == 0 && s.gamma == 100 && s.film == FILM_OFF);
    CHECK(s.wide == 1 && s.combine == 2 && s.click_filter == CVBS_CLICK_IMPULSES && s.temporal == 1 && s.shape == PIC_SHAPE_43);
    CHECK(s.channel_filter == 1 && s.steady_black == 1 && s.flywheel == 1 && s.hold_lost == 1 && s.weak_picture == 1);
    CHECK(s.hud_side == 3 && s.hud_vpos == 2 && s.hud_size == 1);
    CHECK(s.cp_offload == 1);
    CHECK(s.picture_calm == 0);
    s = from("picture_tuning=On\nfilm=Soft\n");
    CHECK(s.film == FILM_SOFT);
    s = from("picture_tuning=On\nfilm=Strong\n");
    CHECK(s.film == FILM_STRONG);
    s = from("picture_tuning=On\nfilm=Off\n");
    CHECK(s.film == FILM_OFF);
    s = from("picture_tuning=On\nfilm=something else\n");
    CHECK(s.film == FILM_OFF);
    s = from("picture_tuning=On\npicture_calm=Colour\n");
    CHECK(s.picture_calm == PICTURE_CALM_COLOUR);
    s = from("picture_tuning=On\npicture_calm=Colour + edges\n");
    CHECK(s.picture_calm == PICTURE_CALM_EDGES);
    {
        int despike, steady, calm, lowpass, fly, hold;
        settings_apply(&s, &despike, &steady, &calm, &lowpass, &fly, &hold, &picture, &chroma_lp);
        CHECK(picture == PICTURE_CALM_EDGES && chroma_lp == 1);
        s = from("picture_tuning=On\npicture_calm=something else\n");
        CHECK(s.picture_calm == 0);
        settings_apply(&s, &despike, &steady, &calm, &lowpass, &fly, &hold, &picture, &chroma_lp);
        CHECK(picture == PICTURE_CALM_OFF && chroma_lp == 0);
    }
    s = from("cp_offload=0\n");
    CHECK(s.cp_offload == 0);
    s = from("record_fields=1\nbandwidth=20 MHz\nclick_filter=Off\ntemporal_filter=0\n");
    CHECK(s.wide == 1 && s.click_filter == 0 && s.temporal == 0 && s.combine == 2);
    CHECK(s.shape == PIC_SHAPE_43);
    s = from("picture_shape=16:9\n");
    CHECK(s.shape == PIC_SHAPE_169);
    s = from("picture_shape=Native 2x\n");
    CHECK(s.shape == PIC_SHAPE_2X);
    s = from("picture_shape=4:3\n");
    CHECK(s.shape == PIC_SHAPE_43);
    s = from("picture_shape=2:1\n");
    CHECK(s.shape == PIC_SHAPE_43);
    s = from("picture_tuning=On\nsaturation=55\ncontrast=145\nbrightness=-35\ngamma=175\n");
    CHECK(s.saturation == 55 && s.contrast == 145 && s.brightness == -35 && s.gamma == 175);
    s = from("picture_tuning=On\nsaturation=999\ncontrast=-1\nbrightness=999\ngamma=1\n");
    CHECK(s.saturation == 200 && s.contrast == 0 && s.brightness == 100 && s.gamma == 50);
    s = from("picture_tuning=On\nsaturation=x\ncontrast=\nbrightness=1.5\ngamma=\n");
    CHECK(s.saturation == 100 && s.contrast == 100 && s.brightness == 0 && s.gamma == 100 && s.film == FILM_OFF);
    /* picture tuning off (the default, or anything but On): the stock picture whatever the five hold, which keep their values in the file */
    CHECK(s.tuning == 1);
    for (int i = 0; i < 3; i++) {
        static const char *const off[] = { "", "picture_tuning=Off\n", "picture_tuning=maybe\n" };
        char conf[256];
        snprintf(conf, sizeof conf, "%ssaturation=55\ncontrast=145\nbrightness=-35\ngamma=175\nfilm=Strong\npicture_calm=Colour + edges\n", off[i]);
        s = from(conf);
        CHECK(s.tuning == 0 && s.saturation == 100 && s.contrast == 100 && s.brightness == 0 && s.gamma == 100 && s.film == FILM_OFF && s.picture_calm == 0);
        int despike, steady, calm, lowpass, fly, hold;
        settings_apply(&s, &despike, &steady, &calm, &lowpass, &fly, &hold, &picture, &chroma_lp);
        CHECK(picture == PICTURE_CALM_OFF && chroma_lp == 0);
    }
    s = from("picture_calm=Colour + edges\npicture_tuning=On\n");     /* the order in the file does not matter */
    CHECK(s.tuning == 1 && s.picture_calm == PICTURE_CALM_EDGES);
    s = from("bandwidth=20 MHz\nantennas=Two combined\n");
    CHECK(s.wide == 1 && s.combine == 1);
    s = from("antennas=All four\n");
    CHECK(s.combine == 2);
    s = from("antennas=Best one\n");
    CHECK(s.combine == 0);
    s = from("bandwidth=10 MHz\nclick_filter=Single samples\n");
    CHECK(s.wide == 0 && s.click_filter == 1 && s.temporal == 1);
    s = from("bandwidth=\nantennas=x\nclick_filter=x\n");
    CHECK(s.wide == 1 && s.combine == 2 && s.click_filter == CVBS_CLICK_IMPULSES);

    /* the old 0/1 are not among click_filter's choices: the default, as Settings shows it */
    s = from("click_filter=0\n");
    CHECK(s.click_filter == CVBS_CLICK_IMPULSES);
    s = from("click_filter=1\n");
    CHECK(s.click_filter == CVBS_CLICK_IMPULSES);

    /* click_filter's third choice and the switches (on unless set off) */
    CHECK(s.channel_filter == 1 && s.steady_black == 1);
    s = from("channel_filter=0\nsteady_black=0\nsync_flywheel=0\nhold_lost_lines=0\nweak_picture=0\n");
    CHECK(s.channel_filter == 0 && s.steady_black == 0 && s.flywheel == 0 && s.hold_lost == 0 && s.weak_picture == 0);
    s = from("click_filter=Phase impulses\nchannel_filter=1\nsteady_black=1\n");
    CHECK(s.click_filter == CVBS_CLICK_IMPULSES && s.channel_filter == 1 && s.steady_black == 1);
    s = from("click_filter=Off\n");
    CHECK(s.click_filter == CVBS_CLICK_OFF);
    s = from("click_filter=Single samples\n");
    CHECK(s.click_filter == CVBS_CLICK_SPIKES);
    {
        int despike = 0, steady = 0, calm = 1, lowpass = 0, fly = 0, hold = 0;
        s = from("click_filter=Phase impulses\nchannel_filter=1\nsteady_black=1\n");
        settings_apply(&s, &despike, &steady, &calm, &lowpass, &fly, &hold, &picture, &chroma_lp);
        CHECK(despike == CVBS_CLICK_IMPULSES && steady == 1 && lowpass == 1 && fly == 1 && hold == 1);
        s = from("sync_flywheel=0\nhold_lost_lines=0\n");
        settings_apply(&s, &despike, &steady, &calm, &lowpass, &fly, &hold, &picture, &chroma_lp);
        CHECK(fly == 0 && hold == 0);
    }

    const int mixed = second_field(1), plain = second_field(0);
    CHECK(mixed < 104 && mixed >= 100);
    CHECK(plain == 104);

    CHECK(click(1) != 20000);
    CHECK(click(0) == 20000);

    s = from("hud_side=Center\nhud_vpos=Middle\n");
    CHECK(s.hud_side == 3 && s.hud_vpos == 1);
    s = from("hud_side=Left\nhud_vpos=Top\n");
    CHECK(s.hud_side == 1 && s.hud_vpos == 2);

#ifdef CVBS_OUT_YUV
    early_grading();
#endif
    if (fails) return 1;
    puts("settings: ok");
    return 0;
}
