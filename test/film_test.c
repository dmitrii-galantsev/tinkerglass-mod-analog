// SPDX-License-Identifier: AGPL-3.0-or-later
/* Synthetic checks of the film look (fixed point): Off bit identity, the ramp's
 * levels and plateaus, the chord against the curve's slope, chroma roll-off, film replacing the
 * legacy tone, and the C/NEON kernels' bits. Build with -DCVBS_OUT_YUV. With a directory argument it
 * also renders a synthetic test card through pixels_line() as PPMs (no PNG encoder in C). */
#include "../view/fm_cvbs_demod.c"
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s: ", #c); printf(__VA_ARGS__); puts(""); } } while (0)

#ifdef CVBS_OUT_YUV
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

static void grade_pixel5(int saturation, int contrast, int brightness, int gamma, int film, int y, int r, int g, int b, int out[3]) {
    static line_out_t o;
    const px_cfg_t c = line_cfg(0, 0);
    for (int i = 0; i < CVBS_LINE_MAX; i++) line_y[i] = (int16_t)y;
    for (int i = 0; i < CVBS_CHROMA_MAX; i++) line_r[i] = (int16_t)r, line_g[i] = (int16_t)g, line_b[i] = (int16_t)b;
    fm_cvbs_grade_set(saturation, contrast, brightness, gamma, film);
    pixels_line(line_y, &c, line_r, line_g, line_b, out_of(&o));
    out[0] = o.y[0]; out[1] = o.cb[0]; out[2] = o.cr[0];
}

/* Old tone path from ac6832a, for the Off bit-identity check. */
static int32_t tone_before(int32_t y, const grade_t *g) {
    float v = (float)y;
    if (g->tone == TONE_GAMMA) v = grade_gamma(v, g);
    v = __builtin_fmaf(v, g->k, g->c0);
    v = __builtin_fmaxf(v, 0.0f);
    v = __builtin_fminf(v, (float)GRADE_ONE);
    return (int32_t)__builtin_nearbyintf(v);
}

static void film_off_identity(void) {
    static const int grades[][4] = {
        { 100, 100, 0, 100 }, { 100, 150, 30, 100 }, { 100, 100, 0, 140 }, { 70, 110, 5, 130 },
        { 200, 200, 100, 200 }, { 40, 60, -35, 80 }, { 0, 0, -100, 50 },
    };
    static const int films[] = { CVBS_FILM_OFF, CVBS_FILM_SOFT, CVBS_FILM_STRONG };
    for (unsigned i = 0; i < sizeof grades / sizeof *grades; i++) {
        const int *s = grades[i];
        for (unsigned f = 0; f < 3; f++) {
            fm_cvbs_grade_set(s[0], s[1], s[2], s[3], films[f]);
            grade_t g;
            grade_read(&g);
            CHECK(g.film == films[f], "film %d read back as %d", films[f], g.film);
            if (films[f] != CVBS_FILM_OFF) continue;
            for (int y = -32768; y <= 32767; y += 37) {
                const int32_t got = grade_tone(y, &g), want = tone_before(y, &g);
                CHECK(got == want, "film Off tone differs at y %d: %d vs %d", y, got, want);
            }
        }
    }
    /* The graded path with neutral settings and film Off still is the ungraded path bit for bit. */
    static line_out_t got, want;
    for (int simd = 0; simd < 2; simd++) {
        const px_cfg_t c = line_cfg(simd, 1);
        for (int round = 0; round < 12; round++) {
            for (int i = 0; i < CVBS_LINE_MAX; i++) line_y[i] = (int16_t)rnd(-32768, 32767);
            for (int i = 0; i < CVBS_CHROMA_MAX; i++)
                line_r[i] = (int16_t)rnd(-32768, 32767), line_g[i] = (int16_t)rnd(-32768, 32767), line_b[i] = (int16_t)rnd(-32768, 32767);
            fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
            pixels_line(line_y, &c, line_r, line_g, line_b, out_of(&got));
            pixels_line_neutral(line_y, &c, line_r, line_g, line_b, out_of(&want));
            CHECK(same_line(&got, &want), "film Off neutral differs from the ungraded path (simd %d)", simd);
        }
    }
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
}

/* Film On replaces the legacy tone: the fixed kernel's fit state, and the settings that stop mattering. */
static void film_state(void) {
    static const int grades[][4] = { { 100, 100, 0, 100 }, { 100, 150, 30, 140 }, { 60, 50, -20, 80 } };
    for (int film = CVBS_FILM_SOFT; film <= CVBS_FILM_STRONG; film++) {
        for (unsigned i = 0; i < sizeof grades / sizeof *grades; i++) {
            const int *s = grades[i];
            fm_cvbs_grade_set(s[0], s[1], s[2], s[3], film);
            grade_t g;
            grade_read(&g);
            CHECK(g.f_fixed == 2 && g.tone == TONE_LINEAR, "film %d grade %d/%d/%+d/%d: fixed %d tone %d", film, s[0], s[1], s[2], s[3], g.f_fixed, g.tone);
        }
    }
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_SOFT);
    grade_t a, b;
    grade_read(&a);
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_STRONG);
    grade_read(&b);
    CHECK(a.film == CVBS_FILM_SOFT && b.film == CVBS_FILM_STRONG, "film strength did not publish");
    CHECK(memcmp(&a.film_tab, &b.film_tab, sizeof a.film_tab) != 0, "Soft and Strong share one table snapshot");

    /* Same picture whatever contrast, brightness and gamma say. */
    static const int ys[] = { 0, 16, 50, 100, 128, 200, 235, 250 };
    for (int film = CVBS_FILM_SOFT; film <= CVBS_FILM_STRONG; film++) {
        for (unsigned k = 0; k < sizeof ys / sizeof *ys; k++) {
            int ref[3], out[3];
            grade_pixel5(100, 100, 0, 100, film, ys[k] * 64, 12 * 64, -5 * 64, -9 * 64, ref);
            for (unsigned i = 1; i < sizeof grades / sizeof *grades; i++) {
                grade_pixel5(100, grades[i][1], grades[i][2], grades[i][3], film, ys[k] * 64, 12 * 64, -5 * 64, -9 * 64, out);
                CHECK(!memcmp(ref, out, sizeof ref), "film %d Y %d: contrast/brightness/gamma changed the picture", film, ys[k]);
            }
        }
    }
    /* Saturation still applies. */
    for (int film = CVBS_FILM_SOFT; film <= CVBS_FILM_STRONG; film++) {
        int full[3], half[3], grey[3];
        grade_pixel5(100, 100, 0, 100, film, 128 * 64, 30 * 64, -10 * 64, -20 * 64, full);
        grade_pixel5(50, 100, 0, 100, film, 128 * 64, 30 * 64, -10 * 64, -20 * 64, half);
        grade_pixel5(0, 100, 0, 100, film, 128 * 64, 30 * 64, -10 * 64, -20 * 64, grey);
        const int cf = abs(full[1] - 128) + abs(full[2] - 128), ch = abs(half[1] - 128) + abs(half[2] - 128);
        CHECK(cf > 20 && abs(2 * ch - cf) <= 3, "film %d: saturation 50 gives chroma %d against %d", film, ch, cf);
        CHECK(grey[1] == 128 && grey[2] == 128, "film %d: saturation 0 left chroma %d %d", film, grey[1], grey[2]);
    }
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
}

static void film_snapshot_isolation(void)
{
    static line_out_t want, got;
    static grade_colour_t col;
    const px_cfg_t c = line_cfg(0, 0);
    for (int i = 0; i < CVBS_LINE_MAX; i++) line_y[i] = (int16_t)(i * 37 % 30000 - 15000);
    for (int i = 0; i < CVBS_CHROMA_MAX; i++) {
        line_r[i] = (int16_t)(i * 97 % 12000 - 6000);
        line_g[i] = (int16_t)(i * 61 % 10000 - 5000);
        line_b[i] = (int16_t)(i * 43 % 14000 - 7000);
    }
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_SOFT);
    grade_t old;
    grade_read(&old);
    grade_colour(&c, line_r, line_g, line_b, &old, &col);
    pixels_line_graded_fx(line_y, &c, &col, &old, &old.film_tab, out_of(&want));

    /* Two later fits must not change a retained snapshot; reusing a global slot breaks this. */
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_STRONG);
    fm_cvbs_grade_set(100, 140, 0, 100, CVBS_FILM_STRONG);
    pixels_line_graded_fx(line_y, &c, &col, &old, &old.film_tab, out_of(&got));
    CHECK(same_line(&want, &got), "two later publishes changed a retained film snapshot");
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
}

enum { FILM_PUBLISH_N = 6 };
static const int film_publish_grades[FILM_PUBLISH_N][5] = {
    { 100, 100, 0, 100, CVBS_FILM_SOFT },
    { 100, 100, 0, 100, CVBS_FILM_STRONG },
    { 200, 0, -100, 50, CVBS_FILM_SOFT },
    { 40, 200, 100, 200, CVBS_FILM_STRONG },
    { 150, 140, 20, 80, CVBS_FILM_OFF },
    { 100, 100, 0, 100, CVBS_FILM_OFF },
};
static int film_publish_done;

static void *film_publish_writer(void *arg)
{
    const int updates = *(const int *)arg;
    for (int i = 1; i <= updates; i++) {
        const int *s = film_publish_grades[i % FILM_PUBLISH_N];
        fm_cvbs_grade_set(s[0], s[1], s[2], s[3], s[4]);
    }
    __atomic_store_n(&film_publish_done, 1, __ATOMIC_RELEASE);
    return NULL;
}

static void film_publish_one(int simd)
{
    static line_out_t want[FILM_PUBLISH_N], got;
    const px_cfg_t c = line_cfg(simd, 0);
    for (int i = 0; i < CVBS_LINE_MAX; i++) line_y[i] = (int16_t)rnd(-32768, 32767);
    for (int i = 0; i < CVBS_CHROMA_MAX; i++) {
        line_r[i] = (int16_t)rnd(-32768, 32767);
        line_g[i] = (int16_t)rnd(-32768, 32767);
        line_b[i] = (int16_t)rnd(-32768, 32767);
    }
    for (int i = 0; i < FILM_PUBLISH_N; i++) {
        const int *s = film_publish_grades[i];
        fm_cvbs_grade_set(s[0], s[1], s[2], s[3], s[4]);
        pixels_line(line_y, &c, line_r, line_g, line_b, out_of(&want[i]));
        for (int j = 0; j < i; j++)
            CHECK(!same_line(&want[j], &want[i]), "publish grades %d and %d have the same output", j, i);
    }

    /* A missing seqlock check tears a few lines in 150 000 here, so the host run needs this many publishes;
     * under qemu a tear is not representative and the run is slow, hence fewer. */
#if CVBS_NEON
    int updates = 4001;
#else
    int updates = 1000001;
#endif
    film_publish_done = 0;
    pthread_t writer;
    const int created = pthread_create(&writer, NULL, film_publish_writer, &updates);
    CHECK(created == 0, "could not start the publish writer: %d", created);
    if (created) return;
    int lines = 0, torn = 0;
    while (!__atomic_load_n(&film_publish_done, __ATOMIC_ACQUIRE)) {
        pixels_line(line_y, &c, line_r, line_g, line_b, out_of(&got));
        int match = 0;
        for (int i = 0; i < FILM_PUBLISH_N; i++) {
            if (same_line(&got, &want[i])) {
                match = 1;
                break;
            }
        }
        if (!match) torn++;
        lines++;
    }
    CHECK(pthread_join(writer, NULL) == 0, "could not join the publish writer");
    CHECK(lines > 0, "the publish writer finished before any line ran");
    CHECK(!torn, "simd %d: %d of %d lines mixed two grades", simd, torn, lines);
    pixels_line(line_y, &c, line_r, line_g, line_b, out_of(&got));
    CHECK(same_line(&got, &want[updates % FILM_PUBLISH_N]), "simd %d: the last published grade is not intact", simd);
}

static void film_publish(void)
{
    const uint32_t saved_rnd = rnd_state;
    int simd_levels = 1;
#if CVBS_NEON
    simd_levels = 2;
#endif
    for (int simd = 0; simd < simd_levels; simd++) film_publish_one(simd);
    rnd_state = saved_rnd;
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
}

/* The luma path for a grey pixel, as pixels_line_graded_fx() does it, and the chord before the taper. */
static int film_code(const grade_t *g, const grade_film_tables_t *t, int32_t yq, int32_t *kout) {
    const int32_t chord = fx_taper_apply(fx_chord_cubic_q15(yq, 0, 0, g), yq, g, t);
    int32_t lol, hil;
    fx_bounds(chord, 0, 0, yq, g, &lol, &hil);
    const int32_t fy = grade_lum_table_q6(yq, t);
    const int32_t yo = grade_clamp(fy, lol, hil);
    if (kout) *kout = chord;
    return grade_clamp(16 + ((220 * yo + 8192) >> 14), 16, 235);
}

/* The film ramp with Q6 endpoint interpolation: levels, repeats, the longest run and full-range monotonicity. */
static void film_ramp(void) {
    static const struct { int levels, collapsed, maxrun; int code[10], k[10]; } want[2] = {
        { 201, 19, 2, { 17, 24, 32, 48, 63, 127, 189, 219, 227, 234 }, { 511, 631, 760, 947, 999, 999, 999, 766, 651, 522 } },
        { 190, 30, 3, { 18, 23, 30, 44, 59, 127, 194, 223, 229, 233 }, { 288, 456, 625, 890, 999, 999, 999, 658, 487, 295 } },
    };
    static const double pts[10] = { 0.0, 0.05, 0.1, 0.18, 0.25, 0.5, 0.75, 0.9, 0.95, 1.0 };
    for (int film = CVBS_FILM_SOFT; film <= CVBS_FILM_STRONG; film++) {
        fm_cvbs_grade_set(100, 100, 0, 100, film);
        grade_t g;
        grade_read(&g);
        const grade_film_tables_t *t = &g.film_tab;
        int seen[256] = { 0 }, prev = -1, run = 1, maxrun = 1, collapsed = 0, levels = 0;
        for (int c = 16; c <= 235; c++) {
            const int32_t yq = (int32_t)nearbyintf((float)(c - 16) / 219.0f * (float)GRADE_ONE);
            const int oc = film_code(&g, t, yq, NULL);
            seen[oc] = 1;
            if (oc == prev) { collapsed++; run++; } else run = 1;
            if (run > maxrun) maxrun = run;
            CHECK(oc >= prev, "film %d ramp falls at input %d: %d after %d", film, c, oc, prev);
            prev = oc;
        }
        for (int i = 16; i <= 235; i++) levels += seen[i];
        const int w = film - 1;
        printf("film %d ramp: %d levels, %d collapsed, longest run %d\n", film, levels, collapsed, maxrun);
        CHECK(levels == want[w].levels && collapsed == want[w].collapsed && maxrun == want[w].maxrun,
              "film %d ramp %d/%d/%d, want %d/%d/%d", film, levels, collapsed, maxrun, want[w].levels, want[w].collapsed, want[w].maxrun);
        for (int i = 0; i < 10; i++) {
            int32_t k;
            const int32_t yq = (int32_t)nearbyintf((float)pts[i] * (float)GRADE_ONE);
            const int oc = film_code(&g, t, yq, &k);
            CHECK(oc == want[w].code[i] && k * 1000 / 32768 == want[w].k[i], "film %d at %.2f: code %d chord %d, want %d %d",
                  film, pts[i], oc, k * 1000 / 32768, want[w].code[i], want[w].k[i]);
        }
        int previous = 16, bad = 0;
        for (int32_t y = -32768; y <= 32767; y++) {
            const int oc = film_code(&g, t, y, NULL);
            if (oc >= previous && oc >= 16 && oc <= 235) {
                previous = oc;
                continue;
            }
            if (bad < 8) printf("FAIL film %d grey raw %d: code %d after %d\n", film, y, oc, previous);
            bad++;
            previous = oc;
        }
        CHECK(!bad, "film %d grey curve is not monotone and bounded over raw int16 (%d failures)", film, bad);
    }
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
}

/* Every Q6 input through both table implementations, with independent curve error and monotonicity checks. */
static void film_table_exhaustive(void) {
    for (int film = CVBS_FILM_SOFT; film <= CVBS_FILM_STRONG; film++) {
        fm_cvbs_grade_set(100, 100, 0, 100, film);
        grade_t g;
        grade_read(&g);
        const grade_film_tables_t *t = &g.film_tab;
        const grade_film_cfg_t *fp = &GRADE_FILM[film - 1];
        const double m = pow(0.18, 1.0 / 2.2);
        const double c1 = 1.0 - 1.4 * fp->c * m, c2 = 1.4 * fp->c * (1.0 + m) + 0.1 * fp->glow, c3 = -1.4 * fp->c;
        int32_t prev_q6 = -1, prev_code = -1, q6_drops = 0, code_drops = 0, neon_diffs = 0;
        double worst = 0.0;
        for (int32_t y = 0; y <= GRADE_ONE; y++) {
            const int32_t q6 = grade_lum_table_q6(y, t);
            if (q6 < prev_q6) q6_drops++;
            prev_q6 = q6;
            const int code = 16 + ((220 * q6 + 8192) >> 14);
            if (code < prev_code) code_drops++;
            prev_code = code;
            const double x = (double)y / GRADE_ONE;
            const double exact = ((double)fp->b + ((double)fp->w - fp->b) * (c1 * x + c2 * x * x + c3 * x * x * x)) * GRADE_ONE;
            const double error = fabs(q6 - exact);
            if (error > worst) worst = error;
#if CVBS_NEON
            if ((y & 15) == 0) {
                int16_t r0[8], r1[8];
                for (int lane = 0; lane < 8; lane++) {
                    int v0 = y + lane, v1 = y + 8 + lane;
                    if (v0 > GRADE_ONE) v0 = GRADE_ONE;
                    if (v1 > GRADE_ONE) v1 = GRADE_ONE;
                    r0[lane] = (int16_t)v0;
                    r1[lane] = (int16_t)v1;
                }
                int16x8_t q0, q1;
                grade_lut_q6_v16(vld1q_s16(r0), vld1q_s16(r1), t, &q0, &q1);
                int16_t o0[8], o1[8];
                vst1q_s16(o0, q0);
                vst1q_s16(o1, q1);
                for (int lane = 0; lane < 8; lane++) {
                    if (o0[lane] != grade_lum_table_q6(r0[lane], t)) neon_diffs++;
                    if (o1[lane] != grade_lum_table_q6(r1[lane], t)) neon_diffs++;
                }
            }
#endif
        }
        printf("film %d exhaustive table: max %.2f Q6, %d Q6 drops, %d code drops, %d NEON diffs\n",
               film, worst, q6_drops, code_drops, neon_diffs);
        CHECK(!q6_drops && !code_drops, "film %d table is not monotone over every Q6 input", film);
        CHECK(worst <= 4.0, "film %d table error reaches %.2f Q6", film, worst);
#if CVBS_NEON
        CHECK(!neon_diffs, "film %d NEON table differs from C in %d lanes", film, neon_diffs);
#endif
    }
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
}

/* The fixed-point chord at no colour spread is the slope of the film curve, clamped to [0, 1]. */
static void film_chord(void) {
    for (int film = CVBS_FILM_SOFT; film <= CVBS_FILM_STRONG; film++) {
        fm_cvbs_grade_set(100, 100, 0, 100, film);
        grade_t g;
        grade_read(&g);
        const grade_film_cfg_t *fp = &GRADE_FILM[film - 1];
        const double m = pow(0.18, 1.0 / 2.2);
        const double c1 = 1.0 - 1.4 * fp->c * m, c2 = 1.4 * fp->c * (1.0 + m) + 0.1 * fp->glow, c3 = -1.4 * fp->c;
        double worst = 0.0;
        for (int i = 0; i <= 200; i++) {
            const double x = i / 200.0;
            double slope = ((double)fp->w - fp->b) * (c1 + 2.0 * c2 * x + 3.0 * c3 * x * x);
            if (slope < 0.0) slope = 0.0;
            if (slope > 1.0) slope = 1.0;
            const double got = fx_chord_cubic_q15((int32_t)lround(x * GRADE_ONE), 0, 0, &g) / 32767.0;
            if (fabs(got - slope) > worst) worst = fabs(got - slope);
        }
        printf("film %d chord vs slope: worst %.4f\n", film, worst);
        CHECK(worst < 0.004, "film %d chord differs from the curve's slope by %.4f", film, worst);
        /* With a colour spread it is the secant between the clamped channel extremes. */
        static const int sp[][3] = { { 8192, 3000, -3000 }, { 12000, 2000, -6000 }, { 4000, 1000, -1500 }, { 15000, 3000, -500 } };
        for (unsigned i = 0; i < sizeof sp / sizeof *sp; i++) {
            const double m = fmin(fmax(sp[i][0] + sp[i][1], 0), GRADE_ONE) / GRADE_ONE;
            const double l = fmin(fmax(sp[i][0] + sp[i][2], 0), GRADE_ONE) / GRADE_ONE;
            const double fm = (double)fp->b + ((double)fp->w - fp->b) * (c1 * m + c2 * m * m + c3 * m * m * m);
            const double fl = (double)fp->b + ((double)fp->w - fp->b) * (c1 * l + c2 * l * l + c3 * l * l * l);
            double secant = (fm - fl) / (m - l);
            if (secant < 0.0) secant = 0.0;
            if (secant > 1.0) secant = 1.0;
            const double got = fx_chord_cubic_q15(sp[i][0], sp[i][1], sp[i][2], &g) / 32767.0;
            CHECK(fabs(got - secant) < 0.006, "film %d secant at %d %+d %+d: %.4f, want %.4f", film, sp[i][0], sp[i][1], sp[i][2], got, secant);
        }
        /* The Q6 endpoint table stays within one output code of the film curve's formula at every raw luma. */
        int bad = 0;
        for (int32_t y = 0; y <= GRADE_ONE; y++) {
            const double x = (double)y / GRADE_ONE;
            const double f = (double)fp->b + ((double)fp->w - fp->b) * (c1 * x + c2 * x * x + c3 * x * x * x);
            const int32_t exact = (int32_t)lround(f * GRADE_ONE);
            const int want_code = grade_clamp(16 + ((220 * exact + 8192) >> 14), 16, 235);
            const int got_code = film_code(&g, &g.film_tab, y, NULL);
            if (abs(got_code - want_code) <= 1) continue;
            if (bad < 8) printf("FAIL film %d raw %d: code %d, curve %d\n", film, y, got_code, want_code);
            bad++;
        }
        CHECK(!bad, "film %d differs from its curve by over one code at %d raw luma values", film, bad);
    }
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
}

static int32_t wide_clamp(int64_t v, int32_t lo, int32_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return (int32_t)v;
}

static int32_t wide_qrd(int64_t a, int64_t b) {
    return wide_clamp((a * b * 2 + 32768) >> 16, -32768, 32767);
}

typedef struct {
    int32_t base, chord, span, lol, hil;
} film_wide_ref_t;

/* The same fixed-point operations with wide intermediates, independent of the kernel's int16 lanes. */
static film_wide_ref_t film_wide_reference(int32_t raw, int32_t dhi, int32_t dlo,
                                           const grade_t *g, const grade_film_tables_t *t) {
    int64_t rc = raw;
    if (rc < 0) rc = 0;
    if (rc > GRADE_ONE) rc = GRADE_ONE;
    int64_t m = rc + dhi, l = rc + dlo;
    if (m < 0) m = 0;
    if (m > GRADE_ONE) m = GRADE_ONE;
    if (l < 0) l = 0;
    if (l > GRADE_ONE) l = GRADE_ONE;
    const int64_t sum = m + l;
    const int64_t e = wide_qrd(m, m) + wide_qrd(m, l) + wide_qrd(l, l);
    const int64_t q12 = g->f_fx_a1 + wide_qrd(g->f_fx_c2, sum) + wide_qrd(g->f_fx_c3, e);
    int32_t base = wide_clamp(q12, 0, 4096) * 8;
    if (base > 32767) base = 32767;
    int64_t idx = 0;
    if (raw > 0) idx = ((int64_t)raw * g->f_taper_mul) >> 8;
    if (idx > FILM_BINS - 1) idx = FILM_BINS - 1;
    const int32_t q8 = t->taper[idx];
    const int32_t tap15 = (q8 << 7) + (q8 >> 1);
    const int32_t chord = wide_qrd(base, tap15);
    const int64_t offhi = ((int64_t)chord * dhi + 16384) >> 15;
    const int64_t offlo = ((int64_t)chord * dlo + 16384) >> 15;
    int64_t upper = wide_clamp(g->f_fwbq6 - offhi, 0, GRADE_ONE);
    int64_t lower = wide_clamp(g->f_fbq6 - offlo, 0, GRADE_ONE);
    const int64_t span = m - l;
    if (span <= 13056) lower = 0;
    if (lower > upper) {
        const int64_t swap = lower;
        lower = upper;
        upper = swap;
    }
    return (film_wide_ref_t){ base, chord, (int32_t)span, (int32_t)lower, (int32_t)upper };
}

static void film_extreme_helpers(void) {
    static const int32_t raws[] = {
        -32768, -32767, -16321, -16320, -1, 0, 1, 63, 64, 1023, 1024,
        15039, 15040, 15041, 16000, 16319, 16320, 16321, 32766, 32767,
    };
    static const int32_t devs[] = { -32768, -32767, -16320, -1, 0, 1, 16320, 32766, 32767 };
    enum { RAW_N = sizeof raws / sizeof *raws, DEV_N = sizeof devs / sizeof *devs };
    int bad = 0;
#if CVBS_NEON
    int vbad = 0;
#endif
    for (int film = CVBS_FILM_SOFT; film <= CVBS_FILM_STRONG; film++) {
        fm_cvbs_grade_set(200, 0, -100, 50, film);
        grade_t g;
        grade_read(&g);
#if CVBS_NEON
        const int16x8_t a1 = vdupq_n_s16((int16_t)g.f_fx_a1);
        const int16x8_t c2 = vdupq_n_s16((int16_t)g.f_fx_c2);
        const int16x8_t c3 = vdupq_n_s16((int16_t)g.f_fx_c3);
        const int16x8_t mul = vdupq_n_s16((int16_t)g.f_taper_mul);
        const int16x8_t fb = vdupq_n_s16((int16_t)g.f_fbq6), fwb = vdupq_n_s16((int16_t)g.f_fwbq6);
#endif
        for (int i = 0; i < RAW_N; i++) {
            for (int hi = 0; hi < DEV_N; hi++) {
                for (int lo = 0; lo <= hi; lo++) {
                    const int32_t raw = raws[i], dhi = devs[hi], dlo = devs[lo];
                    const film_wide_ref_t ref = film_wide_reference(raw, dhi, dlo, &g, &g.film_tab);
                    const int32_t base = fx_chord_cubic_q15(raw, dhi, dlo, &g);
                    const int32_t chord = fx_taper_apply(base, raw, &g, &g.film_tab);
                    int32_t lol, hil;
                    fx_bounds(chord, dhi, dlo, raw, &g, &lol, &hil);
                    if (base != ref.base || chord != ref.chord || lol != ref.lol || hil != ref.hil) {
                        if (bad < 8) printf("FAIL wide reference film %d raw %d %+d %+d: %d %d %d %d, want %d %d %d %d\n",
                                            film, raw, dhi, dlo, base, chord, lol, hil, ref.base, ref.chord, ref.lol, ref.hil);
                        bad++;
                    }
#if CVBS_NEON
                    const int16x8_t rv = vdupq_n_s16((int16_t)raw);
                    const int16x8_t hv = vdupq_n_s16((int16_t)dhi), lv = vdupq_n_s16((int16_t)dlo);
                    int16x8_t span;
                    const int16x8_t basev = fx_chord_cubic_v8(rv, hv, lv, a1, c2, c3, &span);
                    int16x8_t chord0, chord1;
                    fx_taper_v16(basev, basev, rv, rv, mul, g.film_tab.taper, &chord0, &chord1);
                    int16x8_t lolv, hilv;
                    fx_bounds_v8(chord0, hv, lv, span, fb, fwb, &lolv, &hilv);
                    int16_t bases[8], chords[8], spans[8], lows[8], highs[8];
                    vst1q_s16(bases, basev);
                    vst1q_s16(chords, chord0);
                    vst1q_s16(spans, span);
                    vst1q_s16(lows, lolv);
                    vst1q_s16(highs, hilv);
                    for (int lane = 0; lane < 8; lane++) {
                        if (bases[lane] == ref.base && chords[lane] == ref.chord && spans[lane] == ref.span &&
                            lows[lane] == ref.lol && highs[lane] == ref.hil) continue;
                        if (vbad < 8) printf("FAIL NEON extreme film %d raw %d %+d %+d lane %d\n",
                                             film, raw, dhi, dlo, lane);
                        vbad++;
                    }
#endif
                }
            }
        }
    }
    CHECK(!bad, "%d scalar extreme cases differ from the wide reference", bad);
#if CVBS_NEON
    CHECK(!vbad, "%d NEON extreme lanes differ from the wide reference", vbad);
#endif
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
}

static int film_constant_case(int saturation, int contrast, int brightness, int gamma, int film,
                              int y, int r, int g, int b) {
    int out[3];
    grade_pixel5(saturation, contrast, brightness, gamma, film, y, r, g, b, out);
    grade_t gr;
    grade_read(&gr);
    const px_cfg_t c = line_cfg(0, 0);
    const int16_t py[2] = { (int16_t)y, (int16_t)y };
    const int32_t raw = grade_luma_raw(py, 0, &c);
    const int32_t sr = wide_clamp(((int64_t)r * gr.chroma + 4096) >> 13, -32768, 32767);
    const int32_t sg = wide_clamp(((int64_t)g * gr.chroma + 4096) >> 13, -32768, 32767);
    const int32_t sb = wide_clamp(((int64_t)b * gr.chroma + 4096) >> 13, -32768, 32767);
    int32_t dhi = sr, dlo = sr;
    if (sg > dhi) dhi = sg;
    if (sb > dhi) dhi = sb;
    if (sg < dlo) dlo = sg;
    if (sb < dlo) dlo = sb;
    const film_wide_ref_t ref = film_wide_reference(raw, dhi, dlo, &gr, &gr.film_tab);
    const int32_t lo = grade_q31(47 * r + 157 * g + 16 * b, gr.kl);
    const int32_t cb = grade_q31(112 * b - 86 * g - 26 * r, gr.kc);
    const int32_t cr = grade_q31(112 * r - 102 * g - 10 * b, gr.kc);
    const int32_t fy = grade_lum_table_q6(raw, &gr.film_tab);
    const int32_t yc = grade_clamp(fy, ref.lol, ref.hil);
    const int32_t yo = wide_clamp((int64_t)yc + wide_qrd(lo, ref.chord), -32768, 32767);
    const int32_t cbw = wide_qrd((int64_t)cb * 2, ref.chord);
    const int32_t crw = wide_qrd((int64_t)cr * 2, ref.chord);
    const int want[3] = {
        grade_clamp(16 + (int32_t)((220 * (int64_t)yo + 8192) >> 14), 16, 235),
        grade_clamp(128 + ((cbw + 16) >> 5), 16, 240),
        grade_clamp(128 + ((crw + 16) >> 5), 16, 240),
    };
    if (!memcmp(out, want, sizeof out)) return 0;
    printf("FAIL constant sat %d film %d Y %d RGB %d %d %d: got %d %d %d, want %d %d %d\n",
           saturation, film, y, r, g, b, out[0], out[1], out[2], want[0], want[1], want[2]);
    return 1;
}

static void film_extreme_pixels(void) {
    static const int ys[] = { -32768, -1, 0, 1, 1023, 1024, 15039, 15040, 15041, 16000, 16319, 16320, 16321, 32767 };
    static const int sats[] = { 0, 100, 200 };
    int bad = 0;
    for (int film = CVBS_FILM_SOFT; film <= CVBS_FILM_STRONG; film++) {
        for (unsigned s = 0; s < sizeof sats / sizeof *sats; s++) {
            for (unsigned yi = 0; yi < sizeof ys / sizeof *ys; yi++) {
                for (int pattern = 0; pattern < 8; pattern++) {
                    const int r = pattern & 1 ? 32767 : -32768;
                    const int g = pattern & 2 ? 32767 : -32768;
                    const int b = pattern & 4 ? 32767 : -32768;
                    const int contrast = pattern & 1 ? 0 : 200;
                    const int brightness = pattern & 2 ? -100 : 100;
                    const int gamma = pattern & 4 ? 50 : 200;
                    bad += film_constant_case(sats[s], contrast, brightness, gamma, film, ys[yi], r, g, b);
                }
            }
        }
    }
    CHECK(!bad, "%d constant extreme pixels differ from the wide reference", bad);
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
}

static void film_chroma(void) {
    /* Y 235/250 and 16/20 input codes: chroma is reduced against film Off; the midtone keeps it. */
    static const int ys[] = { 235, 250, 16, 20 };
    for (int film = CVBS_FILM_SOFT; film <= CVBS_FILM_STRONG; film++) {
        int on[3], off[3];
        for (unsigned i = 0; i < sizeof ys / sizeof *ys; i++) {
            grade_pixel5(100, 100, 0, 100, film, ys[i] * 64, 8 * 64, -3 * 64, -10 * 64, on);
            grade_pixel5(100, 100, 0, 100, CVBS_FILM_OFF, ys[i] * 64, 8 * 64, -3 * 64, -10 * 64, off);
            const int con = abs(on[1] - 128) + abs(on[2] - 128), coff = abs(off[1] - 128) + abs(off[2] - 128);
            printf("film %d Y %d chroma %d -> %d (off %d)\n", film, ys[i], coff, con, coff);
            CHECK(con < coff, "film %d did not fade chroma at Y %d: %d against %d", film, ys[i], con, coff);
        }
        grade_pixel5(100, 100, 0, 100, film, 128 * 64, 20 * 64, -7 * 64, -25 * 64, on);
        grade_pixel5(100, 100, 0, 100, CVBS_FILM_OFF, 128 * 64, 20 * 64, -7 * 64, -25 * 64, off);
        CHECK(abs(on[1] - off[1]) <= 1 && abs(on[2] - off[2]) <= 1, "film %d midtone chroma changed: %d %d against %d %d", film, on[1], on[2], off[1], off[2]);
    }
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
}

/* Scalar and NEON bits over random lines, plus a checksum of the scalar output so a change to either shows. */
static void film_bits(void) {
    static line_out_t a;
#if CVBS_NEON
    static line_out_t b, c1, c2;
    int diffs = 0, dispatch = 0;
#endif
    uint32_t sum = 2166136261u;
    static const int grades[][2] = {
        { 100, CVBS_FILM_SOFT }, { 100, CVBS_FILM_STRONG }, { 70, CVBS_FILM_SOFT }, { 200, CVBS_FILM_STRONG },
        { 40, CVBS_FILM_SOFT }, { 0, CVBS_FILM_STRONG }, { 150, CVBS_FILM_SOFT },
    };
    for (unsigned i = 0; i < sizeof grades / sizeof *grades; i++) {
        fm_cvbs_grade_set(grades[i][0], 100, 0, 100, grades[i][1]);
        grade_t g;
        grade_read(&g);
        const px_cfg_t c = line_cfg(1, 1);
        const grade_film_tables_t *t = &g.film_tab;
        for (int round = 0; round < 40; round++) {
            const int quiet = round & 1;     /* small chroma swings, as in a real picture, and full-range ones */
            for (int x = 0; x < CVBS_LINE_MAX; x++) line_y[x] = (int16_t)rnd(-32768, 32767);
            for (int x = 0; x < CVBS_CHROMA_MAX; x++) {
                const int span = quiet ? 3000 : 32767;
                line_r[x] = (int16_t)rnd(-span, span);
                line_g[x] = (int16_t)rnd(-span, span);
                line_b[x] = (int16_t)rnd(-span, span);
            }
            static grade_colour_t col;
            grade_colour(&c, line_r, line_g, line_b, &g, &col);
            for (int grey = 0; grey < 2; grey++) {
                const grade_colour_t *k = grey ? NULL : &col;
                pixels_line_graded_fx(line_y, &c, k, &g, t, out_of(&a));
                for (int y = 0; y < CVBS_OUT_W; y++) sum = (sum ^ a.y[y]) * 16777619u;
                for (int x = 0; x < CVBS_OUT_W / 2; x++) { sum = (sum ^ a.cb[x]) * 16777619u; sum = (sum ^ a.cr[x]) * 16777619u; }
#if CVBS_NEON
                pixels_line_graded_neon_fx_pix(line_y, &c, k, &g, t, out_of(&b));
                diffs += !same_line(&a, &b);
#endif
            }
        }
    }
#if CVBS_NEON
    /* pixels_line() with simd off and on are one picture (weights fixed at 0). */
    for (int round = 0; round < 20; round++) {
        fm_cvbs_grade_set(100, 100, 0, 100, 1 + (round & 1));
        for (int x = 0; x < CVBS_LINE_MAX; x++) line_y[x] = (int16_t)rnd(-12000, 20000);
        for (int x = 0; x < CVBS_CHROMA_MAX; x++)
            line_r[x] = (int16_t)rnd(-4000, 4000), line_g[x] = (int16_t)rnd(-4000, 4000), line_b[x] = (int16_t)rnd(-4000, 4000);
        const px_cfg_t c0 = line_cfg(0, 0), c1cfg = line_cfg(1, 0);
        pixels_line(line_y, &c0, line_r, line_g, line_b, out_of(&c1));
        pixels_line(line_y, &c1cfg, line_r, line_g, line_b, out_of(&c2));
        dispatch += !same_line(&c1, &c2);
    }
#endif
    printf("film fixed checksum %08x (%s)\n", sum, CVBS_NEON ? "NEON build, C path" : "C");
    CHECK(sum == 0xefaad2eau, "film fixed checksum %08x, expected 0xefaad2ea", sum);
#if CVBS_NEON
    printf("NEON film kernel: %d differing lines, %d through pixels_line\n", diffs, dispatch);
    CHECK(!diffs && !dispatch, "NEON film kernel differs from C on %d lines (%d through pixels_line)", diffs, dispatch);
#endif
    fm_cvbs_grade_set(100, 100, 0, 100, CVBS_FILM_OFF);
}

static int clampi(int v) {
    if (v < 0) return 0;
    if (v > 255) return 255;
    return v;
}
/* ---- synthetic test card through pixels_line(): grey ramp, saturated bars, near-black and
 * near-white patches. Luma is BT.601, offsets are RGB minus luma in Q6, as the decoder hands them over;
 * three chroma samples per eight pixels (the line has CVBS_CHROMA_MAX of them). ---- */
static void card_render(const char *dir, const char *name, int contrast, int film) {
    enum { W = CVBS_OUT_W, H = 240 };
    static uint8_t img[H * W * 3];
    static uint16_t cb_base[CVBS_PX_GROUPS];
    static uint8_t cb_idx[CVBS_PX_GROUPS][16];
    px_cfg_t c = line_cfg(0, 0);
    for (int g = 0; g < CVBS_PX_GROUPS; g++) {
        cb_base[g] = (uint16_t)(3 * g);
        for (int j = 0; j < 8; j++) {
            cb_idx[g][2 * j] = (uint8_t)(2 * (j * 3 / 8));
            cb_idx[g][2 * j + 1] = (uint8_t)(2 * (j * 3 / 8) + 1);
        }
    }
    c.cbase = cb_base;
    c.cidx = cb_idx;
    fm_cvbs_grade_set(100, 101, 0, 100, CVBS_FILM_OFF);     /* the first neutral call is a no-op */
    fm_cvbs_grade_set(100, contrast, 0, 100, film);
    for (int rr = 0; rr < H; rr++) {
        int rgb[W][3];
        for (int xx = 0; xx < W; xx++) {
            int *px = rgb[xx];
            if (rr < 80) {                         /* full grey ramp */
                px[0] = px[1] = px[2] = xx * 255 / (W - 1);
            } else if (rr < 160) {                 /* saturated bars */
                static const int bars[][3] = {
                    { 255, 0, 0 }, { 0, 255, 0 }, { 0, 0, 255 }, { 255, 255, 0 },
                    { 0, 255, 255 }, { 255, 0, 255 }, { 255, 255, 255 }, { 0, 0, 0 },
                };
                memcpy(px, bars[xx * 8 / W], 3 * sizeof(int));
            } else {                               /* neutral then coloured patches on steps of luma */
                static const int py[] = { 0, 5, 12, 16, 20, 28, 48, 80, 120, 170, 205, 220, 235, 245, 255 };
                const int y = py[xx * (int)(sizeof py / sizeof *py) / W];
                static const int cs[][3] = { { 30, -10, -25 }, { -20, 12, 25 }, { 25, 25, -30 }, { -15, -15, 30 } };
                const int *o = cs[(rr - 160) / 20 & 3];
                const int coloured = rr >= 200;
                for (int k = 0; k < 3; k++) px[k] = clampi(y + (coloured ? o[k] : 0));
            }
        }
        for (int xx = 0; xx < W; xx++) {
            const int *px = rgb[xx];
            const int y601 = (int)lround(0.299 * px[0] + 0.587 * px[1] + 0.114 * px[2]);
            line_y[xx] = (int16_t)(y601 * 64);
        }
        for (int k = 0; k < CVBS_CHROMA_MAX; k++) {
            const int g = k / 3, j = k % 3;
            const int xx = g * 8 + (j * 8 + 3) / 3 - 1;
            const int *px = rgb[xx < W ? xx : W - 1];
            const int y601 = (int)lround(0.299 * px[0] + 0.587 * px[1] + 0.114 * px[2]);
            line_r[k] = (int16_t)((px[0] - y601) * 64);
            line_g[k] = (int16_t)((px[1] - y601) * 64);
            line_b[k] = (int16_t)((px[2] - y601) * 64);
        }
        static line_out_t o;
        pixels_line(line_y, &c, line_r, line_g, line_b, out_of(&o));
        for (int xx = 0; xx < W; xx++) {
            const double yy = 1.164384 * (o.y[xx] - 16), u = o.cb[xx / 2] - 128, v = o.cr[xx / 2] - 128;
            uint8_t *d = img + ((size_t)rr * W + xx) * 3;
            d[0] = (uint8_t)clampi((int)lround(yy + 1.792741 * v));
            d[1] = (uint8_t)clampi((int)lround(yy - 0.213249 * u - 0.532909 * v));
            d[2] = (uint8_t)clampi((int)lround(yy + 2.112402 * u));
        }
    }
    char path[512];
    snprintf(path, sizeof path, "%s/%s.ppm", dir, name);
    FILE *f = fopen(path, "wb");
    if (!f) { perror(path); fails++; return; }
    fprintf(f, "P6\n%d %d\n255\n", W, H);
    fwrite(img, 1, sizeof img, f);
    fclose(f);
    printf("card %s\n", path);
}
#endif

int main(int argc, char **argv) {
#ifdef CVBS_OUT_YUV
    film_off_identity();
    film_state();
    film_snapshot_isolation();
    film_publish();
    film_ramp();
    film_table_exhaustive();
    film_chord();
    film_extreme_helpers();
    film_extreme_pixels();
    film_chroma();
    film_bits();
    if (argc > 1) {
        card_render(argv[1], "film_off", 100, CVBS_FILM_OFF);
        card_render(argv[1], "film_soft", 100, CVBS_FILM_SOFT);
        card_render(argv[1], "film_strong", 100, CVBS_FILM_STRONG);
        card_render(argv[1], "film_c140_off", 140, CVBS_FILM_OFF);
    }
#endif
    puts(fails ? "FAIL" : "film: ok");
    return fails != 0;
}
