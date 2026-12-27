// SPDX-License-Identifier: AGPL-3.0-or-later
/* pace.h against a simulated panel, camera and radio, each with its own clock: from any phase the refresh ends up right
 * behind the rows and stays there for a flight, and the panel is not touched more than it must. */
#include <stdio.h>
#include <stdlib.h>
#include "../view/pace.h"

static int g_fails;
#define CHECK(c, ...) do { if (!(c)) { g_fails++; printf("FAIL %s:%d %s: ", __func__, __LINE__, #c); printf(__VA_ARGS__); printf("\n"); } } while (0)
static double rnd(void) { return rand() / (RAND_MAX + 1.0); }

typedef struct { int sets, late, off; double low, high, end; double ahead[2], mean; int looks, held, held_late; double trim[2]; int soon, soon_late; double soon_mean; int soon_looks; double step, most; } result_t;   /* step, most: of the clock, ppm */   /* from ahead on: after two minutes; soon: from 20 s to then */
static double g_miss;                   /* every start is this much off */
static pace_t g_last;                   /* as the last flight left it */
static int g_goes_on;                   /* the next one begins with that: the camera was switched to another standard */
static double g_away = -1;              /* after half the time no picture for 4 s, then the camera's fields begin this much later */
static int g_lock;                      /* the panel's clock follows (trim.c) */
static int g_cold;                      /* the camera warms up as measured: 11 ppm faster at first, 26 s */
/* How much later than the middle one a field's latest rows are written, us: measured on the goggles 2026-12-14 (56000 fields,
 * 20 MHz, four antennas on the radio's second core), the part of the fields below each */
static double measured(void) {
    static const double part[] = { 0, 0.01, 0.10, 0.25, 0.50, 0.75, 0.90, 0.95, 0.97, 0.98, 0.99, 0.995, 0.998, 0.999, 0.9995, 0.9999, 1 };
    static const double us[] = { -301, -204, -129, -73, 0, 101, 246, 371, 465, 536, 663, 779, 909, 987, 1057, 1335, 1752 };
    const double u = rnd();
    int i = 1;
    while (part[i] < u) i++;
    return us[i - 1] + (us[i] - us[i - 1]) * (u - part[i - 1]) / (part[i] - part[i - 1]);
}
static int g_real;                      /* the rows of a field come that late */
static double g_bias;                   /* the camera's rate is thought to be off by this part, for good */
static int g_win_y0, g_win_rows = PACE_ROWS;
/* skew: of the panel's clock against the radio's; known: what is thought of it; field: the camera's, true time */
static result_t fly(double phase, double skew, double known, double field, double jitter, int seconds) {
    pace_t p;
    pace_init(&p, known);
    p.lock = g_lock;
    if (g_goes_on) { p = g_last; pace_new(&p); p.set = 0; p.vsync = 0; }
    pace_window(&p, g_win_y0, g_win_rows);
    const double slow = 1 / (1 + skew);         /* the panel's us, the radio's being true */
    double vs = 1e6, f = vs + phase;
    result_t r = { 0, 0, 0, 1e9, -1e9, -1e9, { 1e9, -1e9 }, 0, 0, 0, 0, { 1e9, -1e9 }, 0, 0, 0, 0, 0, 0 };
    const int fields = (int)(seconds * 1e6 / field);
    const double warm = field;
    double was[90] = { 0 };                     /* the camera's rate is known 1.5 s late: the middle of 3 s */
    for (int i = 0; i < fields; i++, f += field) {
        if (g_cold) field = warm * (1 - 11e-6 * exp(-i * warm / 26e6));
        if (g_away >= 0 && i == fields / 2) { pace_new(&p); f += 240 * field + g_away; }
        while (vs < f) {
            pace_vsync(&p, vs + 20 + rnd() * 80);
            const double c = pace_clock(&p);
            if (fabs(c - p.clock) > r.step) r.step = fabs(c - p.clock);
            if (fabs(c) > r.most) r.most = fabs(c);
            p.clock = c; vs += pace_period(&p) * slow;
        }
        if (g_lock && i % 8 == 0 && p.field > 0 && was[i % 90] > 0) p.field = was[i % 90] * (1 + g_bias + (rnd() - 0.5) * 0.6e-6);
        was[i % 90] = field;
        if (i == (int)(10e6 / field)) p.skew = skew;    /* known to 1 ppm by then, as measured */
        if (p.due) {
            pace_begin(&p);                     /* the next field does not wait for the panel */
            const double at = p.at;
            pace_set(&p);
            if (TG_PANEL_FIXED) CHECK(p.h == PACE_MODE[p.m].h && p.v == PACE_MODE[p.m].v && p.m == (field > 18000), "%d x %d, mode %d", p.h, p.v, p.m);
            else CHECK(p.h > PACE_H * 0.852 && p.h < PACE_H * 1.241 && p.h >= PACE_H_MIN && p.v >= PACE_V_MIN && p.v <= PACE_V_MAX, "%d x %d", p.h, p.v);
            const double T = pace_period(&p) * slow;
            vs = at + ceil((f + 25000 - at) / T) * T + (rnd() - 0.3) * 1000 + g_miss;
            r.sets++;
            continue;                           /* the panel is off for a moment */
        }
        pace_begin(&p);
        double least = 1e9;
        const double T = pace_period(&p) * slow;
        const int step = g_win_rows / 15;
        const double line_in = (field > 18000 ? 288 * 64.0 : 240 * 63.5556) / g_win_rows;
        for (int row = 0; row < g_win_rows; row += step) {
            if ((i == 30 || (g_away >= 0 && i == fields / 2 + 180)) && row == 2 * step) p.field = field;         /* known in the middle of one */
            static double late;
            if (!row) late = measured() + 301;
            const double t = f + row * line_in + (g_real ? late + rnd() * 100 : rnd() * jitter);
            pace_rows(&p, row, t);
            double w = fmod(vs + (PACE_MODE[p.m].blank + g_win_y0 + row) * pace_row(&p) * slow - t, T);
            if (w < 0) w += T;
            if (w > T * 0.8) w -= T;
            if (w < least) least = w;
        }
        pace_end(&p);
        if (i < 90 || !p.set) continue;
        if (least < r.low) r.low = least;
        if (least > r.high) r.high = least;
        if (i > fields - 600 && least > r.end) r.end = least;
        if (i * field > 120e6 && p.set && !p.n) {
            r.mean += p.ahead; r.looks++;
            if (p.ahead < r.ahead[0]) r.ahead[0] = p.ahead;
            if (p.ahead > r.ahead[1]) r.ahead[1] = p.ahead;
            if (p.clock < r.trim[0]) r.trim[0] = p.clock;
            if (p.clock > r.trim[1]) r.trim[1] = p.clock;
        }
        if (i * field > 30e6 && i * field < 120e6 && p.set && !p.n) { r.soon_mean += p.ahead; r.soon_looks++; }
        if (i * field > 120e6) { r.held++; r.held_late += least < 0; }
        else if (i * field > 20e6 && p.set) { r.soon++; r.soon_late += least < 0; }
        if (g_away < 0 || i < fields / 2 || i > fields - 600) r.late += least < 0;
    }
    r.off = p.off;
    if (r.looks) r.mean /= r.looks;
    if (r.soon_looks) r.soon_mean /= r.soon_looks;
    g_last = p;
    return r;
}

/* The Goggles N3's panel leaves little room around the picture (PACE_H_MIN), so fewer pairs of factors: without a clock that
 * follows, the nearest is up to 16 ppm off instead of 3, and in ten minutes the panel is set up to twice more, with no late rows. With one it is all the same. */
static const int few = PACE_H_MIN > 0;
/* A panel whose timing stays DJI's follows with its clock only: the flights without one are not for it. PAL needs a 50 Hz mode */
static const int fixed = TG_PANEL_FIXED, stds = TG_PANEL_FIXED && !TG_PANEL_PAL_MODE ? 1 : 2;
/* The way to the aim with the radio's small pieces: a start that misses by up to 0.9 ms, the camera's rate known to 2 ppm after half
 * a second, and the fields' own scatter as measured on the goggles (2026-12-19). Returns the s from the first field until the margin
 * stays within 100 us of the aim; *low: its least on the way */
static double small_scatter(void) {
    static const double part[] = { 0, .05, .25, .5, .75, .9, .97, .99, .9964, .9992, 1 }, us[] = { -90, -60, -28, 0, 35, 85, 150, 230, 385, 495, 800 };
    const double u = rnd();
    int i = 1;
    while (part[i] < u) i++;
    return us[i - 1] + (us[i] - us[i - 1]) * (u - part[i - 1]) / (part[i] - part[i - 1]);
}
static double settle(int run, double F, double *low, int *late, int *sets) {
    pace_t p;
    pace_init(&p, 18e-6);
    p.lock = 1; pace_aim(&p, 1);
    const double slow = 1 / (1 + 18e-6 + (rnd() - 0.5) * 2e-6), field = F * (1 + (rnd() - 0.5) * 120e-6), cold = run % 2 ? 11e-6 : 0;
    const double lines = F > 18000 ? 288 * 64.0 : 240 * 63.5556;
    double vs = 1e6, f = vs + rnd() * F, bad = 0;
    for (int i = 0; i < (int)(40e6 / F); i++) {
        const double fl = field * (1 - cold * exp(-i * F / 26e6));
        f += fl;
        while (vs < f) { pace_vsync(&p, vs + 20 + rnd() * 80); p.clock = pace_clock(&p); vs += pace_period(&p) * slow; }
        if (i >= 32 && i % 8 == 0) p.field = fl * (1 + (rnd() - 0.5) * (i < 184 ? 4e-6 : 0.6e-6));
        pace_begin(&p);
        if (p.due) {
            const double at = p.at, missed = rnd() < 0.4 ? 100 + rnd() * 100 : rnd() * 900;
            pace_set(&p);
            const double T = pace_period(&p) * slow;
            vs = at + ceil((f + 90000 - at) / T) * T + missed;
            f += 5 * fl; i += 5;
            pace_started(&p, missed + (rnd() - 0.5) * 80);
            (*sets)++;
            continue;
        }
        const double T = pace_period(&p) * slow, s = small_scatter();
        double least = 1e9;
        for (int row = 0; row < PACE_ROWS; row += 72) {
            const double t = f + row * lines / PACE_ROWS + s + 250 + rnd() * 20;
            pace_rows(&p, row, t);
            double w = fmod(vs + (PACE_MODE[p.m].blank + row) * pace_row(&p) * slow - t, T);
            if (w < 0) w += T;
            if (w > T * 0.8) w -= T;
            if (w < least) least = w;
        }
        pace_end(&p);
        if (!p.set) continue;
        const double margin = least + s - 85;           /* without the field's own scatter: the third lowest of 30 */
        if (fabs(margin - PACE_AHEAD_SMALL) > 100) bad = i * F / 1e6;
        if (margin < *low) *low = margin;
        *late += least < 0;
    }
    return bad;
}

int main(void) {
    const double NTSC = 1001e6 / 60000, PAL = 20000;
    if (!fixed) for (int pal = 0; pal < 2; pal++) for (int k = 0; k < 12; k++) for (int d = -2; d <= 2; d++) {
        const double field = pal ? PAL : NTSC;
        const double ppm = d * 20e-6;
        /* a known skew: set once, good for ten minutes */
        result_t r = fly(k * field / 12, ppm, ppm, field * (1 + d * 13e-6), 500, 600);
        CHECK(r.sets <= 1 + 2 * few && !r.late, "phase %d, %d: set %d times, %d late, %.0f..%.0f", k, d, r.sets, r.late, r.low, r.high);
        CHECK(r.high < (few ? 9000 : 5000), "phase %d, %d: up to %.0f ahead", k, d, r.high);
        /* goggles that are new to it: at most once more */
        r = fly(k * field / 12, ppm, 0, field, 500, 300);
        CHECK(r.sets <= 2 + few && !r.off && r.late < 200, "phase %d, skew %.0f ppm: set %d times, %d late", k, ppm * 1e6, r.sets, r.late);
    }
    /* the skew from the frames' arrival: a guess is soon corrected, what is known stays, a gain change (a gap of unknown
     * length) does no harm */
    for (int d = -2; d <= 2; d++) {
        skew_t s, s2;
        skew_init(&s, 18e-6, SKEW_GUESS);
        skew_init(&s2, d * 20e-6, SKEW_KNOWN);
        double t = 5e6, at30 = 0, off = 0;
        for (int i = 0; i < 60 * 1879; i++) {
            const double us = 8176 / 15.36, late = 100 + rnd() * rnd() * 1000;
            t += us * (1 + d * 20e-6);
            if (i % 20000 == 19999) { t += 20000 + rnd() * 9000; skew_gap(&s); skew_gap(&s2); }
            skew_frame(&s, us, t + late); skew_frame(&s2, us, t + late);
            if (i == 30 * 1879) at30 = skew_now(&s);
            off = fmax(off, fabs(skew_now(&s2) - d * 20e-6));
        }
        CHECK(fabs(at30 - d * 20e-6) < 5e-6 && fabs(skew_now(&s) - d * 20e-6) < 2.5e-6 && off < 1e-6, "%d ppm: after 30 s %.1f, 60 s %.1f, known off by %.1f", d * 20, at30 * 1e6, skew_now(&s) * 1e6, off * 1e6);
    }
    /* a picture that begins half a period off, where too late and too early are the same */
    if (!fixed) for (int k = 0; k < 200; k++) {
        const result_t r = fly(k * NTSC / 200, 18e-6, 18e-6, NTSC, 900, 10);
        CHECK(r.sets == 1 && !r.late && r.high < 2700, "phase %d: set %d times, %d late, %.0f..%.0f", k, r.sets, r.late, r.low, r.high);
    }
    if (!fixed) for (int k = 0; k < 200; k++) {     /* PAL, with a panel that still runs at 59.94 Hz */
        const result_t r = fly(k * PAL / 200, 18e-6, 18e-6, PAL, 900, 10);
        CHECK(r.sets == 1 && !r.late && r.high < 2700, "PAL, phase %d: set %d times, %d late, %.0f..%.0f", k, r.sets, r.late, r.low, r.high);
    }
    if (!fixed) for (int k = 0; k < 200; k++) {     /* switched from one to the other while it is shown */
        const double field = k & 1 ? PAL : NTSC;
        const result_t r = fly(k * field / 200, 18e-6, 18e-6, field, 900, 10);
        CHECK(r.sets == 1 && !r.late && r.high < 2700, "switched to %s, phase %d: set %d times, %d late, %.0f..%.0f", k & 1 ? "PAL" : "NTSC", k, r.sets, r.late, r.low, r.high);
        g_goes_on = 1;
    }
    g_goes_on = 0;
    /* a camera that warms up, as measured: where it ends is known after 3 s; one that is warm, or cools down, gets nothing */
    for (int d = -1; d <= 1; d++) for (int k = 0; k < 20; k++) {
        rate_t r = { 0 };
        double at = 0, before[2] = { 0, 0 }, field = 0, warm = 0;
        for (int i = 0; i < RATE_PAIRS + 12; i++) {
            const double now = at + (rnd() - 0.5) * 1.0 + (rnd() < 0.02 ? 976 : 0);
            if (i > 1) rate_pair(&r, now - before[0]);
            before[0] = before[1]; before[1] = now;
            at += 256255.0 * (1 - d * 12.5e-6 * exp(-(i / 59.94 + 1) / PACE_TAU));
        }
        CHECK(rate_now(&r, &field, &warm) && fabs(field / 256255.0 - 1) < 13e-6, "%.3f", field);
        const double left = d == 1 ? 12.5e-6 * exp(-2.6 / PACE_TAU) : 0;
        CHECK(fabs(warm - left) < 4e-6, "%d: %.1f ppm to go, not %.1f", d, warm * 1e6, left * 1e6);
    }
    /* the quad was switched off and on: its fields begin at another moment, and the panel follows, once. After a picture
     * that was only lost they do not, and the panel is left alone, wherever it was. */
    if (!fixed) for (int k = 0; k < 100; k++) {
        g_away = k * NTSC / 100;
        result_t r = fly(4000, 18e-6, 18e-6, NTSC, 900, 60);
        CHECK(r.sets <= 2 && !r.off && !r.late && r.end < 3300, "back %.0f later: set %d times, %d late, %.0f ahead", g_away, r.sets, r.late, r.end);
        g_away = 0; g_miss = k * 40;
        r = fly(4000, 18e-6, 18e-6, NTSC, 900, 60);
        CHECK(r.sets == 1 && !r.late, "back as it was, %.0f: set %d times, %d late", g_miss, r.sets, r.late);
        g_miss = 0;
    }
    g_away = -1;
    /* a panel that never starts where it should must not blink for ever */
    g_miss = -3000;
    const result_t never = fly(4000, 18e-6, 18e-6, NTSC, 500, 120);
    CHECK(!pace_again(600, 1, 0) && pace_again(1800, 1, 0) && !pace_again(1800, 2, 0) && pace_again(5000, 2, 0) && pace_again(-7600, 3, 0), "which starts are done again");
    CHECK(!pace_again(1800, 1, 1) && !pace_again(2400, 1, 1) && pace_again(5000, 1, 1) && pace_again(-600, 1, 1), "which starts are done again with a clock that follows");
    CHECK(pace_same(7870 - 7771, 100, 16683) && pace_same(8670 + 8112, 100, 16683) && !pace_same(7870 + 600, 100, 16683) && !pace_same(100 + 8500, 100, 16683), "which starts were fast");
    CHECK(fixed || (never.sets == PACE_SETS && never.off), "set %d times, off %d", never.sets, never.off);
    g_miss = 0;
    /* how far a start missed: one wait that returned at once, a late wake-up and the period do not matter */
    double t[7] = { 500000 + 16683, 500040 + 2 * 16683, 500020 + 3 * 16683, 500900 + 4 * 16683, 503000, 500030 + 6 * 16683, 500010 + 7 * 16683 };
    CHECK(fabs(pace_missed(500000 - 40 * 16683 + 7600, 16683, t, 7) + 7570) < 50, "%.0f", t[3]);
    /* cameras without interlace: 262 or 263 lines in every field */
    if (!fixed) for (int l = 262; l <= 263; l++) {
        const result_t r = fly(5000, 18e-6, 18e-6, NTSC * l / 262.5, 500, 300);
        CHECK(r.sets <= 1 + few && !r.late, "%d lines: set %d times, %d late, %.0f..%.0f", l, r.sets, r.late, r.low, r.high);
    }
    /* a clock that follows: from a cold camera the margin is at the aim after two minutes and stays there for a quarter of
     * an hour, the panel is set once, and no more fields have late rows than the measured scatter gives at that aim. A
     * look's own scatter is 0.3 ms either way (the third lowest of 30). */
    g_lock = g_real = g_cold = 1;
    for (int pal = 0; pal < stds; pal++) for (int k = 0; k < 6; k++) for (int d = -2; d <= 2; d++) {
        const double field = (pal ? PAL : NTSC) * (1 + d * 35e-6);      /* cameras are not all alike either */
        const char *name = pal ? "PAL" : "NTSC";
        g_miss = k * 400;                                               /* a start up to 2 ms late is not done again */
        const result_t r = fly(k * field / 6, d * 20e-6, k & 1 ? d * 20e-6 : 0, field, 0, 900);
        CHECK(r.sets == 1 && !r.off, "%s, phase %d, %d: set %d times", name, k, d, r.sets);
        CHECK(fabs(r.mean - PACE_AHEAD) < 60 && r.ahead[0] > 0 && r.ahead[1] < PACE_AHEAD + 400, "%s, phase %d, %d: %.0f ahead, %.0f..%.0f", name, k, d, r.mean, r.ahead[0], r.ahead[1]);
        CHECK(r.held_late * 250 < r.held, "%s, phase %d, %d: %d of %d fields late", name, k, d, r.held_late, r.held);
        CHECK(r.soon_late * 100 < r.soon && r.soon_mean > PACE_AHEAD - 60, "%s, phase %d, %d: %d of %d fields late in the first two minutes, %.0f ahead", name, k, d, r.soon_late, r.soon, r.soon_mean);
        CHECK(r.trim[0] > -PACE_TRIM + 15 && r.trim[1] < PACE_TRIM - 15, "%s, phase %d, %d: clock %.1f..%.1f ppm", name, k, d, r.trim[0], r.trim[1]);
        CHECK(r.step <= PACE_STEP + 1e-9 && r.most <= PACE_TRIM + 1e-9, "%s, phase %d, %d: the clock moved by %.2f ppm at once, up to %.1f", name, k, d, r.step, r.most);
        if (!k && !d) printf("%s, clock follows: %.0f us ahead (%.0f..%.0f), %d of %d fields late, clock %.1f..%.1f ppm\n", name, r.mean, r.ahead[0], r.ahead[1], r.held_late, r.held, r.trim[0], r.trim[1]);
    }
    g_miss = 0;
    /* a rate or a skew that stays wrong by some ppm is learnt: the margin is at the aim all the same */
    for (int pal = 0; pal < stds; pal++) for (int b = -1; b <= 1; b += 2) for (int k = 0; k < 4; k++) {
        g_bias = b * 8e-6;
        const result_t r = fly(k * NTSC / 4, 18e-6, 18e-6, pal ? PAL : NTSC, 0, 900);
        CHECK(r.sets == 1 && fabs(r.mean - PACE_AHEAD) < 25, "%s, rate off by %d ppm, phase %d: set %d times, %.0f ahead", pal ? "PAL" : "NTSC", b * 8, k, r.sets, r.mean);
    }
    g_bias = 0;
    if (fixed) {    /* what its clock cannot reach is left alone; the quad switched off and on is followed as elsewhere */
        static const double other[] = { 20000 * 312 / 312.5, 1001e6 / 60000 * 262 / 262.5, 1001e6 / 60000 * 263 / 262.5 };
        for (int i = 0; i < 3; i++) { const result_t r = fly(5000, 18e-6, 18e-6, other[i], 0, 60); CHECK(!r.sets, "a field of %.0f us: set %d times", other[i], r.sets); }
        for (int k = 0; k < 40; k++) {
            g_away = k * NTSC / 40;
            const result_t r = fly(4000, 18e-6, 18e-6, NTSC, 0, 240);
            /* the mean has the way back to the aim in it */
            CHECK(r.sets <= 2 && !r.off && fabs(r.mean - PACE_AHEAD) < 250 && r.end < 3300, "back %.0f later: set %d times, %.0f ahead", g_away, r.sets, r.mean);
        }
        g_away = -1;
        for (int k = 0; k < 24 && stds == 2; k++) {     /* another camera, of the other standard: the panel changes its mode */
            const double field = k & 1 ? PAL : NTSC;
            const result_t r = fly(k * field / 24, 18e-6, 18e-6, field, 0, 240);
            CHECK(r.sets <= 2 && !r.off && g_last.m == (k & 1) && fabs(r.mean - PACE_AHEAD) < 60, "to %s, phase %d: set %d times, mode %d, %.0f ahead", k & 1 ? "PAL" : "NTSC", k, r.sets, g_last.m, r.mean);
            g_goes_on = 1;
        }
        g_goes_on = 0;
    }
    {   /* far from the aim with the clock at the end of its range, nothing is learnt; and no start asks for more than the range */
        pace_t p;
        pace_init(&p, 18e-6);
        p.lock = 1; p.field = NTSC;
        pace_timing(&p, &p.h1, &p.v1);
        pace_set(&p);
        for (int i = 0; i < 200; i++) { p.ahead = PACE_AHEAD + 5000; p.middle = p.ahead + p.gap; pace_follow(&p); }
        CHECK(p.trim == PACE_TRIM && fabs(p.learnt) < 1, "at the end of the range: %.1f ppm, %.1f learnt", p.trim, p.learnt);
        for (int s = -1; s <= 1; s += 2) {      /* too much was learnt: that is undone also while the clock is at its end */
            const double much = s * (PACE_TRIM + 30) - (fixed ? pace_fit(&p) : 0);       /* DJI's own timing does not fit by itself */
            p.learnt = much;
            for (int i = 0; i < 10; i++) { p.ahead = PACE_AHEAD - s * 50; p.middle = p.ahead + p.gap; pace_follow(&p); }
            CHECK(fabs(p.trim) == PACE_TRIM && fabs(p.learnt) < fabs(much) - 0.3, "%.1f ppm stay learnt", p.learnt);
        }
        p.sets = PACE_SETS;                     /* given up: nothing follows the camera, the clock goes back */
        p.vsync = 1e6; p.looks = 0; p.n = 0; p.due = 0;
        for (int i = 0; i < PACE_FIELDS * PACE_LOOKS; i++) { p.now = -PACE_AHEAD; pace_end(&p); }
        for (int i = 0; i < 100; i++) p.clock = pace_clock(&p);
        CHECK(p.off && p.trim == 0 && p.clock == 0, "given up: off %d, the clock wanted at %.1f ppm, at %.1f", p.off, p.trim, p.clock);
        p.learnt = PACE_TRIM - 5;
        p.field = NTSC * (1 - 15e-6);           /* the timing set is now 15 ppm too long */
        pace_set(&p);
        CHECK(fabs(p.trim) <= PACE_TRIM, "a start asks for %.1f ppm", p.trim);
    }
    g_lock = g_real = g_cold = 0;
    /* one late wake-up is not a new rhythm, after a long silence it starts anew */
    pace_t p;
    pace_init(&p, 0);
    pace_vsync(&p, 1e6);
    pace_vsync(&p, 1e6 + pace_period(&p) + 300);
    CHECK(fabs(p.vsync - 1e6 - pace_period(&p)) < 20, "%.0f", p.vsync - 1e6 - pace_period(&p));
    pace_vsync(&p, 9e6);
    CHECK(p.vsync == 9e6, "%.0f", p.vsync);
    /* windows centred on the 1080-row panel: 1024x768 (Small) and 1280x960 (Native 2x) */
    for (int rows = 768; rows <= 960; rows += 192) {
        g_win_y0 = (PACE_ROWS - rows) / 2; g_win_rows = rows;
        g_lock = g_real = g_cold = 0;
        if (!fixed) for (int pal = 0; pal < 2; pal++) for (int k = 0; k < 12; k++) {
            const double field = pal ? PAL : NTSC;
            const result_t r = fly(k * field / 12, 18e-6, 18e-6, field, 500, 300);
            CHECK(r.sets <= 1 + few && !r.late && r.high < (few ? 9000 : 5000), "%d rows, %s phase %d: set %d times, %d late, %.0f..%.0f", g_win_rows, pal ? "PAL" : "NTSC", k, r.sets, r.late, r.low, r.high);
        }
        /* the same window with a clock that follows: the panel runs down its rows faster than they come in, so the lowest decide */
        g_lock = g_real = g_cold = 1;
        for (int pal = 0; pal < stds; pal++) for (int k = 0; k < 6; k++) for (int d = -2; d <= 2; d++) {
            const double field = (pal ? PAL : NTSC) * (1 + d * 35e-6);
            const result_t r = fly(k * field / 6, d * 20e-6, k & 1 ? d * 20e-6 : 0, field, 0, 600);
            CHECK(r.sets == 1 && !r.off && fabs(r.mean - PACE_AHEAD) < 60 && r.held_late * 250 < r.held && r.trim[0] > -PACE_TRIM + 15 && r.trim[1] < PACE_TRIM - 15,
                  "%d rows, %s, clock follows, phase %d, %d: set %d times, %.0f ahead, %d of %d late, clock %.1f..%.1f ppm", g_win_rows, pal ? "PAL" : "NTSC", k, d, r.sets, r.mean, r.held_late, r.held, r.trim[0], r.trim[1]);
            if (!k && !d) printf("%d rows, %s, clock follows: %.0f us ahead (%.0f..%.0f), %d of %d fields late, clock %.1f..%.1f ppm, panel %d x %d\n", g_win_rows, pal ? "PAL" : "NTSC", r.mean, r.ahead[0], r.ahead[1], r.held_late, r.held, r.trim[0], r.trim[1], g_last.h, g_last.v);
        }
    }
    for (int pal = 0; pal < stds; pal++) {
        double low = 1e9, most = 0, sum = 0;
        int late = 0, sets = 0, slow = 0;
        for (int run = 0; run < 300; run++) { const double t = settle(run, pal ? PAL : NTSC, &low, &late, &sets); sum += t; slow += t > 5; if (t > most) most = t; }
        const int fields = (int)(300 * 40e6 / (pal ? PAL : NTSC));
        CHECK(sum / 300 < 3 && slow < 6 && most < 8 && low > 250 && sets == 300 && late * 250 < fields,
              "%s, to the aim: %.1f s, %.1f at most, %d over 5, down to %.0f us, set %d times, %d of %d late", pal ? "PAL" : "NTSC", sum / 300, most, slow, low, sets, late, fields);
        printf("%s, small pieces: at the aim after %.1f s, %.1f at most, never under %.0f us, %d of %d fields late\n", pal ? "PAL" : "NTSC", sum / 300, most, low, late, fields);
    }
    for (int small = 0; small < 2; small++) {   /* some fields late for a while: no reason to set the panel again */
        pace_t p;
        pace_init(&p, 18e-6);
        p.lock = 1; pace_aim(&p, small); p.field = NTSC;
        pace_timing(&p, &p.h1, &p.v1);
        pace_set(&p);
        p.vsync = 1e6;
        for (int i = 0; i < 1800; i++) { p.now = small_scatter() * -1 + (i % 5 ? 85 : -415); pace_end(&p); p.clock = pace_clock(&p); }
        CHECK(p.set && p.sets == 1 && !p.off && !p.bad, "aim %.0f, a fifth of the fields 0.5 ms late: set %d times, off %d", p.aim, p.sets, p.off);
    }
    for (int small = 0; small < 2; small++) {   /* no clock to make up for it: rows that stay 0.1 ms late are a reason */
        pace_t p;
        pace_init(&p, 18e-6);
        pace_aim(&p, small); p.field = NTSC;
        pace_timing(&p, &p.h1, &p.v1);
        pace_set(&p);
        p.vsync = 1e6;
        for (int i = 0; i < PACE_FIELDS * PACE_LOOKS; i++) { p.now = -100 - p.aim; pace_end(&p); }
        CHECK(!p.set, "no clock, small %d: rows 0.1 ms late are left so, %d looks out of bounds", small, p.bad);
    }
    for (int again = 0; again < 2; again++) {   /* the camera goes from PAL to NTSC while the panel is being set for PAL */
        pace_t p;
        pace_init(&p, 18e-6);
        p.lock = 1; pace_aim(&p, 1); p.field = PAL; p.sets = again;
        pace_begin(&p);
        const int m = p.m1, h = p.h1, v = p.v1;
        p.due = 1;
        pace_new(&p); p.set = 0;
        pace_begin(&p);                         /* a field before the new rate is known */
        pace_ran(&p, m, h, v, 1, 0);
        CHECK(h && p.m == m && p.h == h && p.v == v && !p.set && !p.sets && p.trim == p.clock, "switched while it was set: mode %d, %d x %d, set %d, %d times", p.m, p.h, p.v, p.set, p.sets);
        p.field = NTSC;
        pace_begin(&p);
        CHECK(!p.m1 && p.h1, "and then NTSC: mode %d, %d x %d", p.m1, p.h1, p.v1);
    }
    g_lock = g_real = g_cold = 0;
    g_win_y0 = 0; g_win_rows = PACE_ROWS;
    if (g_fails) printf("%d failed\n", g_fails); else printf("ok\n");
    return g_fails != 0;
}
