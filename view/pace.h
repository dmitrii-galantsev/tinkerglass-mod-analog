// SPDX-License-Identifier: AGPL-3.0-or-later
/* Chasing the beam. The panel can be made to refresh as often as the camera sends a field (NTSC 59.94, PAL 50 times a
 * second), and then both take about the same time from the first row to the last. So the rows are written into the picture that is on the panel, as they come in, and
 * the panel's refresh is kept just behind them: a row is shown about a ms after it is ready, not after its
 * field is complete and the next refresh begins.
 *
 * That needs the panel to run exactly as fast as the camera. Its timing can be changed, but every change stops it for
 * some 10 ms, which can be seen. So it is set once, when the picture begins, to the camera's rate within a few
 * millionths: the pixels of a refresh are a product, and there are many pairs of factors to choose from.
 *
 * The camera's rate is measured in the radio's samples. The radio's clock and the panel's are not the same: `skew`, from
 * when the samples arrive (skew_t), with or without a picture. The panel's clock is the one we take the time from
 * (measured: to a millionth).
 *
 * A camera gets slower while it warms up: 12 ppm in its first minute, measured, which would use up the margin in
 * three. So it is watched for some seconds first, and the panel set for where it is going (pace_rate).
 *
 * No pair of factors fits better than some 3 ppm, 0.2 ms a minute. Where the panel's clock itself can be moved (trim.c,
 * `lock`), it follows the camera instead: the margin is held at the aim, and the panel is not set again. All times in us. */
#ifndef ANALOG_PACE_H
#define ANALOG_PACE_H
#include <math.h>
#include <string.h>
#include "../gen/tg_analog_contract.h"

#define PACE_PIXELS  (TG_PANEL_KHZ / 1e3 * (1 + TG_CLOCK_BASE_PPM * 1e-6))     /* a us, while the panel follows */
#define PACE_ROWS    1080
#define PACE_BLANK   TG_PANEL_BLANK                 /* rows from the vertical sync to the first one shown; seen on the panel: right to 0.1 ms */
#define PACE_H       TG_PANEL_H               /* with blanking: 59.94 Hz */
#define PACE_V       TG_PANEL_V
#define PACE_V_MIN   TG_PANEL_V_MIN     /* what is tried */
#define PACE_V_MAX   TG_PANEL_V_MAX
#define PACE_H_MIN   TG_PANEL_H_MIN

#define PACE_AHEAD   750.0              /* aim: the latest rows are written this long before they are shown. Measured: a field's latest
                                         * rows come 0.5 ms later than the aim is counted from in 0.4 % of the fields, 0.75 ms in 0.06 %
                                         * (2026-12-18, v0.5.0). Since then the rows come sooner, but the radio's few late frames
                                         * do not: 0.1 % in flight, 0.2 to 0.3 % on the bench. With a clock that follows, that is
                                         * how many have rows shown a refresh late. A median row waits about 0.8 ms longer than the latest. Seen blind at 0.75: nothing */
#define PACE_AHEAD_SMALL 400.0          /* with the radio's small pieces (IQP_F_CP_OFFLOAD), whose late ones are fewer: 0.08 % of the fields, by
                                         * 0.11 ms at most; none at 750, 0.36 % at 300 (bench, strong signal, 2026-12-19) */
#define PACE_LATE    600.0              /* closer by this than the aim, or further than that: set it again */
#define PACE_FAR     6000.0
#define PACE_NEAR    2500.0             /* instead of that when a new picture begins: then a blink costs least */
#define PACE_MOVED   1000.0             /* it is a new one if it is this much elsewhere than the last was */
#define PACE_FIRST   10                 /* looks, 5 s */
#define PACE_SLOWER  2e-6               /* the panel rather a little slow: the rows then get earlier, not late */
#define PACE_FIELDS  30                 /* looked at together, a "look" */
#define PACE_LOOKS   3                  /* in a row, before it is set again */
#define PACE_SETS    3                  /* then no more: whole fields are slower, but a panel that blinks is worse */
#define PACE_LONG    600                /* looks, 5 min: what comes after that is a new matter */
#define PACE_EARLY   400.0              /* a start that missed by more is done again at once: SCREEN_START */
#define PACE_LATER   900.0              /* pace_again */
#define PACE_LATEST  2500.0
#define PACE_SKEW_MAX 200e-6            /* no two crystals differ by more */
#define PACE_SKEW    18e-6              /* of the one pair of goggles measured: a start for others */
#define PACE_TRIM    ((double)TG_CLOCK_MOST_PPM)        /* ppm: how far the clock may be moved to follow */
#define PACE_FIT     20.0               /* ppm: a timing may be this far from the camera, the clock does the rest. Within that there
                                         * is always one whose rows take the camera's time to 0.1 ms over the picture */
#define PACE_PULL    0.3                /* ppm for a us off the aim: back in 3.3 s. Only within PACE_SOFT */
#define PACE_LEARN   0.0025             /* the same a second, kept: what the camera's rate and the skew were measured wrong by */
#define PACE_CLOSE   100.0              /* us from the aim: no more than that is learnt from */
#define PACE_STEP    10.0               /* ppm a refresh: the clock is not moved faster (100 at once were seen to do no harm, 2026-12-14) */
#define PACE_SOFT    120.0              /* us from the aim: within, PACE_PULL; beyond, PACE_HASTE more for every us */
#define PACE_HASTE   2.0
#define PACE_FEW     12                 /* fields of the look before the panel is set, where the clock makes up for what it is off by */
#define PACE_GAP     60.0               /* looks, 30 s */
#define PACE_GAP0    280.0              /* us, measured: a start */
#define PACE_GAP0_SMALL 90.0

/* What the panel runs with: [1] is DJI's 50 Hz mode where its timing is not ours to set (TG_PANEL_FIXED), else the same again */
typedef struct { double pixels; int h, v, blank; } pace_mode_t;
#define PACE_PAL_MODE (TG_PANEL_FIXED && TG_PANEL_PAL_MODE)
static const pace_mode_t PACE_MODE[2] = {
    { PACE_PIXELS, PACE_H, PACE_V, PACE_BLANK },
    { PACE_PAL_MODE ? TG_PANEL_PAL_KHZ / 1e3 * (1 + TG_CLOCK_PAL_BASE_PPM * 1e-6) : PACE_PIXELS, PACE_PAL_MODE ? TG_PANEL_PAL_H : PACE_H,
      PACE_PAL_MODE ? TG_PANEL_PAL_V : PACE_V, PACE_PAL_MODE ? TG_PANEL_PAL_BLANK : PACE_BLANK },
};

typedef struct {
    int m, m1;                          /* PACE_MODE: as it runs; as it will be set */
    int h, v;                           /* the panel's timing */
    int rows, y0;                       /* the picture's rows, and where on the panel the first one lies */
    double vsync;                       /* a recent one; 0: none yet */
    double field;                       /* samples in one of the camera's fields, in us of the radio's clock; 0: not known */
    double aim;                         /* PACE_AHEAD, or PACE_AHEAD_SMALL */
    double warm;                        /* how much longer they will get, as a part of it */
    double skew;                        /* the panel's clock against the radio's */
    double least[PACE_FIELDS]; int n;   /* per field, see pace_rows */
    double now;                         /* of the field being written */
    double ahead;                       /* at the last look */
    double before;                      /* the same of the picture before this one */
    int h1, v1; double at;              /* before it is set: the timing it will get, and when a vertical sync is wanted */
    int set, bad, due;                  /* it was set; looks out of bounds; to be set (again) */
    int sets, off;                      /* how often; given up */
    int looks;                          /* good ones since it was set */
    int lock;                           /* the panel's clock can be moved */
    double trim, learnt;                /* ppm faster: wanted; the part that was learnt */
    double middle, gap;                 /* at the last look, as `ahead`, of the middle field; how far that is above `ahead`, over many looks */
    double clock;                       /* ppm faster: as it runs now */
    double half;                        /* as `moved`, of the second half of the look that goes on */
    double off_by, moved;               /* at the last look: how far from the aim; by how much the clock has changed that since, us */
} pace_t;

static inline int pace_pal(const pace_t *p) { return p->field > 18000; }
/* A row takes this long to come in */
static inline double pace_in(const pace_t *p) { return (pace_pal(p) ? 288 * 64.0 : 240 * 63.5556) / p->rows; }
static inline double pace_row(const pace_t *p) { return p->h / PACE_MODE[p->m].pixels; }
static inline double pace_period(const pace_t *p) { return (double)p->h * p->v / PACE_MODE[p->m].pixels / (1 + p->clock * 1e-6); }

/* small: the rows come with the radio's small pieces. Only for a clock that follows (set `lock` first): without one the rows drift
 * ahead anyway, and with so near an aim PACE_LATE would let them stay late */
static inline void pace_aim(pace_t *p, int small) { small = small && p->lock; p->aim = small ? PACE_AHEAD_SMALL : PACE_AHEAD; p->gap = small ? PACE_GAP0_SMALL : PACE_GAP0; }
static inline void pace_init(pace_t *p, double skew) { memset(p, 0, sizeof *p); p->h = PACE_H; p->v = PACE_V; p->rows = PACE_ROWS; p->skew = skew; pace_aim(p, 0); }
static inline void pace_window(pace_t *p, int y0, int rows) { p->y0 = y0; p->rows = rows; }

/* The panel's vertical sync was seen: single wake-ups come late, the rhythm does not change */
static inline void pace_vsync(pace_t *p, double t) {
    if (p->vsync > 0) {
        const double T = pace_period(p), k = floor((t - p->vsync) / T + 0.5), e = t - p->vsync - k * T;
        if (k >= 0 && k < 100 && fabs(e) < 400) { p->vsync += k * T + e * (e < 0 ? 0.3 : 0.03); return; }
    }
    p->vsync = t;
}

/* Rows from row0 on are written at t: how long until the panel shows them, 0 to a period */
static inline double pace_wait(const pace_t *p, int row0, double t) {
    const double T = pace_period(p), w = fmod(p->vsync + (PACE_MODE[p->m].blank + p->y0 + row0) * pace_row(p) - t, T);
    return w < 0 ? w + T : w;
}

/* The same around the aim, so that "just missed" is a little too late and not nearly a period too early */
static inline double pace_off(const pace_t *p, double wait) {
    const double T = pace_period(p), x = wait - p->aim;
    return x > T * 0.6 ? x - T : x;
}

/* A refresh a little longer than a field. What is too long adds up (over half of five minutes), and so does a panel that
 * runs down its rows faster than they come in. */
static inline void pace_timing(const pace_t *p, int *h, int *v) {
    const double want = p->field * PACE_PIXELS * (1 + p->skew) * (p->lock ? 1 : 1 + p->warm + PACE_SLOWER);
    double best = 1e18;
    *h = PACE_H; *v = PACE_V;
    if (TG_PANEL_FIXED) { *h = PACE_MODE[p->m1].h; *v = PACE_MODE[p->m1].v; return; }
    for (int i = PACE_V_MIN; i <= PACE_V_MAX; i++) {
        /* with a clock that follows, the rows' time counts: what the panel's differs by, the lower rows wait longer */
        for (double k = p->lock ? floor(want / i) : ceil(want / i), n = 0; n < (p->lock ? 2 : 1); n++, k++) {
            if (k < PACE_H_MIN) continue;
            const double ppm = (k * i / want - 1) * 1e6, rows = fabs(k / PACE_PIXELS - pace_in(p)) * p->rows;
            const double cost = p->lock ? (fabs(ppm) > PACE_FIT ? 1e9 + fabs(ppm) : rows + fabs(ppm)) : ppm * 150 + rows / 2;
            if (cost < best) { best = cost; *h = (int)k; *v = i; }
        }
    }
}

/* How much faster the clock must run for the panel, as it is set, to take as long as the camera's field */
static inline double pace_fit(const pace_t *p) {
    return p->field > 0 ? ((double)p->h * p->v / PACE_MODE[p->m].pixels / (p->field * (1 + p->skew)) - 1) * 1e6 : 0;
}
/* A panel whose timing cannot be set: can the clock bring the mode it would get to the camera's rate? */
static inline int pace_reach(const pace_t *p) {
    return !TG_PANEL_FIXED || fabs((double)PACE_MODE[p->m1].h * PACE_MODE[p->m1].v / PACE_MODE[p->m1].pixels / (p->field * (1 + p->skew)) - 1) * 1e6 <= PACE_TRIM;
}
static inline double pace_bound(double ppm) { return ppm > PACE_TRIM ? PACE_TRIM : ppm < -PACE_TRIM ? -PACE_TRIM : ppm; }
/* ppm for e us off the aim: gently near it, where a look's scatter is most of what is seen; in haste from further away */
static inline double pace_pull(double e) {
    const double far = fabs(e) - PACE_SOFT, v = far > 0 ? PACE_PULL * PACE_SOFT + PACE_HASTE * far : PACE_PULL * fabs(e);
    return e < 0 ? -v : v;
}
/* A look is done: the clock a little faster while the rows are further ahead than the aim. The third lowest of 30 fields
 * scatters by 0.3 ms from look to look (measured), the middle one by a third of that: it is the middle one that is
 * followed, less what it is above the other in the long run. */
static inline void pace_follow(pace_t *p) {
    if (!p->lock || !p->set || p->field <= 0) return;
    p->gap += (p->middle - p->ahead - p->gap) / PACE_GAP;
    const double e = p->middle - p->gap - p->aim, fit = pace_fit(p);
    /* far from the aim it is on its way there: what would be learnt then holds it on the other side for a minute (seen) */
    const double near = e > PACE_CLOSE ? PACE_CLOSE : e < -PACE_CLOSE ? -PACE_CLOSE : e;
    const double learnt = p->learnt + PACE_LEARN * near * PACE_FIELDS * p->field * 1e-6, trim = fit + learnt + pace_pull(e);
    /* at the end of its range there is nothing to learn, only to unlearn */
    if (fabs(trim) < PACE_TRIM || (trim > 0 ? near < 0 : near > 0)) p->learnt = learnt;
    p->trim = pace_bound(trim);
    /* the middle of the look's fields is half of them ago: what the clock has done since is not in it */
    p->off_by = e; p->moved = p->half; p->half = 0;
}
/* Every refresh: where the clock is to be put now */
static inline double pace_clock(pace_t *p) {
    if (p->lock && p->set && !p->off && p->field > 0) {
        /* Looks come twice a second, and say what was. Where the margin is now is known from what the clock did: so the haste
         * ends when the aim is reached, not a look later on its other side. */
        const double fit = pace_fit(p), by = (p->clock - fit - p->learnt) * 1e-6 * pace_period(p);
        p->moved += by;
        if (p->n >= PACE_FIELDS / 2) p->half += by; else p->half = 0;
        if (fabs(p->off_by) > PACE_SOFT) p->trim = pace_bound(fit + p->learnt + pace_pull(p->off_by - p->moved));
    }
    const double d = p->trim - p->clock;
    return p->clock + (d > PACE_STEP ? PACE_STEP : d < -PACE_STEP ? -PACE_STEP : d);
}

/* A field begins; its rows from row0 on are written at t. Before the panel is set, what counts is the vertical sync they
 * need, whatever the panel does now; after that, how far they are ahead of it. */
static inline void pace_begin(pace_t *p) {
    p->now = 1e18;
    if (p->set || p->n || p->due) return;       /* the moments of one look, and `at`, belong to one timing */
    p->m1 = PACE_PAL_MODE && pace_pal(p);
    if (p->field > 0 && pace_reach(p)) pace_timing(p, &p->h1, &p->v1); else p->h1 = 0;
}
static inline double pace_rows(pace_t *p, int row0, double t) {
    const double w = pace_wait(p, row0, t);
    const double x = p->set ? pace_off(p, w) : (PACE_MODE[p->m1].blank + p->y0 + row0) * (p->h1 / PACE_MODE[p->m1].pixels) - t;
    if (x < p->now) p->now = x;
    return w;
}

/* There was no picture for a while: what comes may be another camera, or the same one switched off and on */
static inline void pace_new(pace_t *p) { p->field = p->warm = p->learnt = 0; p->sets = p->off = p->n = p->due = p->bad = p->looks = 0; p->before = p->ahead; }

/* A field with a clear picture is done */
static inline void pace_end(pace_t *p) {
    if (p->now > 1e17 || p->field <= 0 || p->due || p->off || (p->set ? p->vsync <= 0 : !p->h1)) return;
    p->least[p->n++] = p->now;
    const int fields = p->lock && !p->set ? PACE_FEW : PACE_FIELDS;
    if (p->n < fields) return;
    p->n = 0;
    const double T = p->field * (1 + p->skew), last = p->least[fields - 1];
    for (int i = 0; i < fields; i++) {
        /* moments, before it is set: all as if in the last field */
        const double x = p->set ? p->least[i] : p->least[i] - floor((p->least[i] - last) / T + 0.5) * T;
        int k = i;
        for (; k > 0 && p->least[k - 1] > x; k--) p->least[k] = p->least[k - 1];
        p->least[k] = x;
    }
    /* the third lowest: a single field held up by the goggles' other work is no reason */
    if (!p->set) { p->at = p->aim - p->least[2]; p->due = 1; return; }
    p->ahead = p->least[2] + p->aim;
    p->middle = p->least[PACE_FIELDS / 2] + p->aim;
    pace_follow(p);
    /* a camera that was switched off and on begins its fields at another moment; after a fade it does not */
    const int moved = !p->sets && p->looks < PACE_FIRST && fabs(p->ahead - p->before) > PACE_MOVED;
    p->bad = p->ahead < p->aim - PACE_LATE || p->ahead > (moved ? PACE_NEAR : PACE_FAR) ? p->bad + 1 : 0;
    if (!p->bad) { p->looks++; return; }
    if (p->bad < PACE_LOOKS) return;
    if (p->looks > PACE_LONG) p->sets = 0;
    if (p->sets < PACE_SETS) p->set = 0;         /* as at the beginning: it is due at the next look */
    else { p->off = 1; p->trim = 0; }           /* nothing follows the camera any more: the clock goes back */
}

/* The panel was started, `missed` us later than wanted: nobody has to wait for a look to see that */
static inline void pace_started(pace_t *p, double missed) {
    if (!p->lock || !p->set || p->field <= 0 || missed < 0) return;
    p->off_by = missed; p->moved = p->half = 0;
    p->trim = pace_bound(pace_fit(p) + p->learnt + pace_pull(missed));
}

/* The panel runs with h1 and v1 */
static inline void pace_set(pace_t *p) {
    p->h = p->h1; p->v = p->v1; p->m = p->m1;
    p->vsync = 0;
    if (p->lock) p->trim = pace_bound(pace_fit(p) + p->learnt);
    p->set = 1; p->sets++;
    p->off_by = p->moved = p->half = 0;
    p->due = p->bad = p->n = p->looks = 0;
}

/* The panel was set to m, h and v as they were when that began. A camera switched meanwhile (pace_new) needs another timing: it
 * is as before the first one, with what the panel really runs with. */
static inline void pace_ran(pace_t *p, int m, int h, int v, int ok, double missed) {
    const int old = !p->due;
    p->m1 = m; p->h1 = h; p->v1 = v;
    pace_set(p);
    if (old) { p->set = p->sets = 0; p->trim = p->clock; }
    else if (ok) pace_started(p, missed);
}

/* After `tries` starts, the last one `missed` us late: once more? Too early would tear the picture. Too late only costs
 * that time, and every start can be seen: that is worth a second one, not a third. A clock that follows makes up for
 * what is late by itself. */
static inline int pace_again(double missed, int tries, int lock) {
    return missed < -PACE_EARLY || (missed > PACE_LATER && ((tries < 2 && !lock) || missed > PACE_LATEST));
}

/* Two moments in a period of T that are the same but for 0.3 ms */
static inline int pace_same(double a, double b, double T) { const double e = fmod(a - b, T); return fabs(e) < 300 || T - fabs(e) < 300; }

/* The panel runs again: how much later than wanted, from some vertical syncs seen at t (sorted in place, the middle counts) */
static inline double pace_missed(double at, double T, double *t, int n) {
    for (int i = 0; i < n; i++) {
        const double e = fmod(t[i] - at, T), x = e < -T / 2 ? e + T : e > T / 2 ? e - T : e;
        int k = i;
        for (; k > 0 && t[k - 1] > x; k--) t[k] = t[k - 1];
        t[k] = x;
    }
    return t[n / 2];
}

/* ---- the camera's rate ----
 * From the length of two fields (there is half a line between them), in samples: the middle of many, because of noise.
 * A camera that warms up approaches its end like a thing that takes up heat: what is left is the slope times PACE_TAU. */
#define RATE_PAIRS   180                /* fields, 3 s */
#define RATE_QUICK   30                 /* 0.5 s: good to a few ppm, enough where the clock does the rest */
#define PACE_TAU     26.0               /* s, measured with one camera */
#define PACE_WARM    25e-6              /* at most */
typedef struct { double pair[RATE_PAIRS]; unsigned n; } rate_t;

static inline void rate_pair(rate_t *r, double samples) { r->pair[r->n++ % RATE_PAIRS] = samples; }
/* 0: too early. One field in samples; warm: how much longer, as a part of it, it will get */
static inline int rate_soon(const rate_t *r, double *field) {
    double s[RATE_PAIRS];
    const int have = r->n < RATE_PAIRS ? (int)r->n : RATE_PAIRS;
    if (have < RATE_QUICK) return 0;
    for (int i = 0; i < have; i++) {
        int k = i;
        for (; k > 0 && s[k - 1] > r->pair[i]; k--) s[k] = s[k - 1];
        s[k] = r->pair[i];
    }
    double sum = 0;
    for (int i = have / 4; i < have * 3 / 4; i++) sum += s[i];
    *field = sum / (have * 3 / 4 - have / 4) / 2;
    return 1;
}
static inline int rate_now(const rate_t *r, double *field, double *warm) {
    double s[RATE_PAIRS], sum = 0, x = 0, y = 0, xx = 0, xy = 0, n = 0;
    if (r->n < RATE_PAIRS) return 0;
    for (int i = 0; i < RATE_PAIRS; i++) {
        int k = i;
        for (; k > 0 && s[k - 1] > r->pair[i]; k--) s[k] = s[k - 1];
        s[k] = r->pair[i];
    }
    for (int i = RATE_PAIRS / 4; i < RATE_PAIRS * 3 / 4; i++) sum += s[i];
    const double mid = sum / (RATE_PAIRS / 2);
    for (int i = 0; i < RATE_PAIRS; i++) {
        const double d = r->pair[(r->n + (unsigned)i) % RATE_PAIRS] - mid;
        if (fabs(d) > 6) continue;      /* 12 ppm: not the camera */
        n++; x += i; y += d; xx += (double)i * i; xy += i * d;
    }
    const double slope = n > RATE_PAIRS / 2 ? (n * xy - x * y) / (n * xx - x * x) : 0;       /* per field */
    const double w = slope * (mid > 560000 ? 50 : 59.94) * PACE_TAU / mid;
    *field = mid / 2;
    *warm = w < 0 ? 0 : w > PACE_WARM ? PACE_WARM : w;
    return 1;
}

/* ---- the skew ----
 * A frame of samples arrives some time after its last sample, 0.1 ms at best and up to 1 ms more. So of every second the
 * earliest counts, and a line is laid through them; a gap in the samples begins a new one with the same slope.
 * What was known before has a weight, in s^2: (30 us, the scatter of those seconds / how far off it may be)^2. */
#define SKEW_KNOWN   1000.0             /* 1 ppm */
#define SKEW_GUESS   2.0                /* 20 ppm */
typedef struct {
    double before, weight;
    double sxx, sxy;                    /* of the lines that are done */
    double n, x, y, xx, xy;             /* the one that goes on */
    double samples, t0, from, best;     /* in us; best: of this second */
    double least;                       /* the same of the last one, or of this if it is less */
} skew_t;

static inline void skew_init(skew_t *k, double before, double weight) { memset(k, 0, sizeof *k); k->before = before; k->weight = weight; }
static inline double skew_now(const skew_t *k) {
    const double sxx = k->sxx + (k->n > 1 ? k->xx - k->x * k->x / k->n : 0), sxy = k->sxy + (k->n > 1 ? k->xy - k->x * k->y / k->n : 0);
    const double s = (k->before * k->weight + sxy * 1e-6) / (k->weight + sxx);
    return fabs(s) < PACE_SKEW_MAX ? s : k->before;
}
static inline void skew_gap(skew_t *k) {
    if (k->n > 1) { k->sxx += k->xx - k->x * k->x / k->n; k->sxy += k->xy - k->x * k->y / k->n; }
    k->n = k->x = k->y = k->xx = k->xy = 0;
    k->samples = k->t0 = 0;
}
/* `us` of samples (by the radio's clock) arrived at t. 1: a second is done */
static inline int skew_frame(skew_t *k, double us, double t) {
    if (k->t0 == 0) { k->t0 = t; k->from = t; k->best = 1e18; k->samples = 0; k->least = 1e18; return 0; }
    k->samples += us;
    const double late = t - k->t0 - k->samples;
    if (late < k->best) k->best = late;
    if (late < k->least) k->least = late;
    if (t - k->from < 1e6) return 0;
    const double x = (k->from - k->t0) / 1e6 + 0.5;
    k->n++; k->x += x; k->y += k->best; k->xx += x * x; k->xy += x * k->best;
    k->from = t; k->least = k->best; k->best = 1e18;
    return 1;
}
/* When the frame that came last would have come at best */
static inline double skew_ideal(const skew_t *k) { return k->t0 + k->samples + (k->least < 1e17 ? k->least : 0); }
#endif
