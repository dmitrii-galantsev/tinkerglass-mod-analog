// SPDX-License-Identifier: AGPL-3.0-or-later
/* audtile.h: the audience child's pure parts, so the host tests run them without a radio: which channels become
 * tiles, the hop order, a decoded field box-scaled to a 320x240 NV12 tile, the tile ring other processes read,
 * the mosaic's layout, the status file and the control lines. */
#ifndef ANALOG_AUDTILE_H
#define ANALOG_AUDTILE_H

#include <math.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../bands.h"

#define AUD_TILES_MAX 8
#define AUD_W         320
#define AUD_H         240
#define AUD_TILE_BYTES (AUD_W * AUD_H * 3 / 2)
#define AUD_MAGIC     0x54474155u           /* "TGAU" */
#define AUD_VERSION   1
#define AUD_CLIENTS_MAX 4
#define AUD_SCAN_GAIN 10                    /* scan.c's SCAN_GAIN: levels and dBm are on its scale */

enum { AUD_NONE = 0, AUD_LIVE = 1, AUD_STALE = 2 };

typedef struct {                            /* 64 bytes */
    uint32_t magic, version;
    uint32_t tiles;                         /* in use, 1..8 */
    uint32_t width, height, slot_size;
    _Atomic uint32_t selected;
    _Atomic uint32_t cycle;
    uint32_t pad[8];
} aud_hdr_t;

typedef struct {                            /* 64 bytes, then the NV12 tile */
    _Atomic uint32_t seq;                   /* odd while written, even when whole; 0: never written */
    uint8_t  band;
    uint8_t  ch;
    uint16_t mhz;
    uint8_t  state;
    uint8_t  standard;                      /* 0 unknown, 1 NTSC, 2 PAL */
    int8_t   dbm;
    uint8_t  pad0;
    uint64_t pts_us;
    uint32_t hop_ms;
    uint32_t pad[9];
} aud_slot_t;

_Static_assert(sizeof(aud_hdr_t) == 64, "aud_hdr_t");
_Static_assert(sizeof(aud_slot_t) == 64, "aud_slot_t");

#define AUD_SLOT_SIZE (sizeof(aud_slot_t) + AUD_TILE_BYTES)
#define AUD_MAP_SIZE  (sizeof(aud_hdr_t) + AUD_TILES_MAX * AUD_SLOT_SIZE)

/* ---- the tile set ---- */

typedef struct { char band; int ch; int mhz; double level; } aud_tile_t;   /* ch 1..8; level: scan's, 0 unknown */
typedef enum { AUD_SRC_LIVE, AUD_SRC_DETECTED, AUD_SRC_RACEBAND, AUD_SRC_FATSHARK, AUD_SRC_BOSCAM_A, AUD_SRC_BOSCAM_B, AUD_SRC_BOSCAM_E } aud_source_t;

/* mod.json's audience_channels labels; anything else is Live */
static inline aud_source_t aud_source_parse(const char *v)
{
    static const struct { const char *name; aud_source_t src; } T[] = {
        { "Detected", AUD_SRC_DETECTED },
        { "Raceband", AUD_SRC_RACEBAND }, { "Fatshark", AUD_SRC_FATSHARK },
        { "Boscam A", AUD_SRC_BOSCAM_A }, { "Boscam B", AUD_SRC_BOSCAM_B }, { "Boscam E", AUD_SRC_BOSCAM_E },
    };
    for (unsigned i = 0; v && i < sizeof T / sizeof *T; i++)
        if (!strcmp(v, T[i].name)) return T[i].src;
    return AUD_SRC_LIVE;
}

static inline int aud_source_band(aud_source_t s)
{
    switch (s) {
    case AUD_SRC_RACEBAND: return analog_band_index('R');
    case AUD_SRC_FATSHARK: return analog_band_index('F');
    case AUD_SRC_BOSCAM_A: return analog_band_index('A');
    case AUD_SRC_BOSCAM_B: return analog_band_index('B');
    case AUD_SRC_BOSCAM_E: return analog_band_index('E');
    default: return -1;
    }
}

typedef struct { int band, ch0, dbm, hit; double level; } aud_hit_t;      /* ch0: 0-based */

/* scan-results.txt: "band ch freq nf level est_dbm hit" (scan.c), ch 1-based; comment lines start with '#' */
static inline int aud_scan_parse(const char *text, aud_hit_t *out, int max)
{
    int n = 0;
    char *buf = strdup(text ? text : "");
    if (!buf) return 0;
    char *save = NULL;
    for (char *line = strtok_r(buf, "\n", &save); line && n < max; line = strtok_r(NULL, "\n", &save)) {
        char *tok[12], *ls = NULL;
        int nt = 0;
        for (char *t = strtok_r(line, " \t\r", &ls); t && nt < 12; t = strtok_r(NULL, " \t\r", &ls)) tok[nt++] = t;
        if (nt < 7 || tok[0][0] == '#' || tok[0][1] != 0) continue;
        const int band = analog_band_index(tok[0][0]), ch0 = atoi(tok[1]) - 1;
        if (band < 0 || ch0 < 0 || ch0 > 7 || !analog_tunable(band, ch0)) continue;
        int dbm = atoi(tok[nt - 2]);
        dbm = dbm < -120 ? -120 : dbm > 0 ? 0 : dbm;
        out[n++] = (aud_hit_t){ band, ch0, dbm, atoi(tok[nt - 1]) != 0, atof(tok[4]) };
    }
    free(buf);
    return n;
}

static inline aud_tile_t aud_tile_of(int band, int ch0, double level)
{
    return (aud_tile_t){ ANALOG_BAND_LETTER[band], ch0 + 1, ANALOG_MHZ[band][ch0], level };
}

static inline int aud_band_tiles(int band, aud_tile_t out[AUD_TILES_MAX])
{
    int n = 0;
    for (int c = 0; band >= 0 && c < 8; c++)
        if (analog_tunable(band, c)) out[n++] = aud_tile_of(band, c, 0);
    return n;
}

/* Detected: the hits of the last search plus the remembered channel, the strongest eight, in frequency order.
 * No hit: Raceband. A band: its tunable channels. rem_band -1: no remembered channel. Returns the tiles (1..8). */
static inline int aud_tiles_build(aud_source_t src, const char *scan_text, int rem_band, int rem_ch0, aud_tile_t out[AUD_TILES_MAX])
{
    if (src != AUD_SRC_DETECTED) return aud_band_tiles(aud_source_band(src), out);
    aud_hit_t all[ANALOG_BANDS * 8], pick[ANALOG_BANDS * 8];
    const int n = aud_scan_parse(scan_text, all, ANALOG_BANDS * 8);
    const int rem = rem_band >= 0 && analog_tunable(rem_band, rem_ch0);
    const int rem_mhz = rem ? ANALOG_MHZ[rem_band][rem_ch0] : 0;
    int np = 0;
    for (int i = 0; i < n; i++) {
        if (!all[i].hit) continue;
        const int mhz = ANALOG_MHZ[all[i].band][all[i].ch0];
        int dup = mhz == rem_mhz;                       /* the remembered one is added below under its own name */
        for (int k = 0; k < np && !dup; k++) dup = ANALOG_MHZ[pick[k].band][pick[k].ch0] == mhz;
        if (!dup) pick[np++] = all[i];
    }
    if (!np) return aud_band_tiles(aud_source_band(AUD_SRC_RACEBAND), out);
    /* strongest first, stable: what is cut is the weakest */
    for (int i = 1; i < np; i++) {
        const aud_hit_t h = pick[i];
        int k = i;
        for (; k > 0 && pick[k - 1].dbm < h.dbm; k--) pick[k] = pick[k - 1];
        pick[k] = h;
    }
    const int room = AUD_TILES_MAX - (rem ? 1 : 0);
    if (np > room) np = room;
    int nt = 0;
    for (int i = 0; i < np; i++) out[nt++] = aud_tile_of(pick[i].band, pick[i].ch0, pick[i].level);
    if (rem) {
        double level = 0;
        for (int i = 0; i < n; i++) if (all[i].band == rem_band && all[i].ch0 == rem_ch0) level = all[i].level;
        out[nt++] = aud_tile_of(rem_band, rem_ch0, level);
    }
    for (int i = 1; i < nt; i++) {                      /* by frequency: the order on screen */
        const aud_tile_t t = out[i];
        int k = i;
        for (; k > 0 && out[k - 1].mhz > t.mhz; k--) out[k] = out[k - 1];
        out[k] = t;
    }
    return nt;
}

/* ---- Live: every channel swept, the ones with a picture on tiles ---- */

#define AUD_CANDS_MAX   (ANALOG_BANDS * 8)
#define AUD_BLANK_MS    3000                /* a tile without a picture this long gives its place up */
#define AUD_FRESH_MS    10000               /* a channel seen live this recently may take a blank tile's place */
#define AUD_SAME_MHZ    3
#define AUD_HOLD_MS     1500                /* after the ring moves, most visits stay on the selected channel this long */
#define AUD_SCAN_OPEN   4                   /* settled: live visits between two sweep visits while a tile is free (1 sweep in 5) */
#define AUD_SCAN_FULL   9                   /* the same once every tile has a channel */
#define AUD_SCAN_WARM   1                   /* the same for AUD_WARM_VISITS visits after the first sweep or a lost pilot */
#define AUD_WARM_VISITS 36                  /* about 6 s of visits */
#define AUD_FIRST_RUN   3                   /* the first sweep: sweep visits between two visits of a tile that is already live */

/* The channels a sweep looks at, in the order the first sweep does: the remembered one, the last search's hits
 * (strongest first), Raceband, then the other common bands (A B E F) in table order. The rare bands only through the
 * first two. One per frequency: a channel within AUD_SAME_MHZ of one already in is the same picture to a 10 MHz
 * capture (scan.c). *rem: the remembered one's index, or -1. */
static inline int aud_cands_build(const char *scan_text, int rem_band, int rem_ch0, aud_tile_t out[AUD_CANDS_MAX], int *rem)
{
    int n = 0;
    *rem = -1;
#define AUD_ADD(b, c, lv) do { \
        int k_ = 0; \
        while (k_ < n && abs(out[k_].mhz - (int)ANALOG_MHZ[b][c]) > AUD_SAME_MHZ) k_++; \
        if (k_ == n && analog_tunable(b, c)) out[n++] = aud_tile_of(b, c, lv); \
    } while (0)
    if (rem_band >= 0 && analog_tunable(rem_band, rem_ch0)) { AUD_ADD(rem_band, rem_ch0, 0); *rem = 0; }
    aud_hit_t hits[AUD_CANDS_MAX];
    int nh = aud_scan_parse(scan_text, hits, AUD_CANDS_MAX), m = 0;
    for (int i = 0; i < nh; i++) if (hits[i].hit) hits[m++] = hits[i];
    for (int i = 1; i < m; i++) {
        const aud_hit_t h = hits[i];
        int k = i;
        for (; k > 0 && hits[k - 1].dbm < h.dbm; k--) hits[k] = hits[k - 1];
        hits[k] = h;
    }
    for (int i = 0; i < m; i++) AUD_ADD(hits[i].band, hits[i].ch0, hits[i].level);
    const int r = analog_band_index('R');
    for (int c = 0; c < 8; c++) AUD_ADD(r, c, 0);
    for (int b = 0; b < ANALOG_COMMON; b++)
        for (int c = 0; c < 8; c++) AUD_ADD(b, c, 0);
#undef AUD_ADD
    return n;
}

/* A visit's worth for ranking: clear fields first, then the signal */
static inline int aud_score(int good, int dbm) { return good > 0 ? 1000 + good * 100 + (dbm + 128) : 0; }

typedef struct {
    int n;                                  /* channels */
    aud_tile_t c[AUD_CANDS_MAX];
    int score[AUD_CANDS_MAX];               /* the last visit's aud_score */
    int64_t live_ms[AUD_CANDS_MAX];         /* the last visit with a picture; -1 never */
    int max;                                /* tiles at most */
    int shown;                              /* tiles in use: slot[0 .. shown - 1] */
    int slot[AUD_TILES_MAX];                /* the channel of each tile */
    int64_t since_ms[AUD_TILES_MAX];        /* when the tile got it */
    int rem;                                /* the remembered channel, -1 */
    int swept, wrapped;                     /* the first sweep is done; the last channel of a sweep was handed out */
    int prio;                               /* the first prio channels are the likely ones: remembered, hits, Raceband */
    int warm;                               /* visits left of hard sweeping after the first sweep or a lost pilot */
    int scan_pos, rest_pos, live_pos, live_run, sweep_run, sweep_n;
} aud_sched_t;

static inline void aud_sched_init(aud_sched_t *s, const aud_tile_t *c, int n, int rem, int max)
{
    memset(s, 0, sizeof *s);
    s->n = n < AUD_CANDS_MAX ? n : AUD_CANDS_MAX;
    memcpy(s->c, c, (size_t)s->n * sizeof *c);
    for (int i = 0; i < s->n; i++) s->live_ms[i] = -1;
    s->max = max < 1 ? 1 : max > AUD_TILES_MAX ? AUD_TILES_MAX : max;
    s->rem = rem;
    s->prio = s->n;
    for (int i = 0; i < s->n; i++) if (s->c[i].band == 'R') s->prio = i + 1;
    s->rest_pos = s->prio;
}

static inline int aud_sched_tile(const aud_sched_t *s, int c)
{
    for (int t = 0; t < s->shown; t++) if (s->slot[t] == c) return t;
    return -1;
}

/* The next sweep channel without a tile: two of three settled sweep visits go to the likely channels (the first prio),
 * so a pilot on one of them is found sooner; the first sweep goes straight through. */
static inline int aud_sched_sweep(aud_sched_t *s)
{
    for (int k = 0; k < s->n; k++) {
        const int rest = s->swept && s->prio < s->n && (s->sweep_n++ % 3 == 2);
        int *pos = rest ? &s->rest_pos : &s->scan_pos;
        const int lo = rest ? s->prio : 0, hi = rest || !s->swept || s->prio >= s->n ? s->n : s->prio;
        if (*pos < lo || *pos >= hi) *pos = lo;
        const int c = (*pos)++;
        if (*pos >= hi) {
            *pos = lo;
            if (!rest && !s->swept) s->wrapped = 1;
        }
        if (aud_sched_tile(s, c) < 0) return c;
    }
    return -1;
}

/* The channel to visit next; *scan 1 when it is a sweep visit (not on a tile). The first sweep takes
 * AUD_FIRST_RUN sweep visits for each visit of a live tile; for AUD_WARM_VISITS after it, or after a pilot was
 * lost, one in AUD_SCAN_WARM + 1 sweeps; settled, one in AUD_SCAN_OPEN + 1 while a tile is free and one in
 * AUD_SCAN_FULL + 1 when none is. */
static inline int aud_sched_next(aud_sched_t *s, int *scan)
{
    int live;
    if (s->shown <= 0) live = 0;
    else if (s->shown >= s->n) live = 1;
    else if (!s->swept) live = s->sweep_run >= AUD_FIRST_RUN;
    else {
        const int every = s->warm > 0 ? AUD_SCAN_WARM : s->shown < s->max ? AUD_SCAN_OPEN : AUD_SCAN_FULL;
        live = s->live_run < every;
    }
    if (s->warm > 0) s->warm--;
    if (live) {
        s->live_run++;
        s->sweep_run = 0;
        *scan = 0;
        if (s->live_pos >= s->shown) s->live_pos = 0;
        return s->slot[s->live_pos++];
    }
    const int c = aud_sched_sweep(s);
    if (c >= 0) {
        s->live_run = 0;
        s->sweep_run++;
        *scan = 1;
        return c;
    }
    *scan = 0;
    return s->slot[0];
}

static inline int aud_sched_blank(const aud_sched_t *s, int t, int64_t now)
{
    const int64_t seen = s->live_ms[s->slot[t]] > s->since_ms[t] ? s->live_ms[s->slot[t]] : s->since_ms[t];
    return now - seen > AUD_BLANK_MS;
}

/* The best channel seen live lately that has no tile, or -1 */
static inline int aud_sched_spare(const aud_sched_t *s, int64_t now)
{
    int best = -1;
    for (int c = 0; c < s->n; c++) {
        if (s->live_ms[c] < 0 || now - s->live_ms[c] > AUD_FRESH_MS || aud_sched_tile(s, c) >= 0) continue;
        if (best < 0 || s->score[c] > s->score[best]) best = c;
    }
    return best;
}

static inline void aud_sched_put(aud_sched_t *s, int t, int c, int64_t now)
{
    s->slot[t] = c;
    s->since_ms[t] = now;
}

/* The tiles after the first sweep: the best live channels, the remembered one first; a channel already on a tile
 * keeps its place among them */
static inline void aud_sched_rank(aud_sched_t *s, int64_t now)
{
    int want[AUD_CANDS_MAX], nw = 0;
    for (int c = 0; c < s->n; c++)
        if (s->live_ms[c] >= 0 && now - s->live_ms[c] <= AUD_FRESH_MS) want[nw++] = c;
    for (int i = 1; i < nw; i++) {
        const int c = want[i];
        int k = i;
        for (; k > 0 && s->score[want[k - 1]] < s->score[c]; k--) want[k] = want[k - 1];
        want[k] = c;
    }
    if (nw > s->max) nw = s->max;
    int slot[AUD_TILES_MAX], ns = 0;
    int64_t since[AUD_TILES_MAX];
    int inw[AUD_CANDS_MAX] = { 0 };
    for (int i = 0; i < nw; i++) inw[want[i]] = 1;
    if (s->rem >= 0 && !inw[s->rem] && s->live_ms[s->rem] >= 0 && now - s->live_ms[s->rem] <= AUD_FRESH_MS && nw > 0) {
        inw[want[nw - 1]] = 0;              /* the remembered one is live: it is shown, in place of the weakest */
        inw[s->rem] = 1;
    }
    if (s->rem >= 0 && inw[s->rem]) { const int t = aud_sched_tile(s, s->rem); slot[ns] = s->rem; since[ns++] = t >= 0 ? s->since_ms[t] : now; }
    for (int t = 0; t < s->shown; t++)
        if (inw[s->slot[t]] && s->slot[t] != s->rem) { slot[ns] = s->slot[t]; since[ns++] = s->since_ms[t]; }
    for (int c = 0; c < s->n && ns < s->max; c++)
        if (inw[c] && c != s->rem && aud_sched_tile(s, c) < 0) { slot[ns] = c; since[ns++] = now; }
    memcpy(s->slot, slot, sizeof slot);
    memcpy(s->since_ms, since, sizeof since);
    s->shown = ns;
}

/* What a visit of channel c found. Returns 1 when the tiles changed (another channel, one more, one less). */
static inline int aud_sched_report(aud_sched_t *s, int c, int64_t now, int good, int dbm)
{
    int changed = 0;
    s->score[c] = aud_score(good, dbm);
    if (good > 0) s->live_ms[c] = now;
    const int t = aud_sched_tile(s, c);
    if (good > 0 && t < 0) {
        if (s->shown < s->max) {
            aud_sched_put(s, s->shown++, c, now);
            changed = 1;
        } else {
            int worst = -1;                 /* the tile blank the longest gives way */
            for (int k = 0; k < s->shown; k++)
                if (aud_sched_blank(s, k, now) && (worst < 0 || s->live_ms[s->slot[k]] < s->live_ms[s->slot[worst]])) worst = k;
            if (worst >= 0) { aud_sched_put(s, worst, c, now); changed = 1; }
        }
    }
    for (int k = 0; k < s->shown; k++) {    /* every blank tile, not just this one: a sweep visit may be what ran out */
        if (!aud_sched_blank(s, k, now)) continue;
        const int r = aud_sched_spare(s, now);
        if (r >= 0) aud_sched_put(s, k, r, now);
        else {
            for (int j = k; j + 1 < s->shown; j++) { s->slot[j] = s->slot[j + 1]; s->since_ms[j] = s->since_ms[j + 1]; }
            s->shown--;
            k--;
        }
        s->warm = AUD_WARM_VISITS;
        changed = 1;
    }
    if (s->wrapped) {
        s->wrapped = 0;
        if (!s->swept) {
            s->swept = 1;
            s->warm = AUD_WARM_VISITS;
            int before[AUD_TILES_MAX], nb = s->shown;
            memcpy(before, s->slot, sizeof before);
            aud_sched_rank(s, now);
            changed |= nb != s->shown || memcmp(before, s->slot, (size_t)nb * sizeof *before) != 0;
        }
    }
    return changed;
}

/* The dwell a tile may take, from the last visit that used all of it. L1C takes a tune on a ~169 ms step and the work
 * after the 35 ms settle has about 135 ms: a visit that passed 250 ms missed the step (hop120: ~300 ms), so the cap
 * falls by 20; one whose radio wait was under 8 ms is at the edge, so it falls by 5; one with 20 ms or more to spare
 * lets it rise by 5, up to max. */
#define AUD_DWELL_MIN   40
#define AUD_SLOW_MS     250
static inline uint32_t aud_dwell_cap(uint32_t cap, uint32_t max, int visit_ms, int radio_wait_ms)
{
    if (visit_ms > AUD_SLOW_MS) return cap > AUD_DWELL_MIN + 20 ? cap - 20 : AUD_DWELL_MIN;
    if (radio_wait_ms < 8) return cap > AUD_DWELL_MIN + 5 ? cap - 5 : AUD_DWELL_MIN;
    if (radio_wait_ms >= 20 && cap < max) return cap + 5 > max ? max : cap + 5;
    return cap;
}

/* A pick leaves the radio tuned to the last channel visited, and the picture child takes it as it is: a pick on the
 * channel the ring just moved to costs no tune. So while the pilot is choosing (`hold_until`), three visits in four
 * go to the selected channel; `n` counts the visits since the ring moved. */
static inline int aud_hold_visit(int64_t now, int64_t hold_until, unsigned *n)
{
    if (now >= hold_until) return 0;
    return (*n)++ % 4 != 3;
}

/* Two files share the name analog.conf: the mod's settings in TG_PATH_CONFIG (audience_channels, audience_dwell,
 * audience_colour; written by the console and `tg config analog`) and the state file in the mod's data directory
 * (mode, band, channel, locked: the remembered channel, as channels.c reads it). */
typedef struct { aud_source_t src; int smooth, colour, rem_band, rem_ch0, tiles, wide; } aud_conf_t;

static inline const char *aud_kv(const char *text, const char *key)
{
    const size_t n = strlen(key);
    for (const char *p = text; p && *p;) {
        const char *eol = strchr(p, '\n');
        if (!strncmp(p, key, n) && p[n] == '=') return p + n + 1;
        p = eol ? eol + 1 : NULL;
    }
    return NULL;
}

static inline void aud_conf_reset(aud_conf_t *c)
{
    *c = (aud_conf_t){ .src = AUD_SRC_LIVE, .smooth = 0, .colour = 1, .rem_band = -1, .rem_ch0 = 0, .tiles = 4, .wide = 1 };
}

/* the settings file: keys not there keep what c holds */
static inline void aud_conf_parse_settings(const char *text, aud_conf_t *c)
{
    char v[32];
    if (!text) return;
    const char *p;
#define AUD_VALUE(key) ((p = aud_kv(text, key)) ? (snprintf(v, sizeof v, "%.*s", (int)strcspn(p, "\r\n"), p), v) : NULL)
    const char *s;
    if ((s = AUD_VALUE("audience_channels"))) c->src = aud_source_parse(s);
    if ((s = AUD_VALUE("audience_dwell"))) c->smooth = !strcmp(s, "Smooth");
    if ((s = AUD_VALUE("audience_tiles"))) {
        const int t = atoi(s);
        c->tiles = t == 1 || t == 2 || t == 8 ? t : 4;
    }
    /* the picture's bandwidth (settings.c): the radio streams it at the audience too, so that a 20 MHz picture leaves
     * the radio fit for the audience without a reload */
    if ((s = AUD_VALUE("bandwidth"))) c->wide = !strncmp(s, "20", 2) ? 1 : !strncmp(s, "10", 2) ? 0 : c->wide;
    if ((s = AUD_VALUE("audience_colour"))) c->colour = s[0] == '1' ? 1 : s[0] == '0' ? 0 : 1;
#undef AUD_VALUE
}

/* the state file: the remembered channel; call aud_conf_reset before */
static inline void aud_conf_parse(const char *text, aud_conf_t *c)
{
    char v[32];
    if (!text) return;
    const char *p;
#define AUD_VALUE(key) ((p = aud_kv(text, key)) ? (snprintf(v, sizeof v, "%.*s", (int)strcspn(p, "\r\n"), p), v) : NULL)
    const char *s;
    const int on = (s = AUD_VALUE("mode")) && atoi(s) ? 1 : (s = AUD_VALUE("locked")) && atoi(s) ? 1 : 0;
    if (on && (s = AUD_VALUE("band")) && s[0]) c->rem_band = analog_band_index(s[0]);
    if (c->rem_band >= 0 && (s = AUD_VALUE("channel"))) c->rem_ch0 = atoi(s);
    if (c->rem_ch0 < 0 || c->rem_ch0 > 7) c->rem_band = -1;
#undef AUD_VALUE
}

/* cur (analog.conf's text, or NULL when there is none) with each key set to its value in place, new keys appended,
 * every other line as it was: what channels.c's conf_write does. The length, or -1 when out is too small. */
static inline int aud_conf_set(const char *cur, const char *const kv[][2], int nkv, char *out, size_t cap)
{
    size_t o = 0;
    int done[8] = { 0 };
    if (nkv > 8) return -1;
    for (const char *p = cur; p && *p;) {
        const char *eol = strchr(p, '\n');
        const size_t len = eol ? (size_t)(eol - p) : strlen(p);
        int set = -1;
        for (int i = 0; i < nkv && set < 0; i++) {
            const size_t kl = strlen(kv[i][0]);
            if (!done[i] && len > kl && !memcmp(p, kv[i][0], kl) && p[kl] == '=') set = i;
        }
        const int k = set >= 0 ? snprintf(out + o, cap - o, "%s=%s\n", kv[set][0], kv[set][1])
                               : snprintf(out + o, cap - o, "%.*s\n", (int)len, p);
        if (k < 0 || (size_t)k >= cap - o) return -1;
        if (set >= 0) done[set] = 1;
        o += (size_t)k;
        p = eol ? eol + 1 : NULL;
    }
    for (int i = 0; i < nkv; i++) {
        if (done[i]) continue;
        const int k = snprintf(out + o, cap - o, "%s=%s\n", kv[i][0], kv[i][1]);
        if (k < 0 || (size_t)k >= cap - o) return -1;
        o += (size_t)k;
    }
    return (int)o;
}

/* ---- hopping ---- */

static inline int aud_next(int slot, int tiles) { return tiles > 0 ? (slot + 1) % tiles : 0; }

/* ms to wait before the next radio_tune: at least min_ms after the last one */
static inline int64_t aud_hop_wait_ms(int64_t last_tune_ms, int64_t now_ms, int min_ms)
{
    const int64_t w = last_tune_ms + min_ms - now_ms;
    return w > 0 ? w : 0;
}

/* No picture after early_samples: the decoder never locked its line flywheel and almost no line sync came on time.
 * Host readings of fm_cvbs_demod on phase bytes: plain noise (5 seeds) and a bare carrier stay unlocked for 30 ms
 * with 0 to 3 on-time syncs; NTSC from clean to 0.3 brightness in heavy noise locks by 5 ms with 39+ on-time syncs
 * by 8 ms. A picture on air is never cut short; an empty channel is back to tuning in 8 ms instead of the dwell. */
static inline int aud_no_signal(uint32_t samples, uint32_t early_samples, int locked, uint32_t hsync_count,
                                uint32_t hsync_on_time)
{
    if (samples < early_samples) return 0;
    return !locked && hsync_on_time <= 3 && hsync_count < 40;
}

/* scan.c's rules: a peak read at `gain` to its SCAN_GAIN scale, the gain that puts a channel's peak at 450, its dBm */
static inline double aud_level_norm(double peak, int gain)
{
    if (peak < 1.0) peak = 1.0;
    return peak * pow(10.0, (AUD_SCAN_GAIN - gain) / 20.0);
}

static inline int aud_gain_for(double level_norm)
{
    if (level_norm < 1.0) level_norm = 1.0;
    int g = AUD_SCAN_GAIN + (int)lrint(20.0 * log10(450.0 / level_norm));
    return g < -40 ? -40 : g > 40 ? 40 : g;
}

static inline int aud_dbm(double level_norm)
{
    if (level_norm < 1.0) level_norm = 1.0;
    int dbm = (int)lrint(20.0 * log10(level_norm / 2047.0)) - AUD_SCAN_GAIN - 30;
    return dbm < -120 ? -120 : dbm > 0 ? 0 : dbm;
}

/* ---- scaling ---- */

/* A box filter: a sw x sh plane (pixels sstep apart, rows sstride) to dw x dh. Each output row averages the source
 * rows it covers, by overlap, in exact integers (rows in units of 1/dh). When sw is a multiple of dw the columns are
 * a plain average of sw / dw pixels; otherwise (the 3-tile mosaic) they are averaged by overlap too, in units of 1/dw,
 * and sw may be smaller than dw (a stretch). That case needs sw <= AUD_W. */
static inline void aud_box(const uint8_t *s, int sstep, int sstride, int sw, int sh,
                           uint8_t *d, int dstep, int dstride, int dw, int dh)
{
    uint32_t acc[AUD_W];
    if (sw % dw) {
        uint32_t col[AUD_W];
        for (int r = 0; r < dh; r++) {
            const int lo = r * sh, hi = (r + 1) * sh;
            memset(col, 0, (size_t)sw * sizeof *col);
            for (int k = lo / dh; k <= (hi - 1) / dh; k++) {
                const int a = k * dh > lo ? k * dh : lo, b = (k + 1) * dh < hi ? (k + 1) * dh : hi;
                const uint32_t w = (uint32_t)(b - a);
                const uint8_t *row = s + (size_t)k * (size_t)sstride;
                for (int j = 0; j < sw; j++) col[j] += (uint32_t)row[(size_t)j * (size_t)sstep] * w;
            }
            const uint32_t div = (uint32_t)sh * (uint32_t)sw;
            for (int x = 0; x < dw; x++) {
                const int xlo = x * sw, xhi = (x + 1) * sw;
                uint32_t sum = 0;
                for (int j = xlo / dw; j <= (xhi - 1) / dw; j++) {
                    const int a = j * dw > xlo ? j * dw : xlo, b = (j + 1) * dw < xhi ? (j + 1) * dw : xhi;
                    sum += col[j] * (uint32_t)(b - a);
                }
                d[(size_t)r * (size_t)dstride + (size_t)x * (size_t)dstep] = (uint8_t)((sum + div / 2) / div);
            }
        }
        return;
    }
    const int hf = sw / dw;
    for (int r = 0; r < dh; r++) {
        const int lo = r * sh, hi = (r + 1) * sh;
        memset(acc, 0, (size_t)dw * sizeof *acc);
        for (int k = lo / dh; k <= (hi - 1) / dh; k++) {
            const int a = k * dh > lo ? k * dh : lo, b = (k + 1) * dh < hi ? (k + 1) * dh : hi;
            const uint32_t w = (uint32_t)(b - a);
            const uint8_t *row = s + (size_t)k * (size_t)sstride;
            for (int x = 0; x < dw; x++) {
                uint32_t sum = 0;
                for (int j = 0; j < hf; j++) sum += row[(size_t)(x * hf + j) * (size_t)sstep];
                acc[x] += sum * w;
            }
        }
        const uint32_t div = (uint32_t)(sh * hf);
        for (int x = 0; x < dw; x++) d[(size_t)r * (size_t)dstride + (size_t)x * (size_t)dstep] = (uint8_t)((acc[x] + div / 2) / div);
    }
}

/* The decoder's 640-wide field of `lines` (240 NTSC, 288 PAL) to a 320x240 NV12 tile: Y rows of 640, Cb and Cr
 * rows of 320 (one per pixel pair, a value per line) */
static inline void aud_scale_nv12(const uint8_t *y, const uint8_t *cb, const uint8_t *cr, int lines, uint8_t *dst)
{
    aud_box(y, 1, 640, 640, lines, dst, 1, AUD_W, AUD_W, AUD_H);
    uint8_t *uv = dst + AUD_W * AUD_H;
    aud_box(cb, 1, 320, 320, lines, uv, 2, AUD_W, AUD_W / 2, AUD_H / 2);
    aud_box(cr, 1, 320, 320, lines, uv + 1, 2, AUD_W, AUD_W / 2, AUD_H / 2);
}

/* ---- blending: each clear field of a channel averaged into its tile, across visits ---- */

#define AUD_BLEND_MAX   6                   /* fields a tile averages at most: about one visit's worth plus the last */
#define AUD_SCENE_DIFF  6                   /* mean |change| of the 16x16 luma block means that starts the tile over */
#define AUD_BLK         16
#define AUD_BLKS        ((AUD_W / AUD_BLK) * (AUD_H / AUD_BLK))

typedef struct {
    uint16_t q[AUD_TILE_BYTES];             /* the tile in 1/256 */
    int n;                                  /* fields in it; 0: empty, the next field replaces it */
} aud_blend_t;

static inline void aud_blocks(const uint8_t *y, int shift, const uint16_t *q, int32_t out[AUD_BLKS])
{
    for (int b = 0; b < AUD_BLKS; b++) {
        const int bx = (b % (AUD_W / AUD_BLK)) * AUD_BLK, by = (b / (AUD_W / AUD_BLK)) * AUD_BLK;
        int32_t s = 0;
        for (int r = 0; r < AUD_BLK; r++)
            for (int c = 0; c < AUD_BLK; c++) {
                const size_t i = (size_t)(by + r) * AUD_W + (size_t)(bx + c);
                s += y ? y[i] : (int32_t)(q[i] >> shift);
            }
        out[b] = s / (AUD_BLK * AUD_BLK);
    }
}

/* 1 when px is another scene than the tile: the block means average the noise out, so only a change of picture
 * (a cut, a turn, another transmitter) passes the threshold */
static inline int aud_scene_changed(const aud_blend_t *b, const uint8_t *px)
{
    int32_t a[AUD_BLKS], c[AUD_BLKS], sum = 0;
    aud_blocks(px, 0, NULL, a);
    aud_blocks(NULL, 8, b->q, c);
    for (int i = 0; i < AUD_BLKS; i++) sum += abs(a[i] - c[i]);
    return sum > AUD_SCENE_DIFF * AUD_BLKS;
}

/* Adds a clear field (a 320x240 NV12 tile) and writes the blended tile to out. Returns 1 when it started over. */
static inline int aud_blend_field(aud_blend_t *b, const uint8_t *px, uint8_t *out)
{
    const int reset = b->n <= 0 || aud_scene_changed(b, px);
    if (reset) {
        for (int i = 0; i < AUD_TILE_BYTES; i++) b->q[i] = (uint16_t)(px[i] << 8);
        b->n = 1;
    } else {
        if (b->n < AUD_BLEND_MAX) b->n++;
        const int n = b->n;
        for (int i = 0; i < AUD_TILE_BYTES; i++) {
            const int q = b->q[i];
            b->q[i] = (uint16_t)(q + (((int)px[i] << 8) - q) / n);
        }
    }
    for (int i = 0; i < AUD_TILE_BYTES; i++) out[i] = (uint8_t)((b->q[i] + 128) >> 8);
    return reset;
}

/* ---- the mosaic ---- */

/* The tile's rectangle in the 640x480 frame Screen Cast shows (contract "Mosaic on cast.sock"): 1..2 and 4 tiles
 * 2 columns of 320x240 (4:3 each); 3 tiles as on the goggles, one 428x320 and two 212x160 beside it, centred in the
 * frame (the same layout is Screen Cast's tileRect); 5..8 four columns of 160x240. */
static inline void aud_rect(int tiles, int i, int *x, int *y, int *w, int *h)
{
    if (tiles == 3) {
        if (i == 0) { *x = 0; *y = 80; *w = 428; *h = 320; }
        else { *x = 428; *y = 80 + (i - 1) * 160; *w = 212; *h = 160; }
    } else if (tiles <= 4) { *x = (i % 2) * 320; *y = (i / 2) * 240; *w = 320; *h = 240; }
    else { *x = (i % 4) * 160; *y = (i / 4) * 240; *w = 160; *h = 240; }
}

/* The same in the 640x240 field the child hands to cast_publish, which stretches it to 480 rows */
static inline void aud_field_rect(int tiles, int i, int *x, int *y, int *w, int *h)
{
    aud_rect(tiles, i, x, y, w, h);
    *y /= 2;
    *h /= 2;
}

#define AUD_FIELD_W 640
#define AUD_FIELD_H 240

/* A field of 640x240 for fy (rows of 640) and fcb, fcr (rows of 320), black */
static inline void aud_mosaic_clear(uint8_t *fy, uint8_t *fcb, uint8_t *fcr)
{
    memset(fy, 16, (size_t)AUD_FIELD_W * AUD_FIELD_H);
    memset(fcb, 128, (size_t)(AUD_FIELD_W / 2) * AUD_FIELD_H);
    memset(fcr, 128, (size_t)(AUD_FIELD_W / 2) * AUD_FIELD_H);
}

static inline void aud_mosaic_place(uint8_t *fy, uint8_t *fcb, uint8_t *fcr, int tiles, int i, const uint8_t *nv12)
{
    int x, y, w, h;
    aud_field_rect(tiles, i, &x, &y, &w, &h);
    aud_box(nv12, 1, AUD_W, AUD_W, AUD_H, fy + (size_t)y * AUD_FIELD_W + x, 1, AUD_FIELD_W, w, h);
    const uint8_t *uv = nv12 + AUD_W * AUD_H;
    aud_box(uv, 2, AUD_W, AUD_W / 2, AUD_H / 2, fcb + (size_t)y * (AUD_FIELD_W / 2) + x / 2, 1, AUD_FIELD_W / 2, w / 2, h);
    aud_box(uv + 1, 2, AUD_W, AUD_W / 2, AUD_H / 2, fcr + (size_t)y * (AUD_FIELD_W / 2) + x / 2, 1, AUD_FIELD_W / 2, w / 2, h);
}

/* A white frame of 2 pixels of the 640x480 picture (2 samples across, 1 line down) just inside the tile's rectangle */
static inline void aud_mosaic_frame(uint8_t *fy, uint8_t *fcb, uint8_t *fcr, int tiles, int i)
{
    int x, y, w, h;
    aud_field_rect(tiles, i, &x, &y, &w, &h);
    for (int r = y; r < y + h; r++) {
        const int edge = r == y || r == y + h - 1;
        for (int c = x; c < x + w; c++) {
            if (!edge && c >= x + 2 && c < x + w - 2) { c = x + w - 3; continue; }
            fy[(size_t)r * AUD_FIELD_W + (size_t)c] = 235;
            fcb[(size_t)r * (AUD_FIELD_W / 2) + (size_t)c / 2] = 128;
            fcr[(size_t)r * (AUD_FIELD_W / 2) + (size_t)c / 2] = 128;
        }
    }
}

/* ---- the tile ring ---- */

static inline aud_hdr_t *aud_hdr(uint8_t *map) { return (aud_hdr_t *)map; }
static inline aud_slot_t *aud_slot(uint8_t *map, int i) { return (aud_slot_t *)(map + sizeof(aud_hdr_t) + (size_t)i * AUD_SLOT_SIZE); }
static inline uint8_t *aud_pixels(aud_slot_t *s) { return (uint8_t *)s + sizeof *s; }

static inline void aud_ring_init(uint8_t *map, int tiles, const aud_tile_t *t)
{
    memset(map, 0, AUD_MAP_SIZE);
    aud_hdr_t *h = aud_hdr(map);
    h->magic = AUD_MAGIC;
    h->version = AUD_VERSION;
    h->tiles = (uint32_t)tiles;
    h->width = AUD_W;
    h->height = AUD_H;
    h->slot_size = (uint32_t)AUD_SLOT_SIZE;
    for (int i = 0; i < tiles; i++) {                   /* named before the first picture; seq 0 still says never written */
        aud_slot_t *s = aud_slot(map, i);
        s->band = (uint8_t)t[i].band;
        s->ch = (uint8_t)t[i].ch;
        s->mhz = (uint16_t)t[i].mhz;
        s->state = AUD_NONE;
        s->dbm = -120;
        memset(aud_pixels(s), 16, AUD_W * AUD_H);       /* black, so that a tile without a picture is not green */
        memset(aud_pixels(s) + AUD_W * AUD_H, 128, AUD_W * AUD_H / 2);
    }
}

/* The only writer: meta is everything but seq; nv12 NULL keeps the picture and changes the rest */
static inline void aud_ring_write(uint8_t *map, int slot, const aud_slot_t *meta, const uint8_t *nv12)
{
    aud_slot_t *s = aud_slot(map, slot);
    const uint32_t q = atomic_load_explicit(&s->seq, memory_order_relaxed) & ~1u;
    atomic_store_explicit(&s->seq, q + 1, memory_order_relaxed);
    atomic_thread_fence(memory_order_release);
    s->band = meta->band; s->ch = meta->ch; s->mhz = meta->mhz;
    s->state = meta->state; s->standard = meta->standard; s->dbm = meta->dbm;
    s->pts_us = meta->pts_us; s->hop_ms = meta->hop_ms;
    if (nv12) memcpy(aud_pixels(s), nv12, AUD_TILE_BYTES);
    atomic_store_explicit(&s->seq, q + 2, memory_order_release);
}

/* A copy of the tile and its head, only if no write touched it meanwhile: 0, or -1 (never written, or torn).
 * nv12 may be NULL for the head alone. */
static inline int aud_ring_read(uint8_t *map, int slot, aud_slot_t *meta, uint8_t *nv12)
{
    aud_slot_t *s = aud_slot(map, slot);
    const uint32_t a = atomic_load_explicit(&s->seq, memory_order_acquire);
    if (a == 0 || (a & 1u)) return -1;
    memcpy(meta, s, sizeof *meta);
    if (nv12) memcpy(nv12, aud_pixels(s), AUD_TILE_BYTES);
    atomic_thread_fence(memory_order_acquire);
    if (atomic_load_explicit(&s->seq, memory_order_relaxed) != a) return -1;
    atomic_store_explicit(&meta->seq, a, memory_order_relaxed);
    return 0;
}

/* ---- audience.status ---- */

typedef struct { char band; int ch, mhz, state, standard, dbm, age_ms; } aud_row_t;

static inline const char *aud_state_word(int s) { return s == AUD_LIVE ? "live" : s == AUD_STALE ? "stale" : "none"; }

/* The file's text; the length, or -1 when it does not fit */
static inline int aud_status_format(char *buf, size_t n, int tiles, unsigned cycle, int selected, int hop_ms, const aud_row_t *r)
{
    int k = snprintf(buf, n, "tiles=%d cycle=%u selected=%d hop_ms=%d\n", tiles, cycle, selected, hop_ms);
    for (int i = 0; i < tiles && k >= 0 && (size_t)k < n; i++)
        k += snprintf(buf + k, n - (size_t)k, "%d %c %d %d %s %s %d %d\n", i, r[i].band, r[i].ch, r[i].mhz, aud_state_word(r[i].state),
                      r[i].standard == 1 ? "ntsc" : r[i].standard == 2 ? "pal" : "-", r[i].dbm, r[i].age_ms);
    return k >= 0 && (size_t)k < n ? k : -1;
}

/* The reverse, for tests and for readers in C: the tiles parsed, or -1 */
static inline int aud_status_parse(const char *text, int *tiles, unsigned *cycle, int *selected, int *hop_ms, aud_row_t *r)
{
    int t = 0, sel = 0, hop = 0, used = 0;
    unsigned cyc = 0;
    if (sscanf(text, "tiles=%d cycle=%u selected=%d hop_ms=%d\n%n", &t, &cyc, &sel, &hop, &used) < 4 || t < 1 || t > AUD_TILES_MAX) return -1;
    const char *p = text + used;
    for (int i = 0; i < t; i++) {
        int slot, ch, mhz, dbm, age, k = 0;
        char band, st[8], std[8];
        if (sscanf(p, "%d %c %d %d %7s %7s %d %d\n%n", &slot, &band, &ch, &mhz, st, std, &dbm, &age, &k) < 8 || slot != i) return -1;
        r[i] = (aud_row_t){ band, ch, mhz, !strcmp(st, "live") ? AUD_LIVE : !strcmp(st, "stale") ? AUD_STALE : AUD_NONE,
                            !strcmp(std, "ntsc") ? 1 : !strcmp(std, "pal") ? 2 : 0, dbm, age };
        p += k;
    }
    *tiles = t; *cycle = cyc; *selected = sel; *hop_ms = hop;
    return 0;
}

/* ---- control lines ---- */

enum { AUD_CTL_NONE, AUD_CTL_SEL, AUD_CTL_PICK, AUD_CTL_STOP };

/* "sel N", "pick N", "stop"; anything else, and a slot out of range, is NONE */
static inline int aud_ctl_parse(const char *line, int tiles, int *slot)
{
    if (!strcmp(line, "stop")) return AUD_CTL_STOP;
    int kind = !strncmp(line, "sel ", 4) ? AUD_CTL_SEL : !strncmp(line, "pick ", 5) ? AUD_CTL_PICK : AUD_CTL_NONE;
    if (kind == AUD_CTL_NONE) return AUD_CTL_NONE;
    const char *v = line + (kind == AUD_CTL_SEL ? 4 : 5);
    char *end;
    const long n = strtol(v, &end, 10);
    if (end == v || *end || n < 0 || n >= tiles) return AUD_CTL_NONE;
    *slot = (int)n;
    return kind;
}

/* The line analog.cmd takes to put a tile's channel on (service.c) */
/* ---- the picked tile, handed to the picture child so the panel never goes black while it locks ---- */
#define AUD_PICK_FILE    "pick.tile"
#define AUD_PICK_MAGIC   0x54474B50u        /* "TGKP" */
#define AUD_PICK_VERSION 1
typedef struct {
    uint32_t magic, version;
    char band;
    uint8_t ch, pad[2];
    uint32_t mhz, w, h, pad2[3];
    uint8_t nv12[AUD_TILE_BYTES];
} aud_pick_t;
_Static_assert(sizeof(aud_pick_t) == 36 + AUD_TILE_BYTES, "aud_pick_t");

static inline void aud_pick_format(void *buf, int mhz, char band, int ch, const uint8_t *nv12)
{
    aud_pick_t p;
    memset(&p, 0, sizeof p);
    p.magic = AUD_PICK_MAGIC; p.version = AUD_PICK_VERSION;
    p.band = band; p.ch = (uint8_t)ch; p.mhz = (uint32_t)mhz; p.w = AUD_W; p.h = AUD_H;
    memcpy(p.nv12, nv12, AUD_TILE_BYTES);
    memcpy(buf, &p, sizeof p);
}

/* 1 when the file is a whole tile of channel `mhz` (0: any channel); the tile goes to nv12 when not NULL */
static inline int aud_pick_parse(const void *buf, size_t len, int mhz, uint8_t *nv12)
{
    aud_pick_t p;
    if (len < sizeof p) return 0;
    memcpy(&p, buf, sizeof p);
    if (p.magic != AUD_PICK_MAGIC || p.version != AUD_PICK_VERSION || p.w != AUD_W || p.h != AUD_H) return 0;
    if (mhz && (int)p.mhz != mhz) return 0;
    if (nv12) memcpy(nv12, p.nv12, AUD_TILE_BYTES);
    return 1;
}

/* Nearest-neighbour 320x240 NV12 tile to a w x h NV12 picture, the way the grid showed it. */
static inline void aud_tile_to_picture(const uint8_t *nv12, uint8_t *y, uint8_t *uv, int stride, int w, int h)
{
    if (w <= 0 || h <= 0 || stride < w) return;
    const uint8_t *ty = nv12, *tuv = nv12 + AUD_W * AUD_H;
    for (int row = 0; row < h; row++) {
        const int sy = (int)(((long)row * AUD_H) / h);
        const uint8_t *src = ty + (size_t)sy * AUD_W;
        uint8_t *dst = y + (size_t)row * stride;
        int sx = 0, acc = 0;
        for (int x = 0; x < w; x++) {
            dst[x] = src[sx];
            acc += AUD_W;
            while (acc >= w) { acc -= w; if (sx < AUD_W - 1) sx++; }
        }
    }
    const int hw = w / 2, hh = h / 2;
    for (int row = 0; row < hh; row++) {
        const int sy = (int)(((long)row * (AUD_H / 2)) / hh);
        const uint8_t *src = tuv + (size_t)sy * AUD_W;
        uint8_t *dst = uv + (size_t)row * stride;
        int sx = 0, acc = 0;
        for (int x = 0; x < hw; x++) {
            dst[2 * x] = src[2 * sx];
            dst[2 * x + 1] = src[2 * sx + 1];
            acc += AUD_W / 2;
            while (acc >= hw) { acc -= hw; if (sx < AUD_W / 2 - 1) sx++; }
        }
    }
}

static inline int aud_pick_line(const aud_tile_t *t, char *buf, size_t n)
{
    return snprintf(buf, n, "set-mode analog band %c ch %d freq %d", t->band, t->ch, t->mhz);
}
#endif
