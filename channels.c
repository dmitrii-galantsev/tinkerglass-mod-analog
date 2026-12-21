/*
 * channels: the analog channel picker, a console page in a popup (tg_ui_pane).
 *
 * The radio belongs to the service (view/service.c): this app only reads its
 * files in the analog dir (the contract's analog_dir) and appends its commands.
 *
 *   scan-results.txt  the last scan: "band ch freq nf rms [rms3 pk2 pk3] est_dbm hit"
 *                     (band: one letter, ch: 1-based; est_dbm and hit are the
 *                     last two columns in both layouts the radio writes)
 *   analog.conf       key=value, kept across updates: mode, band, channel
 *                     (0-based), freq_mhz, locked, scan_bands; unknown keys pass through
 *   analog.status     link
 *   flying            there while an O4 aircraft is armed
 *   analog.cmd        appended: "set-mode analog band R ch 5 freq 5806",
 *                     "set-mode digital", "search all|common",
 *                     "search live all|common"
 *
 * Left rail has three tabs:
 *   Matrix    (default) 5x8 Band x Channel grid starting directly on the last
 *             channel — one OK tunes immediately with no forced scan. Top bar
 *             offers instant last-channel tune and Main 5 / More 5 band paging.
 *   Detected  channels that had video in the last scan, strongest first.
 *   Search    optional band scan and live frequency-sorted spectrum sweep
 *             (never forced on open unless search_on_open=1).
 *
 * Leaving after a search without a lock re-sends the current mode, so the
 * radio is never left parked on a scan frequency.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "tg_ui.h"
#include "bands.h"
#include "files_lock.h"
#include "spectrum.h"
#include "tgc.h"

#define SCAN_MAX 88
#define SEARCH_WAIT_MS 40000   /* with the radio's start, and once more if that fails */
#define CONFIRM_MS 5000

/* Matrix band pages: Main 5 (Raceband first) and More 5 */
static const int PAGE_BANDS[2][5] = {
    { 4, 3, 2, 1, 0 },   /* R, F, E, B, A */
    { 5, 6, 7, 8, 9 },   /* L, D, U, O, H */
};

typedef struct { int band, ch, freq, dbm, hit, rms, unseen; } ent_t;
typedef struct { int n, hits; ent_t e[SCAN_MAX]; } scan_t;
typedef struct { int mode, locked, band, channel, freq, scan_bands; } conf_t;
typedef struct { int link, armed; } status_t;

/* ---- key=value text ------------------------------------------------------ */

static const char *kv_find(const char *text, const char *key)
{
    size_t n = strlen(key);
    for (const char *p = text; p && *p; ) {
        const char *eol = strchr(p, '\n');
        size_t len = eol ? (size_t)(eol - p) : strlen(p);
        if (len > n && !memcmp(p, key, n) && p[n] == '=') return p + n + 1;
        p = eol ? eol + 1 : NULL;
    }
    return NULL;
}

static int kv_int(const char *text, const char *key, int dflt)
{
    const char *v = kv_find(text, key);
    return v ? atoi(v) : dflt;
}

static void conf_load(conf_t *c, const char *text)
{
    memset(c, 0, sizeof *c);
    c->band = -1;
    const char *b = kv_find(text, "band");
    if (b) c->band = analog_band_index(*b);
    c->mode = kv_int(text, "mode", 0);
    c->locked = kv_int(text, "locked", 0);
    c->channel = kv_int(text, "channel", 0);
    c->freq = kv_int(text, "freq_mhz", 0);
    c->scan_bands = kv_int(text, "scan_bands", 0);
    if (c->channel < 0 || c->channel > 7) c->channel = 0;
    if (c->band < 0) c->band = 4;   /* R */
    if (!c->freq && analog_tunable(c->band, c->channel)) c->freq = ANALOG_MHZ[c->band][c->channel];
}

typedef struct { const char *k, *v; } kv_t;

static int conf_write(const char *path, const kv_t *kv, int nkv)
{
    static char cur[16384], out[16384 + 256];
    size_t o = 0;
    int done[8] = { 0 };
    const int lock = files_lock(path);
    if (lock < 0) return -1;
    const long n = tgc_read(path, cur, sizeof cur);
    if (n < 0) cur[0] = 0;
    int ok = n < 0 ? files_missing(path) : n < (long)sizeof cur - 1;
    for (const char *p = cur; ok && p && *p; ) {
        const char *eol = strchr(p, '\n');
        size_t len = eol ? (size_t)(eol - p) : strlen(p);
        int set = -1;
        for (int i = 0; i < nkv; i++)
            if (!done[i] && len > strlen(kv[i].k) && !memcmp(p, kv[i].k, strlen(kv[i].k)) && p[strlen(kv[i].k)] == '=') {
                set = i; break;
            }
        const int k = set >= 0 ? snprintf(out + o, sizeof out - o, "%s=%s\n", kv[set].k, kv[set].v)
                               : snprintf(out + o, sizeof out - o, "%.*s\n", (int)len, p);
        if (set >= 0) done[set] = 1;
        if (k < 0 || (size_t)k >= sizeof out - o) ok = 0;
        else o += (size_t)k;
        p = eol ? eol + 1 : NULL;
    }
    for (int i = 0; ok && i < nkv; i++) if (!done[i]) {
        const int k = snprintf(out + o, sizeof out - o, "%s=%s\n", kv[i].k, kv[i].v);
        if (k < 0 || (size_t)k >= sizeof out - o) ok = 0;
        else o += (size_t)k;
    }
    ok = ok && tgc_write_atomic(path, out, o, 0644) == 0;
    close(lock);
    return ok ? 0 : -1;
}

/* ---- scan-results.txt ---------------------------------------------------- */

static int fixed2(const char *p)
{
    int v = 0;
    while (*p >= '0' && *p <= '9') { if (v < 1000000) v = v * 10 + (*p - '0'); p++; }
    if (*p != '.') return v * 100;
    p++;
    int f = 0, n = 0;
    while (n < 2 && *p >= '0' && *p <= '9') { f = f * 10 + (*p - '0'); p++; n++; }
    while (n++ < 2) f *= 10;
    return v * 100 + f;
}

static void scan_insert(scan_t *out, const ent_t *e)
{
    for (int i = 0; i < out->n; i++)
        if (out->e[i].band == e->band && out->e[i].ch == e->ch) {
            out->hits -= out->e[i].hit;
            out->e[i] = *e;
            out->hits += e->hit;
            return;
        }
    if (out->n >= SCAN_MAX) return;
    int at = out->n;
    while (at > 0 && (out->e[at - 1].hit != e->hit ? e->hit : out->e[at - 1].rms < e->rms))
        at--;
    memmove(&out->e[at + 1], &out->e[at], (size_t)(out->n - at) * sizeof *e);
    out->e[at] = *e;
    out->n++;
    out->hits += e->hit;
}

static int scan_load(scan_t *out, const char *text)
{
    memset(out, 0, sizeof *out);
    char *buf = strdup(text ? text : "");
    if (!buf) return -1;
    char *save = NULL;
    for (char *line = strtok_r(buf, "\n", &save); line; line = strtok_r(NULL, "\n", &save)) {
        char *tok[10], *ls = NULL;
        int nt = 0;
        for (char *t = strtok_r(line, " \t\r", &ls); t && nt < 10; t = strtok_r(NULL, " \t\r", &ls)) tok[nt++] = t;
        if (nt < 7 || tok[0][0] == '#' || tok[0][1] != 0) continue;
        ent_t e = { 0 };
        e.band = analog_band_index(tok[0][0]);
        e.ch = atoi(tok[1]) - 1;
        e.freq = atoi(tok[2]);
        if (e.band < 0 || e.ch < 0 || e.ch > 7 || e.freq < 4900 || e.freq > 6100) continue;
        e.rms = fixed2(tok[4]);
        if (nt >= 10) { int r3 = fixed2(tok[5]); if (r3 > e.rms) e.rms = r3; }
        e.dbm = atoi(tok[nt - 2]);
        if (e.dbm < -120) e.dbm = -120;
        if (e.dbm > 0) e.dbm = 0;
        e.hit = atoi(tok[nt - 1]) != 0;
        scan_insert(out, &e);
    }
    free(buf);
    return out->n;
}

static const ent_t *scan_find(const scan_t *sc, int band, int ch)
{
    for (int i = 0; i < sc->n; i++)
        if (sc->e[i].band == band && sc->e[i].ch == ch) return &sc->e[i];
    return NULL;
}

static int dbm_bars(int dbm)
{
    return dbm >= -55 ? 4 : dbm >= -65 ? 3 : dbm >= -75 ? 2 : 1;
}

static void reload_conf(const char *path, conf_t *c, char *text, size_t n)
{
    long r = tgc_read(path, text, n);
    conf_load(c, r >= 0 ? text : "");
}

static int is_armed(const char *dir)
{
    char p[TGC_PATH_MAX];
    return access(tgc_join(p, sizeof p, dir, FILES_FLYING), F_OK) == 0;
}

/* ---- detected list ------------------------------------------------------- */

typedef struct {
    ent_t row[SCAN_MAX + 1];
    int n, more;
} list_t;

static int is_mine(const conf_t *c, const ent_t *e)
{
    return e->band == c->band && e->ch == c->channel && (c->mode || c->locked);
}

static void list_build(list_t *l, const scan_t *sc, const conf_t *c, int expanded)
{
    memset(l, 0, sizeof *l);
    int skip[SCAN_MAX] = { 0 };
    if (c->mode || c->locked) {
        ent_t mine = { .band = c->band, .ch = c->channel, .freq = c->freq, .unseen = 1 };
        int at = -1;
        for (int i = 0; i < sc->n; i++) if (is_mine(c, &sc->e[i])) at = i;
        if (at >= 0) mine = sc->e[at];
        if (!mine.hit && mine.freq) {
            l->row[l->n++] = mine;
            if (at >= 0) skip[at] = 1;
        }
    }
    for (int i = 0; i < sc->n; i++) {
        if (skip[i]) continue;
        if (sc->e[i].hit) l->row[l->n++] = sc->e[i];
        else l->more++;
    }
    if (!expanded) return;
    for (int i = 0; i < sc->n; i++)
        if (!skip[i] && !sc->e[i].hit) l->row[l->n++] = sc->e[i];
    l->more = 0;
}

/* Auto-search on open only when explicitly enabled in Settings (default off). */
static int search_on_open(int enabled, const conf_t *c, int picture, int armed, const scan_t *sc, long age_s)
{
    if (armed || !enabled || !c->mode || picture) return 0;
    if (sc->n == 0 || sc->hits == 0) return 1;
    return age_s < 0 || age_s >= (long)TG_LIMIT_ANALOG_SEARCH_FRESH_MIN * 60;
}

/* ---- UI state & native tg_ui drawing ------------------------------------- */

enum { TAB_MATRIX = 0, TAB_DETECTED = 1, TAB_SEARCH = 2, NTABS = 3 };
enum { SRCH_ONE_SHOT = 0, SRCH_LIVE = 1, SRCH_SCOPE = 2, SRCH_ITEMS = 3 };
enum { SPEC_STATE_STARTING = 0, SPEC_STATE_LIVE = 1, SPEC_STATE_STALE = 2, SPEC_STATE_FAILED = 3 };

typedef struct {
    const char *note;
    int failed;
    int searching;      /* seconds into a search, -1: none */
    int live_spec;      /* 1 while Search tab displays the live spectrum */
    int spec_state;     /* SPEC_STATE_* */
    int picture;        /* a picture is on air: a search stops it */
    int tab;            /* TAB_* */
    int focus;          /* 0 = left rail, 1 = content pane */
    int page;           /* 0 = Main 5 (R F E B A), 1 = More 5 (L D U O H) */
    int mat_row;        /* -1 = top bar, 0..4 = matrix band row */
    int mat_col;        /* 0..7 when mat_row >= 0 */
    int mat_top;        /* 0 = last-channel quick tune, 1 = band page switch */
    int det_sel;        /* selected index in Detected tab */
    int srch_sel;       /* selected index in Search tab (SRCH_*) */
    int spec_sel;       /* selected bar index in live spectrum [0..spec.count-1] */
    int spec_best;      /* hysteresis-stabilized cleanest slot, or -1 */
    analog_spec_t spec; /* live frequency-sorted spectrum snapshot */
} view_t;

/* Exact tg_ui_pane content geometry (matches device/lib/ui/draw.c) */
#define POP_X        340
#define POP_Y        70
#define POP_W        1240
#define POP_H        940
#define PAD          26
#define RAIL_W       300
#define PANE_GAP     24
#define PX           (POP_X + PAD + RAIL_W + PANE_GAP)        /* 690 */
#define PW           (POP_X + POP_W - PAD - PX)               /* 864 */
#define TOP          (POP_Y + PAD + 125)                      /* 221 */

#define C_PANE_ROW   0xff141f22u
#define C_PANE_SEL   0xff1b2d30u
#define C_PANE_CHIP  0xff19272au
#define C_PANE_DIM   0xff0f1719u
#define C_ACCENT     0xff5fd4c4u
#define C_ACCENT_INK 0xff062320u
#define C_TEXT       0xffe8f1f1u
#define C_MUTED      0xffa3b5b7u
#define C_DIM        0xff5d7073u
#define C_LINE       0x28ffffffu
#define C_HIT_BG     0xff132820u
#define C_HIT_EDGE   0xff2f7a50u

static void draw_signal_bars(tg_ui *ui, int x, int y, int level, uint32_t col)
{
    for (int i = 0; i < 4; i++) {
        int bh = 5 + i * 3;
        tg_ui_rect(ui, x + i * 5, y + 14 - bh, 3, bh, 1, i < level ? col : 0xff324245u);
    }
}

static void matrix_snap_tunable(int page, int *row, int *col)
{
    if (*row < 0) return;
    if (analog_tunable(PAGE_BANDS[page][*row], *col)) return;
    /* Find nearest tunable channel on this row, else scan rows */
    for (int d = 1; d < 8; d++) {
        if (*col - d >= 0 && analog_tunable(PAGE_BANDS[page][*row], *col - d)) { *col -= d; return; }
        if (*col + d < 8 && analog_tunable(PAGE_BANDS[page][*row], *col + d)) { *col += d; return; }
    }
    for (int r = 0; r < 5; r++)
        for (int c = 0; c < 8; c++)
            if (analog_tunable(PAGE_BANDS[page][r], c)) { *row = r; *col = c; return; }
}

static void matrix_init_cursor(const conf_t *c, view_t *v)
{
    v->page = 0;
    v->mat_row = 0;
    v->mat_col = c->channel >= 0 && c->channel < 8 ? c->channel : 0;
    for (int p = 0; p < 2; p++)
        for (int r = 0; r < 5; r++)
            if (PAGE_BANDS[p][r] == c->band) {
                v->page = p;
                v->mat_row = r;
                matrix_snap_tunable(v->page, &v->mat_row, &v->mat_col);
                return;
            }
}

static void draw_matrix_content(tg_ui *ui, const conf_t *c, const scan_t *sc, const view_t *v)
{
    const int focused = v->focus == 1;
    const int ay = TOP, ah = 62, gap = 14;
    const int w2 = 248, w1 = PW - w2 - gap;
    const int x2 = PX + w1 + gap;

    /* 1. Top-left: Instant Last-Channel Quick Tune */
    const int has_last = c->mode || c->locked;
    const int top0_sel = focused && v->mat_row == -1 && v->mat_top == 0;
    tg_ui_rect(ui, PX, ay, w1, ah, 14, top0_sel ? C_PANE_SEL : C_PANE_ROW);
    tg_ui_outline(ui, PX, ay, w1, ah, 14, top0_sel ? 2 : 1, top0_sel ? C_ACCENT : C_LINE);
    if (top0_sel) tg_ui_rect(ui, PX + 2, ay + 10, 4, ah - 20, 2, C_ACCENT);
    if (has_last) {
        const char *chip_txt = c->mode ? "live" : "last";
        tg_ui_rect(ui, PX + 16, ay + 16, 62, 30, 8, C_ACCENT);
        int cw0 = tg_ui_text_width(ui, TG_FONT_SMALL, chip_txt);
        tg_ui_text(ui, TG_FONT_SMALL, PX + 16 + (62 - cw0) / 2, ay + 13, chip_txt, C_ACCENT_INK);
        char last_lbl[40];
        snprintf(last_lbl, sizeof last_lbl, "%c%d  ·  %d MHz", ANALOG_BAND_LETTER[c->band], c->channel + 1,
                 c->freq ? c->freq : (int)ANALOG_MHZ[c->band][c->channel]);
        tg_ui_text(ui, TG_FONT_STRONG, PX + 92, ay + 10, last_lbl, top0_sel ? C_ACCENT : C_TEXT);
        const char *ok_lbl = "OK to tune";
        int okw = tg_ui_text_width(ui, TG_FONT_SMALL, ok_lbl);
        tg_ui_text(ui, TG_FONT_SMALL, PX + w1 - okw - 18, ay + 13, ok_lbl, top0_sel ? C_ACCENT : C_MUTED);
    } else {
        tg_ui_text(ui, TG_FONT_BODY, PX + 20, ay + 10, "Search for video", top0_sel ? C_ACCENT : C_TEXT);
        const char *pick_lbl = "OK for options";
        int pw0 = tg_ui_text_width(ui, TG_FONT_SMALL, pick_lbl);
        tg_ui_text(ui, TG_FONT_SMALL, PX + w1 - pw0 - 18, ay + 13, pick_lbl, C_DIM);
    }

    /* 2. Top-right: Band Page Switcher (Main 5 / More 5) */
    const int top1_sel = focused && v->mat_row == -1 && v->mat_top == 1;
    tg_ui_rect(ui, x2, ay, w2, ah, 14, top1_sel ? C_PANE_SEL : C_PANE_ROW);
    tg_ui_outline(ui, x2, ay, w2, ah, 14, top1_sel ? 2 : 1, top1_sel ? C_ACCENT : C_LINE);
    tg_ui_text(ui, TG_FONT_STRONG, x2 + 16, ay + 10, "‹", v->page == 1 || top1_sel ? C_ACCENT : C_MUTED);
    const char *bscope = v->page == 0 ? "Main 5" : "More 5";
    int bsw = tg_ui_text_width(ui, TG_FONT_STRONG, bscope);
    tg_ui_text(ui, TG_FONT_STRONG, x2 + (w2 - bsw) / 2, ay + 10, bscope, top1_sel ? C_ACCENT : C_TEXT);
    int rw = tg_ui_text_width(ui, TG_FONT_STRONG, "›");
    tg_ui_text(ui, TG_FONT_STRONG, x2 + w2 - rw - 16, ay + 10, "›", v->page == 0 || top1_sel ? C_ACCENT : C_MUTED);

    /* 3. 5x8 Band x Channel Matrix */
    const int bcol = 40;
    const int cgap = 8, rgap = 9;
    const int gx = PX + bcol;
    const int cw = (PW - bcol - 7 * cgap) / 8;   /* 96 px */
    const int ch = 94;
    const int gy = ay + ah + 52;

    for (int col = 0; col < 8; col++) {
        char cn[4]; snprintf(cn, sizeof cn, "%d", col + 1);
        int cx = gx + col * (cw + cgap) + (cw - tg_ui_text_width(ui, TG_FONT_SMALL, cn)) / 2;
        int col_hi = focused && v->mat_row >= 0 && v->mat_col == col;
        tg_ui_text(ui, TG_FONT_SMALL, cx, gy - 36, cn, col_hi ? C_ACCENT : C_MUTED);
    }

    for (int r = 0; r < 5; r++) {
        const int b = PAGE_BANDS[v->page][r];
        const int ry = gy + r * (ch + rgap);
        const int row_hi = focused && v->mat_row == r;
        char blbl[2] = { ANALOG_BAND_LETTER[b], 0 };
        tg_ui_text(ui, TG_FONT_STRONG, PX + 4, ry + (ch - 44) / 2, blbl, row_hi ? C_ACCENT : C_MUTED);

        for (int col = 0; col < 8; col++) {
            const int cx = gx + col * (cw + cgap);
            const int ok = analog_tunable(b, col);
            const int sel = focused && v->mat_row == r && v->mat_col == col;
            const ent_t *e = ok ? scan_find(sc, b, col) : NULL;
            const int hit = e && e->hit;
            const int bars = hit ? dbm_bars(e->dbm) : 0;
            const int last = (b == c->band && col == c->channel && (c->mode || c->locked));

            uint32_t bg = !ok ? C_PANE_DIM : sel ? C_PANE_SEL : hit ? C_HIT_BG : C_PANE_ROW;
            uint32_t bd = !ok ? 0x14ffffffu : sel ? C_ACCENT : hit ? C_HIT_EDGE : last ? TG_UI_DOT_BLUE : C_LINE;
            tg_ui_rect(ui, cx, ry, cw, ch, 12, bg);
            tg_ui_outline(ui, cx, ry, cw, ch, 12, sel ? 3 : (last && ok) ? 2 : 1, bd);
            if (sel) tg_ui_rect(ui, cx + 2, ry + 10, 4, ch - 20, 2, C_ACCENT);

            char name[8], freq[8];
            snprintf(name, sizeof name, "%c%d", ANALOG_BAND_LETTER[b], col + 1);
            snprintf(freq, sizeof freq, "%u", ANALOG_MHZ[b][col]);
            tg_ui_text(ui, TG_FONT_STRONG, cx + 12, ry + 6, name, !ok ? C_DIM : sel ? C_ACCENT : C_TEXT);
            if (hit) draw_signal_bars(ui, cx + cw - 28, ry + 16, bars, TG_UI_DOT_GREEN);
            else if (last && ok) tg_ui_rect(ui, cx + cw - 18, ry + 16, 8, 8, 4, TG_UI_DOT_BLUE);
            tg_ui_text(ui, TG_FONT_MONO, cx + 12, ry + 54, freq,
                       !ok ? 0xff3b494cu : sel ? C_TEXT : hit ? C_MUTED : C_DIM);
        }
    }

    /* 4. Selected cell detail strip */
    const int fy = gy + 5 * ch + 4 * rgap + 14;
    const int fh = 52;
    tg_ui_rect(ui, PX, fy, PW, fh, 12, C_PANE_CHIP);
    tg_ui_outline(ui, PX, fy, PW, fh, 12, 1, C_LINE);
    const int sb = v->mat_row >= 0 ? PAGE_BANDS[v->page][v->mat_row] : c->band;
    const int sc_ch = v->mat_row >= 0 ? v->mat_col : c->channel;
    const ent_t *se = scan_find(sc, sb, sc_ch);
    const uint32_t dot = (se && se->hit) ? TG_UI_DOT_GREEN : TG_UI_DOT_GREY;
    tg_ui_rect(ui, PX + 16, fy + 20, 12, 12, 6, dot);
    char info[80];
    snprintf(info, sizeof info, "%c%d  ·  %u MHz  ·  %s", ANALOG_BAND_LETTER[sb], sc_ch + 1,
             ANALOG_MHZ[sb][sc_ch], analog_band_name(sb));
    tg_ui_text(ui, TG_FONT_BODY, PX + 38, fy + 4, info, C_TEXT);
    char sig[48];
    if (!analog_tunable(sb, sc_ch)) snprintf(sig, sizeof sig, "Out of radio range");
    else if (se && se->hit) snprintf(sig, sizeof sig, "Video  ·  %d dBm", se->dbm);
    else if (se) snprintf(sig, sizeof sig, "No video  ·  %d dBm", se->dbm);
    else snprintf(sig, sizeof sig, "Not scanned");
    int sigw = tg_ui_text_width(ui, TG_FONT_SMALL, sig);
    tg_ui_text(ui, TG_FONT_SMALL, PX + PW - sigw - 18, fy + 8, sig, (se && se->hit) ? TG_UI_DOT_GREEN : C_MUTED);
}

#define SPEC_DB_TOP   (-25)
#define SPEC_DB_BOT   (-100)
#define SPEC_START_MS 25000
#define SPEC_STALE_MS 4000
#define C_SPEC_BEST   0xff34f5a4u
#define C_SPEC_HOT    0xffe5484du
#define C_SPEC_PEAK   0xd8ffffffu

static int spec_db_to_y(int dbm, int y_top, int y_bot)
{
    if (dbm > SPEC_DB_TOP) dbm = SPEC_DB_TOP;
    if (dbm < SPEC_DB_BOT) dbm = SPEC_DB_BOT;
    return y_top + (SPEC_DB_TOP - dbm) * (y_bot - y_top) / (SPEC_DB_TOP - SPEC_DB_BOT);
}

static uint32_t spec_bar_color(int dbm, int is_best)
{
    if (is_best) return C_SPEC_BEST;
    if (dbm <= -82) return C_ACCENT;
    if (dbm <= -65) return TG_UI_DOT_AMBER;
    return C_SPEC_HOT;
}

static void draw_spectrum_content(tg_ui *ui, const view_t *v)
{
    const analog_spec_t *sp = &v->spec;
    const int n = sp->count > 0 && sp->count <= SPEC_MAX ? sp->count : 0;
    const int is_live = v->spec_state == SPEC_STATE_LIVE;
    const int best = (is_live && v->spec_best >= 0 && v->spec_best < n && sp->valid[v->spec_best])
                   ? v->spec_best : -1;
    const int sel = (n > 0 && v->spec_sel >= 0 && v->spec_sel < n) ? v->spec_sel : 0;
    int nhits = 0;
    for (int i = 0; i < n; i++) if (sp->hit[i]) nhits++;
    const int cluster_ch = (is_live && nhits == 0) ? spec_strongest_cluster(sp) : -1;

    /* 1. Top status & cleanest-channel highlight strip */
    const int ay = TOP, ah = 62, gap = 14;
    const int w1 = 350, w2 = PW - w1 - gap, x2 = PX + w1 + gap;
    tg_ui_rect(ui, PX, ay, w1, ah, 14, C_PANE_ROW);
    tg_ui_outline(ui, PX, ay, w1, ah, 14, 1, C_LINE);
    const uint32_t st_dot = is_live ? TG_UI_DOT_GREEN
                          : v->spec_state == SPEC_STATE_STARTING ? TG_UI_DOT_AMBER : C_SPEC_HOT;
    const char *st_title = is_live ? "Live Spectrum"
                         : v->spec_state == SPEC_STATE_STARTING ? "Starting…"
                         : v->spec_state == SPEC_STATE_STALE ? "Stopped" : "Sweep error";
    const int dot_pad = (ah - 12) / 2;
    tg_ui_rect(ui, PX + dot_pad, ay + dot_pad, 12, 12, 6, st_dot);
    tg_ui_text(ui, TG_FONT_BODY, PX + dot_pad + 12 + 12, ay + 10, st_title, is_live ? C_TEXT : st_dot);
    char sw_s[32];
    if (is_live) {
        if (sp->sweeps > 0) snprintf(sw_s, sizeof sw_s, "#%u", sp->sweeps);
        else sw_s[0] = 0;
    } else if (v->spec_state == SPEC_STATE_STARTING) {
        snprintf(sw_s, sizeof sw_s, "Waiting...");
    } else {
        snprintf(sw_s, sizeof sw_s, "BACK to stop");
    }
    int sww = tg_ui_text_width(ui, TG_FONT_SMALL, sw_s);
    tg_ui_text(ui, TG_FONT_SMALL, PX + w1 - sww - 12, ay + 15, sw_s, is_live ? C_ACCENT : C_MUTED);

    tg_ui_rect(ui, x2, ay, w2, ah, 14, best >= 0 ? C_HIT_BG : C_PANE_ROW);
    /* The label is a left segment of the card: rounded on the left, square on the right. */
    const int clw = tg_ui_text_width(ui, TG_FONT_BODY, "Cleanest");
    const int cl_w = clw + 24;          /* at -100 dB the line beside it keeps its MHz with the platform's newer font */
    const uint32_t cl_bg = best >= 0 ? C_SPEC_BEST : C_PANE_CHIP;
    tg_ui_rect(ui, x2, ay, cl_w, ah, 14, cl_bg);
    tg_ui_rect(ui, x2 + cl_w - 14, ay, 14, ah, 0, cl_bg);
    tg_ui_outline(ui, x2, ay, w2, ah, 14, best >= 0 ? 2 : 1, best >= 0 ? C_HIT_EDGE : C_LINE);
    tg_ui_text(ui, TG_FONT_BODY, x2 + (cl_w - clw) / 2, ay + 10, "Cleanest", best >= 0 ? C_ACCENT_INK : C_MUTED);
    const int bx = x2 + cl_w + 14;
    const int bmax = x2 + w2 - 12 - bx;
    if (best >= 0) {
        char best_ch[8], best_rest[40];
        snprintf(best_ch, sizeof best_ch, "%c%d", ANALOG_BAND_LETTER[sp->band[best]], sp->ch[best] + 1);
        const int ch_w = tg_ui_text(ui, TG_FONT_STRONG, bx, ay + 10, best_ch, C_SPEC_BEST);
        snprintf(best_rest, sizeof best_rest, " · %u MHz (%d dB)", sp->freq[best], spec_slot_avg_dbm(sp, best));
        if (ch_w + tg_ui_text_width(ui, TG_FONT_SMALL, best_rest) > bmax)
            snprintf(best_rest, sizeof best_rest, " · %u (%d dB)", sp->freq[best], spec_slot_avg_dbm(sp, best));
        tg_ui_text(ui, TG_FONT_SMALL, bx + ch_w, ay + 15, best_rest, C_SPEC_BEST);
    } else {
        const char *best_s = (v->spec_state == SPEC_STATE_STARTING || is_live) ? "Scanning..." : "Unavailable";
        tg_ui_text(ui, TG_FONT_BODY, bx, ay + 10, best_s, C_MUTED);
    }

    /* 2. Frequency-sorted histogram card */
    const int cy = ay + ah + 14;
    const int ch_h = 544;
    tg_ui_rect(ui, PX, cy, PW, ch_h, 14, C_PANE_ROW);
    tg_ui_outline(ui, PX, cy, PW, ch_h, 14, 1, C_LINE);

    /* Compact legend on top-right of chart (drawn first so subtitle knows exact available width) */
    static const struct { const char *lbl; uint32_t col; } LEG[] = {
        { "Clean", C_SPEC_BEST }, { "Quiet", C_ACCENT }, { "Busy", TG_UI_DOT_AMBER }, { "Strong", C_SPEC_HOT },
    };
    int lx = PX + PW - 18;
    for (int i = 3; i >= 0; i--) {
        int lw = tg_ui_text_width(ui, TG_FONT_SMALL, LEG[i].lbl);
        lx -= lw;
        tg_ui_text(ui, TG_FONT_SMALL, lx, cy + 8, LEG[i].lbl, C_MUTED);
        lx -= 16;
        tg_ui_rect(ui, lx, cy + 20, 10, 10, 3, LEG[i].col);
        if (i > 0) lx -= 14;
    }
    const int sub_max = lx - 16 - (PX + 18);

    char sub[96];
    if (n > 0) {
        int o = snprintf(sub, sizeof sub, "%u–%u · %d ch",
                         sp->freq[0], sp->freq[n - 1], n);
        if (nhits > 0 && o > 0 && (size_t)o < sizeof sub) {
            int shown = 0;
            for (int i = 0; i < n && shown < 2; i++) {
                if (!sp->hit[i]) continue;
                char cand[96];
                int cn = snprintf(cand, sizeof cand, "%s%s%c%d",
                                  sub, shown == 0 ? " · Video: " : " ",
                                  ANALOG_BAND_LETTER[sp->band[i]], sp->ch[i] + 1);
                if (cn > 0 && (size_t)cn < sizeof cand &&
                    tg_ui_text_width(ui, TG_FONT_SMALL, cand) <= sub_max) {
                    memcpy(sub, cand, (size_t)cn + 1);
                    shown++;
                } else {
                    break;
                }
            }
        } else if (cluster_ch >= 0 && o > 0 && (size_t)o < sizeof sub) {
            char cand[96];
            int cn = snprintf(cand, sizeof cand, "%s · Peak: %c%d", sub,
                              ANALOG_BAND_LETTER[sp->band[cluster_ch]], sp->ch[cluster_ch] + 1);
            if (cn > 0 && (size_t)cn < sizeof cand &&
                tg_ui_text_width(ui, TG_FONT_SMALL, cand) <= sub_max)
                memcpy(sub, cand, (size_t)cn + 1);
        }
    } else {
        snprintf(sub, sizeof sub, "%d–%d MHz", ANALOG_RADIO_MIN, ANALOG_RADIO_MAX);
    }
    tg_ui_text(ui, TG_FONT_SMALL, PX + 18, cy + 8, sub, C_MUTED);

    const int px0 = PX + 62, px1 = PX + PW - 18;
    const int py0 = cy + 56, py1 = cy + ch_h - 52;

    const int plot_w = px1 - px0;
    const int slot_w = n > 0 ? plot_w / n : 0;
    const int gap_x = slot_w >= 16 ? 4 : 3;
    const int bar_w = slot_w > gap_x ? slot_w - gap_x : 1;
    const int start_x = px0 + (plot_w - slot_w * n) / 2;
    for (int i = 0; i < n; i++)
        tg_ui_rect(ui, start_x + i * slot_w + gap_x / 2, py0 + 8, bar_w, (py1 - 6) - (py0 + 8), 3, C_PANE_DIM);

    static const int GRIDS[] = { -30, -50, -70, -90 };
    for (unsigned g = 0; g < sizeof GRIDS / sizeof GRIDS[0]; g++) {
        const int gy = spec_db_to_y(GRIDS[g], py0 + 8, py1 - 6);
        tg_ui_rect(ui, px0, gy, px1 - px0, 1, 0, C_LINE);
        char gl[12];
        snprintf(gl, sizeof gl, "%d", GRIDS[g]);
        int gw = tg_ui_text_width(ui, TG_FONT_SMALL, gl);
        tg_ui_text(ui, TG_FONT_SMALL, px0 - 10 - gw, gy - 17, gl, C_DIM);
    }

    if (n > 0) {
        int last_tick_x = -1000;

        for (int i = 0; i < n; i++) {
            const int x = start_x + i * slot_w + gap_x / 2;
            if (i == sel) {
                tg_ui_rect(ui, x - 2, py0 + 2, bar_w + 4, (py1 - py0) - 4, 4, C_PANE_SEL);
                tg_ui_outline(ui, x - 2, py0 + 2, bar_w + 4, (py1 - py0) - 4, 4, 2, C_ACCENT);
            }
            if (sp->valid[i]) {
                const int y = spec_db_to_y(sp->dbm[i], py0 + 8, py1 - 6);
                int bh = (py1 - 6) - y;
                if (bh < 5) bh = 5;
                tg_ui_rect(ui, x, py1 - 6 - bh, bar_w, bh, 3, is_live ? spec_bar_color(sp->dbm[i], i == best) : C_DIM);
                const int py = spec_db_to_y(sp->peak[i], py0 + 8, py1 - 6);
                if (py <= y - 5) tg_ui_rect(ui, x, py, bar_w, 2, 1, is_live ? C_SPEC_PEAK : C_MUTED);
                if (i == best) tg_ui_rect(ui, x + bar_w / 2 - 1, py0 + 44, 2, y - (py0 + 44) - 4, 1, 0x7034f5a4u);
            } else {
                tg_ui_rect(ui, x, py1 - 10, bar_w, 4, 2, C_DIM);
            }
            if (is_live && i == sp->cursor) tg_ui_rect(ui, x, py1 - 2, bar_w, 4, 2, TG_UI_DOT_BLUE);

            /* Frequency axis ticks at well-spaced intervals + first/last slot */
            const int is_edge = (i == 0 || i == n - 1);
            const int cx = x + bar_w / 2;
            if (is_edge || (cx - last_tick_x >= 120 && px1 - cx >= 70)) {
                char fl[8];
                snprintf(fl, sizeof fl, "%u", sp->freq[i]);
                int fw = tg_ui_text_width(ui, TG_FONT_MONO, fl);
                int tx = cx - fw / 2;
                if (tx < px0) tx = px0;
                if (tx + fw > px1) tx = px1 - fw;
                if (tx - last_tick_x >= 96 || i == 0) {
                    tg_ui_rect(ui, cx, py1 + 2, 1, 5, 0, C_DIM);
                    tg_ui_text(ui, TG_FONT_MONO, tx, py1 + 10, fl, i == sel ? C_TEXT : C_DIM);
                    last_tick_x = tx + fw;
                }
            }
        }

        /* Draw verified video hit (or strongest RF cluster center) pills on top of bars. */
        int last_tag_x = -1000;
        for (int i = 0; i < n && is_live; i++) {
            const int mark_hit = sp->hit[i] != 0;
            const int mark_best = !mark_hit && i == best;
            const int mark_cl = !mark_hit && !mark_best && sp->valid[i] && i == cluster_ch;
            if (!mark_hit && !mark_best && !mark_cl) continue;
            const int x = start_x + i * slot_w + gap_x / 2;
            const uint32_t mcol = mark_hit ? TG_UI_DOT_GREEN : mark_best ? C_SPEC_BEST : TG_UI_DOT_AMBER;
            tg_ui_rect(ui, x + (bar_w > 6 ? 2 : 0), py0 + 4, bar_w > 6 ? bar_w - 4 : bar_w, 6, 3, mcol);
            char tl[8];
            snprintf(tl, sizeof tl, "%c%d", ANALOG_BAND_LETTER[sp->band[i]], sp->ch[i] + 1);
            const int tw = tg_ui_text_width(ui, TG_FONT_SMALL, tl);
            const int pw_tag = tw + 12;
            int px_tag = x + bar_w / 2 - pw_tag / 2;
            if (px_tag < px0) px_tag = px0;
            if (px_tag + pw_tag > px1) px_tag = px1 - pw_tag;
            if (px_tag >= last_tag_x + 6) {
                tg_ui_rect(ui, px_tag, py0 + 14, pw_tag, 28, 6, 0xd80d1618u);
                tg_ui_outline(ui, px_tag, py0 + 14, pw_tag, 28, 6, 1, mcol);
                tg_ui_text(ui, TG_FONT_SMALL, px_tag + 6, py0 + 10, tl, mcol);
                last_tag_x = px_tag + pw_tag;
            }
        }
    }

    /* 3. Selected channel detail strip (same position and style as Matrix tab) */
    const int fy = cy + ch_h + 14;
    const int fh = 52;
    tg_ui_rect(ui, PX, fy, PW, fh, 12, C_PANE_CHIP);
    tg_ui_outline(ui, PX, fy, PW, fh, 12, 1, C_LINE);
    if (n > 0) {
        const int sb = sp->band[sel], sch = sp->ch[sel], sf = sp->freq[sel];
        const int sel_hit = sp->hit[sel] != 0;
        const uint32_t dot = sel == best ? C_SPEC_BEST
                           : sel_hit ? TG_UI_DOT_GREEN
                           : sp->valid[sel] ? spec_bar_color(sp->dbm[sel], 0) : TG_UI_DOT_GREY;
        tg_ui_rect(ui, PX + 16, fy + 20, 12, 12, 6, dot);

        char sig[48];
        if (sp->valid[sel]) snprintf(sig, sizeof sig, "Now %d dB · Peak %d dB", sp->dbm[sel], sp->peak[sel]);
        else snprintf(sig, sizeof sig, "Waiting for sweep");
        const int sigw = tg_ui_text_width(ui, TG_FONT_SMALL, sig);
        const int sig_x = PX + PW - sigw - 18;
        tg_ui_text(ui, TG_FONT_SMALL, sig_x, fy + 9, sig, sp->valid[sel] ? C_TEXT : C_MUTED);

        const uint32_t col = sel == best ? C_SPEC_BEST : sel_hit ? TG_UI_DOT_GREEN : C_TEXT;
        char ch_s[8], rest[64];
        snprintf(ch_s, sizeof ch_s, "%c%d", ANALOG_BAND_LETTER[sb], sch + 1);
        const int ch_w = tg_ui_text(ui, TG_FONT_STRONG, PX + 38, fy + 4, ch_s, col);
        const char *tag_txt = sel_hit ? "Video" : sel == best ? "Cleanest" : NULL;
        const int tag_tw = tag_txt ? tg_ui_text_width(ui, TG_FONT_SMALL, tag_txt) : 0;
        const int tag_w = tag_txt ? tag_tw + 16 : 0;
        const int tag_need = tag_txt ? 10 + tag_w : 0;
        const int rest_max = (sig_x - 16) - (PX + 38 + ch_w) - tag_need;
        snprintf(rest, sizeof rest, " · %d MHz · %s", sf, analog_band_name(sb));
        if (tg_ui_text_width(ui, TG_FONT_SMALL, rest) > rest_max)
            snprintf(rest, sizeof rest, " · %d MHz", sf);
        const int rest_w = tg_ui_text(ui, TG_FONT_SMALL, PX + 38 + ch_w, fy + 9, rest, col);
        if (tag_txt) {
            const int tx = PX + 38 + ch_w + rest_w + 10;
            if (tx + tag_w <= sig_x - 12) {
                const uint32_t tcol = sel_hit ? TG_UI_DOT_GREEN : C_SPEC_BEST;
                tg_ui_rect(ui, tx, fy + 11, tag_w, 30, 8, tcol);
                tg_ui_text(ui, TG_FONT_SMALL, tx + (tag_w - tag_tw) / 2, fy + 8, tag_txt, C_ACCENT_INK);
            }
        }
    }
}

static void draw(tg_ui *ui, const conf_t *c, const scan_t *sc, const list_t *l, const view_t *v)
{
    static char label[SCAN_MAX + 1][32], detail[SCAN_MAX + 1][48];
    static char status[64], search_detail[48], channel[16], more[24], hits_val[16];
    tg_ui_item items[SCAN_MAX + 4];
    int n = 0, sel = -1;

    if (sc->hits > 0) snprintf(hits_val, sizeof hits_val, "%d", sc->hits);
    else hits_val[0] = 0;

    if (c->mode || c->locked) snprintf(channel, sizeof channel, "%c%d", ANALOG_BAND_LETTER[c->band], c->channel + 1);
    else snprintf(channel, sizeof channel, "-");

    const uint32_t srch_dot = v->searching >= 0 ? TG_UI_DOT_AMBER
                            : !v->live_spec ? 0
                            : v->spec_state == SPEC_STATE_LIVE ? TG_UI_DOT_GREEN
                            : v->spec_state == SPEC_STATE_STARTING ? TG_UI_DOT_AMBER : C_SPEC_HOT;
    const char *srch_val = !v->live_spec ? "~13 s"
                         : v->spec_state == SPEC_STATE_LIVE ? "Live"
                         : v->spec_state == SPEC_STATE_STARTING ? "Start" : "Stop";
    const tg_ui_tab tabs[NTABS] = {
        { .label = "Matrix",   .icon = TG_ICON_PICTURE, .dot = c->mode ? TG_UI_DOT_GREEN : 0 },
        { .label = "Detected", .icon = TG_ICON_SIGNAL,  .value = hits_val[0] ? hits_val : NULL },
        { .label = "Search",   .icon = TG_ICON_ROUTER,  .dot = srch_dot, .value = srch_val },
    };
    const tg_ui_line live[2] = {
        { .label = "Mode",    .value = c->mode ? "Analog" : "O4", .dot = c->mode ? TG_UI_DOT_GREEN : TG_UI_DOT_GREY },
        { .label = "Channel", .value = channel, .dot = c->mode ? TG_UI_DOT_GREEN : TG_UI_DOT_GREY },
    };

    if (sc->n) snprintf(status, sizeof status, "%d with video  ·  %d scanned", sc->hits, sc->n);
    else snprintf(status, sizeof status, "No scan needed");

    const char *hint = "BACK  close";
    if (v->tab == TAB_MATRIX) {
        items[n++] = (tg_ui_item){ .label = "", .kind = TG_ITEM_NOTE };
        if (v->focus && v->mat_row == -1)
            hint = v->mat_top ? "OK  switch bands   ·   DOWN  channels   ·   BACK  close"
                 : c->mode || c->locked ? "OK  tune   ·   DOWN  channels   ·   BACK  close"
                 : "OK  search options   ·   DOWN  channels   ·   BACK  close";
        else if (v->focus && !c->mode && !c->locked && v->mat_row == 0 && v->mat_col == 0)
            hint = "OK  tune   ·   UP  search options   ·   BACK  close";
        else if (v->focus) hint = "UP DOWN LEFT RIGHT  pick   ·   OK  tune   ·   BACK  close";
    } else if (v->tab == TAB_DETECTED) {
        items[n++] = (tg_ui_item){ .label = l->n ? "DETECTED CHANNELS" : sc->n ? "No video found in last scan" : "No scan results yet",
                                   .kind = l->n ? TG_ITEM_HEADER : TG_ITEM_NOTE };
        for (int i = 0; i < l->n; i++) {
            const ent_t *e = &l->row[i];
            snprintf(label[i], sizeof label[i], "%c%d  ·  %d MHz", ANALOG_BAND_LETTER[e->band], e->ch + 1, e->freq);
            if (e->unseen) snprintf(detail[i], sizeof detail[i], "Remembered  ·  not in last scan");
            else snprintf(detail[i], sizeof detail[i], "%s  ·  %d dBm", e->hit ? "Video" : "No video", e->dbm);
            const int mine = is_mine(c, e);
            items[n++] = (tg_ui_item){ .label = label[i], .detail = detail[i], .kind = TG_ITEM_ACTION,
                                       .dot = e->hit ? TG_UI_DOT_GREEN : TG_UI_DOT_GREY,
                                       .tag = mine ? (c->mode ? "on air" : "last") : NULL };
        }
        if (l->more) {
            snprintf(more, sizeof more, "%d more  ·  no video", l->more);
            items[n++] = (tg_ui_item){ .label = "All scanned channels", .detail = more, .kind = TG_ITEM_SUBMENU };
        }
        if (l->n > 0 || l->more > 0) sel = 1 + v->det_sel;
        hint = v->focus == 1 ? "LEFT  tabs   ·   BACK  close" : "BACK  close";
    } else {
        const char *scope = c->scan_bands ? "Common bands" : "All channels";
        if (v->live_spec) {
            items[n++] = (tg_ui_item){ .label = "", .kind = TG_ITEM_NOTE };
            hint = "LEFT RIGHT  channel   ·   UP  cleanest   ·   OK  tune   ·   BACK  stop";
        } else if (v->searching >= 0) {
            snprintf(search_detail, sizeof search_detail, "%s  ·  %d s", scope, v->searching);
            items[n++] = (tg_ui_item){ .label = "Searching", .value = search_detail, .kind = TG_ITEM_LIVE,
                                       .icon = TG_ICON_SIGNAL, .level = v->searching % 5, .dot = TG_UI_DOT_AMBER };
            hint = "BACK  stop";
        } else {
            static char live_detail[64];
            snprintf(search_detail, sizeof search_detail, "%s  ·  about 13 s", v->picture ? "Stops the picture" : scope);
            snprintf(live_detail, sizeof live_detail, "%s  ·  highlights cleanest", v->picture ? "Stops the picture" : "Continuous frequency sweep");
            items[n++] = (tg_ui_item){ .label = sc->n ? "Search again" : "Search band",
                                       .detail = search_detail, .kind = TG_ITEM_ACTION };
            items[n++] = (tg_ui_item){ .label = "Live Spectrum",
                                       .detail = live_detail, .kind = TG_ITEM_ACTION };
            items[n++] = (tg_ui_item){ .label = "Scan scope", .value = scope, .kind = TG_ITEM_CHOICE,
                                       .detail = "Common bands (R F E B A) or all tunable channels" };
            sel = v->srch_sel;
            hint = v->focus == 1 ? "LEFT  tabs   ·   BACK  close" : "BACK  close";
        }
    }

    const tg_ui_screen screen = {
        .tabs = tabs, .ntabs = NTABS, .tab = v->tab, .focus = v->focus,
        .head = { .title = "Analog channels", .note = v->note, .note_failed = v->failed,
                  .status = v->note ? NULL : status },
        .live = live, .nlive = 2, .items = items, .n = n, .sel = sel,
        .hint = hint,
    };
    tg_ui_pane(ui, &screen);
    if (v->tab == TAB_MATRIX) draw_matrix_content(ui, c, sc, v);
    else if (v->tab == TAB_SEARCH && v->live_spec) draw_spectrum_content(ui, v);
    tg_ui_present(ui);
}

static int wait_search(tg_ui *ui, const char *scan_p, const conf_t *c, const scan_t *sc, const list_t *l, view_t *v)
{
    struct stat before;
    if (stat(scan_p, &before) != 0) memset(&before, 0, sizeof before);
    int64_t t0 = tgc_mono_ms();
    v->tab = TAB_SEARCH;
    v->focus = 1;
    v->searching = -1;
    for (;;) {
        int64_t gone = tgc_mono_ms() - t0;
        if ((int)(gone / 1000) != v->searching) {
            v->searching = (int)(gone / 1000);
            draw(ui, c, sc, l, v);
        }
        int k = tg_ui_key(ui, 200);
        if (k == TG_UI_EXIT || k == TG_UI_BACK) { v->searching = -1; return -1; }
        struct stat now;
        if (stat(scan_p, &now) == 0 &&
            (now.st_ino != before.st_ino || now.st_mtime != before.st_mtime ||
             now.st_size != before.st_size)) {
            v->searching = -1;
            return 0;
        }
        if (tgc_mono_ms() - t0 > SEARCH_WAIT_MS) { v->searching = -1; return 1; }
    }
}

/* Returns 0 if sent and saved, 1 if sent but saving conf failed, -1 if command was not sent. */
static int tune_channel(const char *cmd_p, const char *conf_p, int band, int ch, int freq, view_t *v)
{
    char line[48];
    snprintf(line, sizeof line, "set-mode analog band %c ch %d freq %d", ANALOG_BAND_LETTER[band], ch + 1, freq);
    if (cmd_append(cmd_p, line) != 0) {
        v->note = "Not sent";
        v->failed = 1;
        return -1;
    }
    char bstr[2], cstr[8], fstr[16], mstr[4], lstr[4];
    bstr[0] = ANALOG_BAND_LETTER[band]; bstr[1] = 0;
    snprintf(cstr, sizeof cstr, "%d", ch);
    snprintf(fstr, sizeof fstr, "%d", freq);
    snprintf(mstr, sizeof mstr, "1");
    snprintf(lstr, sizeof lstr, "1");
    const kv_t kv[] = {
        { "mode", mstr }, { "band", bstr }, { "channel", cstr },
        { "freq_mhz", fstr }, { "locked", lstr },
    };
    if (conf_write(conf_p, kv, 5) != 0) {
        tgc_log('W', "analog", "%c%d was not saved", ANALOG_BAND_LETTER[band], ch + 1);
        v->note = "Tuned, not saved";
        v->failed = 1;
        return 1;
    }
    tgc_log('I', "analog", "locked %c%d %d MHz", ANALOG_BAND_LETTER[band], ch + 1, freq);
    return 0;
}

static int restore_radio(const char *cmd_p, const char *conf_p, conf_t *c, char *text, size_t text_n, view_t *v)
{
    reload_conf(conf_p, c, text, text_n);
    char line[48];
    if (c->mode)
        snprintf(line, sizeof line, "set-mode analog band %c ch %d freq %d",
                 ANALOG_BAND_LETTER[c->band], c->channel + 1,
                 c->freq ? c->freq : (int)ANALOG_MHZ[c->band][c->channel]);
    else
        snprintf(line, sizeof line, "set-mode digital");
    int sent = -1;
    for (int i = 0; i < 3 && (sent = cmd_append(cmd_p, line)) != 0; i++) tgc_sleep_ms(100);
    if (sent != 0) {
        tgc_log('E', "analog", "the radio was not restored after the search: %s", line);
        v->note = "Radio not restored";
        v->failed = 1;
    }
    return sent;
}

static void toggle_scan_scope(const char *conf_p, conf_t *c, view_t *v)
{
    const int next = c->scan_bands ^ 1;
    const kv_t kv = { "scan_bands", next ? "1" : "0" };
    if (conf_write(conf_p, &kv, 1) == 0) {
        c->scan_bands = next;
    } else {
        v->note = "Scope not saved";
        v->failed = 1;
    }
}

static int stat_changed(const char *path, const struct stat *before)
{
    struct stat now;
    if (stat(path, &now) != 0) return 0;
    return now.st_ino != before->st_ino || now.st_size != before->st_size ||
           now.st_mtim.tv_sec != before->st_mtim.tv_sec || now.st_mtim.tv_nsec != before->st_mtim.tv_nsec;
}

static int status_live_failed(const char *status_p, const struct stat *before, int was_live)
{
    if (!stat_changed(status_p, before)) return 0;
    char buf[512];
    if (tgc_read(status_p, buf, sizeof buf) <= 0) return 0;
    if (kv_int(buf, "live_error", 0)) return 1;
    if (!strncmp(buf, "state=failed\n", 13)) return 2;
    if (was_live && (!strncmp(buf, "state=digital\n", 14) || !strncmp(buf, "state=searched\n", 15))) return 3;
    return 0;
}

/* Live repeat-sweep spectrum inside the Search tab.
 * Returns:
 *   1 if tuned & saved (caller exits),
 *   2 if tune command was accepted but conf save failed (caller stays in Search preserving note),
 *   0 on BACK (caller stops sweep, restores radio immediately, and returns to Search tab),
 *  -1 on EXIT (caller exits app and restores previous mode). */
static int run_live_spectrum(tg_ui *ui, analog_spec_rx_t *rx, const char *dir, const char *status_p,
                             const char *cmd_p, const char *conf_p,
                             uint64_t req_id, const struct stat *status_before,
                             const conf_t *c, const scan_t *sc, const list_t *l, view_t *v, int *searched)
{
    spec_build_table(&v->spec, c->scan_bands);
    v->spec.req_id = req_id;
    v->spec_sel = spec_find_slot(&v->spec, c->band, c->channel, c->freq);
    v->spec_best = -1;
    v->tab = TAB_SEARCH;
    v->focus = 1;
    v->live_spec = 1;
    v->spec_state = SPEC_STATE_STARTING;

    const int64_t start_ms = tgc_mono_ms();
    int64_t last_rx_ms = 0;
    uint32_t last_seq = 0;
    int had_full_sweep = 0;
    analog_spec_t live;

    if (analog_spec_rx_read(rx, &live) && live.req_id == req_id &&
        live.common == c->scan_bands && live.count > 0 &&
        live.ts_ms > 0 && start_ms - live.ts_ms <= SPEC_STALE_MS &&
        (live.cursor >= 0 || live.sweeps > 0)) {
        v->spec = live;
        v->spec_best = spec_cleanest(&v->spec, -1);
        if (v->spec.sweeps > 0) had_full_sweep = 1;
        last_seq = live.seq;
        last_rx_ms = start_ms;
        v->spec_state = SPEC_STATE_LIVE;
    }
    draw(ui, c, sc, l, v);

    int rc = -1;
    for (;;) {
        const int k = tg_ui_key(ui, 100);
        const int64_t now_ms = tgc_mono_ms();
        int dirty = 0;
        if (k == TG_UI_EXIT) { rc = -1; break; }
        if (k == TG_UI_BACK) { rc = 0; break; }
        if (k != TG_UI_NONE) {
            if (v->spec_state == SPEC_STATE_LIVE || v->spec_state == SPEC_STATE_STARTING) {
                v->note = NULL;
                v->failed = 0;
            }
            dirty = 1;
        }
        if (v->spec.count > 0) {
            if (k == TG_UI_LEFT) {
                v->spec_sel = (v->spec_sel + v->spec.count - 1) % v->spec.count;
            } else if (k == TG_UI_RIGHT) {
                v->spec_sel = (v->spec_sel + 1) % v->spec.count;
            } else if (k == TG_UI_UP && v->spec_state == SPEC_STATE_LIVE) {
                if (v->spec_best >= 0 && v->spec_best < v->spec.count) v->spec_sel = v->spec_best;
            } else if (k == TG_UI_OK) {
                if (is_armed(dir)) {
                    v->note = "Refused: O4 armed";
                    v->failed = 1;
                } else {
                    const int b = v->spec.band[v->spec_sel];
                    const int ch = v->spec.ch[v->spec_sel];
                    const int freq = v->spec.freq[v->spec_sel];
                    const int tr = tune_channel(cmd_p, conf_p, b, ch, freq, v);
                    if (tr >= 0) *searched = 0;
                    if (tr == 0) { rc = 1; break; }
                    if (tr == 1) { rc = 2; break; }
                }
            }
        }

        if (analog_spec_rx_read(rx, &live) && live.req_id == req_id &&
            live.common == c->scan_bands && live.count > 0 && live.seq != last_seq &&
            live.ts_ms > 0 && now_ms - live.ts_ms <= SPEC_STALE_MS &&
            (live.cursor >= 0 || live.sweeps > 0)) {
            v->spec = live;
            if (v->spec_sel >= v->spec.count) v->spec_sel = v->spec.count - 1;
            if (v->spec.sweeps > 0) {
                v->spec_best = spec_cleanest(&v->spec, had_full_sweep ? v->spec_best : -1);
                had_full_sweep = 1;
            } else {
                v->spec_best = spec_cleanest(&v->spec, -1);
            }
            last_seq = live.seq;
            last_rx_ms = now_ms;
            if (v->spec_state != SPEC_STATE_LIVE) {
                v->spec_state = SPEC_STATE_LIVE;
                v->note = NULL;
                v->failed = 0;
            }
            dirty = 1;
        }

        const int sf = status_live_failed(status_p, status_before, v->spec_state == SPEC_STATE_LIVE);
        if (sf && v->spec_state != SPEC_STATE_FAILED) {
            v->spec_state = SPEC_STATE_FAILED;
            v->note = sf == 1 ? "Live Spectrum unavailable" : "Live sweep stopped";
            v->failed = 1;
            dirty = 1;
        } else if (v->spec_state == SPEC_STATE_LIVE) {
            const int ts_stale = v->spec.ts_ms > 0 && now_ms - v->spec.ts_ms > SPEC_STALE_MS;
            const int rx_stale = last_rx_ms > 0 && now_ms - last_rx_ms > SPEC_STALE_MS;
            if (ts_stale || rx_stale) {
                v->spec_state = SPEC_STATE_STALE;
                v->note = "Live sweep stopped";
                v->failed = 1;
                dirty = 1;
            }
        } else if (v->spec_state == SPEC_STATE_STARTING && now_ms - start_ms > SPEC_START_MS) {
            v->spec_state = SPEC_STATE_FAILED;
            v->note = "Live sweep timed out";
            v->failed = 1;
            dirty = 1;
        }

        if (dirty) draw(ui, c, sc, l, v);
    }

    analog_spec_rx_close(rx);
    v->live_spec = 0;
    return rc;
}

static void clear_the_plane(const char *dir, const char *status_p)
{
    char p[TGC_PATH_MAX], t[512];
    tgc_join(p, sizeof p, dir, "list.lock");
    int fd = open(p, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    int held = -1;
    for (int i = 0; fd >= 0 && i < 20 && (held = flock(fd, LOCK_EX | LOCK_NB)) != 0; i++) tgc_sleep_ms(10);
    if (held != 0) return;
    for (int i = 0; i < 30; i++) {
        if (tgc_read(status_p, t, sizeof t) < 0 || strncmp(t, "state=viewing", 13)) return;
        tgc_sleep_ms(100);
    }
}

int main(int argc, char **argv)
{
    int entry_search = argc > 1 && !strcmp(argv[1], "--entry-search");
    char dir[TGC_PATH_MAX], conf_p[TGC_PATH_MAX], status_p[TGC_PATH_MAX], scan_p[TGC_PATH_MAX], cmd_p[TGC_PATH_MAX];
    tgc_path(dir, sizeof dir, TG_PATH_ANALOG_DIR);
    tgc_join(conf_p, sizeof conf_p, dir, "analog.conf");
    tgc_join(status_p, sizeof status_p, dir, "analog.status");
    tgc_join(scan_p, sizeof scan_p, dir, "scan-results.txt");
    tgc_join(cmd_p, sizeof cmd_p, dir, "analog.cmd");
    tgc_mkdirs(dir, 0755);

    static char text[16384];
    const int live = tgc_read(status_p, text, sizeof text) >= 0 && kv_int(text, "link", 0);
    clear_the_plane(dir, status_p);
    tg_ui *ui = tg_ui_open_popup("analog");
    if (!ui) return 1;

    conf_t c;
    long n = tgc_read(conf_p, text, sizeof text);
    conf_load(&c, n >= 0 ? text : "");
    status_t st = { .link = live, .armed = is_armed(dir) };
    scan_t sc;
    n = tgc_read(scan_p, text, sizeof text);
    scan_load(&sc, n >= 0 ? text : "");
    struct stat scan_st;
    const long age = stat(scan_p, &scan_st) == 0 ? (long)(time(NULL) - scan_st.st_mtime) : -1;

    list_t list;
    int expanded = 0;
    list_build(&list, &sc, &c, expanded);

    int searched = 0;
    int64_t confirm_until = 0;
    int declined = 0;
    const int picture = c.mode && st.link;
    view_t v = { .searching = -1, .picture = picture, .tab = TAB_MATRIX, .focus = 1 };
    matrix_init_cursor(&c, &v);

    if (entry_search) {
        searched = 1;
        const int wr = wait_search(ui, scan_p, &c, &sc, &list, &v);
        if (wr < 0) {
            declined = 1;
        } else if (wr == 0) {
            n = tgc_read(scan_p, text, sizeof text);
            scan_load(&sc, n >= 0 ? text : "");
            list_build(&list, &sc, &c, expanded);
            v.tab = sc.hits > 0 ? TAB_DETECTED : TAB_MATRIX;
            v.det_sel = 0;
        } else {
            v.tab = TAB_SEARCH;
            v.srch_sel = 0;
            v.note = "Search timed out";
            v.failed = 1;
        }
    } else {
        char setting[8];
        const int enabled = tgc_cfg_get("analog", "search_on_open", setting, sizeof setting) >= 0 && setting[0] == '1';
        if (search_on_open(enabled, &c, picture, st.armed, &sc, age)) {
            char line[24];
            snprintf(line, sizeof line, "search %s", c.scan_bands ? "common" : "all");
            if (cmd_append(cmd_p, line) == 0) {
                searched = 1;
                tgc_log('I', "analog", "search %s on open", c.scan_bands ? "common" : "all");
                const int wr = wait_search(ui, scan_p, &c, &sc, &list, &v);
                if (wr == 0) {
                    n = tgc_read(scan_p, text, sizeof text);
                    scan_load(&sc, n >= 0 ? text : "");
                    list_build(&list, &sc, &c, expanded);
                    v.tab = sc.hits > 0 ? TAB_DETECTED : TAB_MATRIX;
                    v.det_sel = 0;
                } else if (wr > 0) {
                    v.tab = TAB_SEARCH;
                    v.srch_sel = 0;
                    v.note = "Search timed out";
                    v.failed = 1;
                }
            }
        }
    }

    while (!declined) {
        draw(ui, &c, &sc, &list, &v);
        int k = tg_ui_key(ui, -1);
        v.note = NULL;
        v.failed = 0;
        if (k == TG_UI_EXIT || k == TG_UI_BACK) break;

        if (v.focus == 0) {
            /* Left rail navigation */
            if (k == TG_UI_UP) v.tab = (v.tab + NTABS - 1) % NTABS;
            else if (k == TG_UI_DOWN) v.tab = (v.tab + 1) % NTABS;
            else if (k == TG_UI_RIGHT || k == TG_UI_OK) {
                if (v.tab == TAB_DETECTED && list.n == 0 && list.more == 0) {
                    v.note = "No scan hits yet";
                } else {
                    v.focus = 1;
                }
            }
            continue;
        }

        if (v.tab == TAB_MATRIX) {
            if (v.mat_row == -1) {
                /* Top action bar */
                if (k == TG_UI_DOWN) {
                    v.mat_row = 0;
                    matrix_snap_tunable(v.page, &v.mat_row, &v.mat_col);
                } else if (k == TG_UI_LEFT) {
                    if (v.mat_top > 0) v.mat_top = 0;
                    else v.focus = 0;
                } else if (k == TG_UI_RIGHT) {
                    if (v.mat_top == 0) v.mat_top = 1;
                    else v.page ^= 1;
                } else if (k == TG_UI_OK) {
                    if (v.mat_top == 1) {
                        v.page ^= 1;
                    } else {
                        if (!(c.mode || c.locked)) {
                            v.tab = TAB_SEARCH;
                            v.srch_sel = SRCH_ONE_SHOT;
                            continue;
                        }
                        const int tb = c.band, tc = c.channel;
                        const int tf = c.freq ? c.freq : (int)ANALOG_MHZ[tb][tc];
                        reload_conf(conf_p, &c, text, sizeof text);
                        st.armed = is_armed(dir);
                        if (st.armed) { v.note = "Refused: O4 armed"; v.failed = 1; continue; }
                        const int tr = tune_channel(cmd_p, conf_p, tb, tc, tf, &v);
                        if (tr >= 0) searched = 0;
                        if (tr == 0) {
                            tg_ui_close(ui);
                            return 0;
                        }
                    }
                }
            } else {
                /* 5x8 Band x Channel grid */
                if (k == TG_UI_UP) {
                    if (v.mat_row == 0) { v.mat_row = -1; v.mat_top = v.mat_col >= 5 ? 1 : 0; }
                    else {
                        for (int r = v.mat_row - 1; r >= 0; r--) {
                            v.mat_row = r;
                            matrix_snap_tunable(v.page, &v.mat_row, &v.mat_col);
                            break;
                        }
                    }
                } else if (k == TG_UI_DOWN) {
                    if (v.mat_row < 4) {
                        v.mat_row++;
                        matrix_snap_tunable(v.page, &v.mat_row, &v.mat_col);
                    }
                } else if (k == TG_UI_LEFT) {
                    int found = -1;
                    for (int col = v.mat_col - 1; col >= 0; col--)
                        if (analog_tunable(PAGE_BANDS[v.page][v.mat_row], col)) { found = col; break; }
                    if (found >= 0) v.mat_col = found;
                    else v.focus = 0;   /* left edge enters the rail */
                } else if (k == TG_UI_RIGHT) {
                    for (int col = v.mat_col + 1; col < 8; col++)
                        if (analog_tunable(PAGE_BANDS[v.page][v.mat_row], col)) { v.mat_col = col; break; }
                } else if (k == TG_UI_OK) {
                    reload_conf(conf_p, &c, text, sizeof text);
                    st.armed = is_armed(dir);
                    if (st.armed) { v.note = "Refused: O4 armed"; v.failed = 1; continue; }
                    const int b = PAGE_BANDS[v.page][v.mat_row], ch = v.mat_col;
                    if (!analog_tunable(b, ch)) { v.note = "Out of radio range"; v.failed = 1; continue; }
                    const int tr = tune_channel(cmd_p, conf_p, b, ch, ANALOG_MHZ[b][ch], &v);
                    if (tr >= 0) searched = 0;
                    if (tr == 0) {
                        tg_ui_close(ui);
                        return 0;
                    }
                }
            }
        } else if (v.tab == TAB_DETECTED) {
            const int total = list.n + (list.more ? 1 : 0);
            if (k == TG_UI_LEFT) v.focus = 0;
            else if (k == TG_UI_UP && total > 0) v.det_sel = (v.det_sel + total - 1) % total;
            else if (k == TG_UI_DOWN && total > 0) v.det_sel = (v.det_sel + 1) % total;
            else if (k == TG_UI_OK && total > 0) {
                if (v.det_sel >= list.n) {
                    expanded = 1;
                    list_build(&list, &sc, &c, expanded);
                } else {
                    reload_conf(conf_p, &c, text, sizeof text);
                    st.armed = is_armed(dir);
                    if (st.armed) { v.note = "Refused: O4 armed"; v.failed = 1; continue; }
                    const ent_t *e = &list.row[v.det_sel];
                    const int tr = tune_channel(cmd_p, conf_p, e->band, e->ch, e->freq, &v);
                    if (tr >= 0) searched = 0;
                    if (tr == 0) {
                        tg_ui_close(ui);
                        return 0;
                    }
                }
            }
        } else if (v.tab == TAB_SEARCH) {
            if (k == TG_UI_LEFT) {
                if (v.srch_sel == SRCH_SCOPE) toggle_scan_scope(conf_p, &c, &v);
                else v.focus = 0;
            } else if (k == TG_UI_RIGHT && v.srch_sel == SRCH_SCOPE) {
                toggle_scan_scope(conf_p, &c, &v);
            } else if (k == TG_UI_UP) {
                v.srch_sel = (v.srch_sel + SRCH_ITEMS - 1) % SRCH_ITEMS;
            } else if (k == TG_UI_DOWN) {
                v.srch_sel = (v.srch_sel + 1) % SRCH_ITEMS;
            } else if (k == TG_UI_OK) {
                if (v.srch_sel == SRCH_SCOPE) {
                    toggle_scan_scope(conf_p, &c, &v);
                } else {
                    reload_conf(conf_p, &c, text, sizeof text);
                    st.armed = is_armed(dir);
                    if (st.armed) { v.note = "Refused: O4 armed"; v.failed = 1; continue; }
                    int64_t now = tgc_mono_ms();
                    if (c.mode && st.link && confirm_until < now) {
                        confirm_until = now + CONFIRM_MS;
                        v.note = "On air: OK again";
                        continue;
                    }
                    confirm_until = 0;
                    const char *what = c.scan_bands ? "common" : "all";
                    if (v.srch_sel == SRCH_LIVE) {
                        static uint32_t live_seq;
                        uint64_t req_id = ((uint64_t)(uint32_t)getpid() << 32) ^
                                          ((uint64_t)tgc_mono_ms() * 2654435761ull) ^ ++live_seq;
                        if (!req_id) req_id = 1;
                        analog_spec_rx_t rx;
                        if (analog_spec_rx_open(&rx, dir, req_id) != 0) {
                            v.note = "Live Spectrum unavailable";
                            v.failed = 1;
                            continue;
                        }
                        struct stat status_before;
                        if (stat(status_p, &status_before) != 0) memset(&status_before, 0, sizeof status_before);
                        char line[64];
                        snprintf(line, sizeof line, "search live %s %llx", what, (unsigned long long)req_id);
                        if (cmd_append(cmd_p, line) == 0) {
                            searched = 1;
                            tgc_log('I', "analog", "search live %s requested", what);
                            const int lr = run_live_spectrum(ui, &rx, dir, status_p, cmd_p, conf_p, req_id, &status_before,
                                                             &c, &sc, &list, &v, &searched);
                            if (lr == 1) {
                                tg_ui_close(ui);
                                return 0;
                            }
                            if (lr == 2) continue;
                            if (lr == 0) {
                                /* BACK stopped the live sweep: restore the radio right away and stay on Search tab. */
                                v.tab = TAB_SEARCH;
                                v.srch_sel = SRCH_LIVE;
                                v.focus = 1;
                                v.note = NULL;
                                v.failed = 0;
                                if (searched && restore_radio(cmd_p, conf_p, &c, text, sizeof text, &v) == 0)
                                    searched = 0;
                                continue;
                            }
                            break;
                        } else {
                            analog_spec_rx_close(&rx);
                            v.note = "Not sent";
                            v.failed = 1;
                        }
                    } else {
                        char line[24];
                        snprintf(line, sizeof line, "search %s", what);
                        if (cmd_append(cmd_p, line) == 0) {
                            searched = 1;
                            tgc_log('I', "analog", "search %s requested", what);
                            const int wr = wait_search(ui, scan_p, &c, &sc, &list, &v);
                            if (wr < 0) break;
                            if (wr == 0) {
                                n = tgc_read(scan_p, text, sizeof text);
                                scan_load(&sc, n >= 0 ? text : "");
                                list_build(&list, &sc, &c, expanded);
                                v.tab = sc.hits > 0 ? TAB_DETECTED : TAB_MATRIX;
                                v.det_sel = 0;
                                tgc_log('I', "analog", "search done: %d channels, %d hits", sc.n, sc.hits);
                            } else {
                                v.tab = TAB_SEARCH;
                                v.srch_sel = SRCH_ONE_SHOT;
                                v.note = "Search timed out";
                                v.failed = 1;
                                tgc_log('W', "analog", "search timed out");
                            }
                        } else {
                            v.note = "Not sent";
                            v.failed = 1;
                        }
                    }
                }
            }
        }
    }

    if (searched) {
        if (restore_radio(cmd_p, conf_p, &c, text, sizeof text, &v) != 0) {
            draw(ui, &c, &sc, &list, &v);
            tg_ui_key(ui, 3000);
        }
    }
    tg_ui_close(ui);
    return 0;
}
