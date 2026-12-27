/*
 * quickbar — the analog quick bar: the joystick pushed up over the picture (view/quickkey.c) opens it at
 * the foot of the screen, where DJI's camera settings bar opens over an O4 picture, and in its style: a row
 * of tiles, a caption over a value.
 *
 *   Search    OK: a new search of the band and the channel list (channels.c), as the list's own Search;
 *             while a picture is on air it needs a second OK within CONFIRM_MS, as in the list
 *   Picture   OK: brightness, contrast and colour, a page in the bar's place (adjust.c)
 *   Band      Up/Down: the band letter
 *   Channel   Up/Down: the channel number
 *   ---
 *   Frequency what band and channel give (shown only); "OK TO TUNE" over it while they are not tuned
 *   Signal    the picture's level, its sync and NTSC/PAL, from analog.status (shown only)
 *
 * Left/Right move between the first four. Up/Down only choose: nothing is tuned until OK on Band or
 * Channel. Only channels the radio takes (RADIO_MIN..RADIO_MAX, as view/service.c) are offered: a
 * band without any is skipped, and so is a channel outside it. Back closes without tuning; so does
 * IDLE_MS without a key. Everything goes through
 * the same files as the channel list (channels.c has the formats): a "set-mode analog" line in analog.cmd
 * and the channel in analog.conf; an armed O4 aircraft refuses.
 *
 * It is a popup of core.display: the stock UI draws it over itself, the picture stays live around and
 * under it, and the buttons are the bar's while it is up.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "tg_ui.h"
#include "adjust_draw.h"
#include "tg_request.h"
#include "files_lock.h"
#include "tgc.h"

#define CONFIRM_MS 5000
#define IDLE_MS 10000
#define RADIO_MIN 5470                  /* the receiver's range: view/service.c refuses the rest */
#define RADIO_MAX 5969
#define POLL_MS 250
#define CHANNELS_ENTRY "analog.0"   /* mod.json's first menu entry: Analog Channel */

/* As in view/scan.c */
#define NBANDS 11
static const char LETTER[NBANDS + 1] = "ABEFRLDUOHX";
static const unsigned short MHZ[NBANDS][8] = {
    { 5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725 },
    { 5733, 5752, 5771, 5790, 5809, 5828, 5847, 5866 },
    { 5705, 5685, 5665, 5645, 5885, 5905, 5925, 5945 },
    { 5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880 },
    { 5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917 },
    { 5333, 5373, 5413, 5453, 5493, 5533, 5573, 5613 },
    { 5362, 5399, 5436, 5473, 5510, 5547, 5584, 5621 },
    { 5325, 5348, 5371, 5394, 5417, 5440, 5463, 5486 },
    { 5474, 5492, 5510, 5528, 5546, 5564, 5582, 5600 },
    { 5653, 5703, 5753, 5803, 5853, 5903, 5953, 6003 },
    { 4990, 5020, 5050, 5080, 5110, 5140, 5170, 5200 },
};

static int tunable(int b, int c) { return MHZ[b][c] >= RADIO_MIN && MHZ[b][c] <= RADIO_MAX; }

static int band_usable(int b)
{
    for (int c = 0; c < 8; c++) if (tunable(b, c)) return 1;
    return 0;
}

/* the next tunable channel of the band in that direction, wrapping; c itself if none */
static int channel_step(int b, int c, int dir)
{
    for (int i = 1; i <= 8; i++) {
        const int n = ((c + dir * i) % 8 + 8) % 8;
        if (tunable(b, n)) return n;
    }
    return c;
}

/* the next band with a tunable channel; the channel kept where the radio takes it, else the nearest one */
static void band_step(int *b, int *c, int dir)
{
    int nb = *b;
    for (int i = 1; i <= NBANDS; i++) {
        nb = ((*b + dir * i) % NBANDS + NBANDS) % NBANDS;
        if (band_usable(nb)) break;
    }
    *b = nb;
    for (int d = 0; d < 8 && !tunable(nb, *c); d++) {
        if (*c - d >= 0 && tunable(nb, *c - d)) { *c -= d; break; }
        if (*c + d < 8 && tunable(nb, *c + d)) { *c += d; break; }
    }
}

/* ---- the bar's place and look --------------------------------------------- */

#define TILES 6
#define TILE_W 210
#define TILE_H 132
#define GAP 14
#define SEP 34                          /* between what is chosen and what is shown */
#define PAD 18
/* the unit and the signal's bars stand on the digits' baseline (measured on the host render) */
#define UNIT_LIFT 12
#define BARS_LIFT 35
#define VALUE_DROP 10                   /* the values a little below the middle: the caption is above them */
#define BAR_W (TILES * TILE_W + (TILES - 1) * GAP + SEP + 2 * PAD)
#define BAR_H (TILE_H + 2 * PAD)
#define BAR_X ((TG_UI_W - BAR_W) / 2)
#define BAR_Y (TG_UI_H - BAR_H - 36)
/* the popup: room for the bar and its page, which stand on the same line; what is not drawn on is not seen */
#define POP_Y AD_Y
#define POP_H (BAR_Y + BAR_H - POP_Y)
_Static_assert(AD_Y <= BAR_Y && AD_Y + AD_H <= BAR_Y + BAR_H && AD_X >= BAR_X && AD_X + AD_W <= BAR_X + BAR_W, "the adjuster's bar");

#define C_BAR      0xd8101214u
#define C_BAR_EDGE 0x40ffffffu
#define C_TILE     0xff1c1f23u
#define C_TILE_ON  0xff2c3137u
#define C_FOCUS    0xffffffffu
#define C_CAPTION  0xff8e969du
#define C_VALUE    0xffffffffu
#define C_DIM      0xff5d656cu
#define C_PENDING  0xffffb020u
#define C_GOOD     0xff3ec46du

enum { T_SEARCH, T_PICTURE, T_BAND, T_CHANNEL, T_FREQ, T_SIGNAL };

typedef struct {
    int band, channel;             /* what Band and Channel show */
    int tuned_band, tuned_channel; /* what the radio is on */
    int link, video, sync, signal_db, has_status;
    char standard[8];
    int armed;
} state_t;

/* ---- files ------------------------------------------------------------------ */

static char g_dir[TGC_PATH_MAX], g_conf[TGC_PATH_MAX], g_status[TGC_PATH_MAX], g_cmd[TGC_PATH_MAX];

static const char *kv_find(const char *text, const char *key)
{
    size_t n = strlen(key);
    for (const char *p = text; p && *p;) {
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

static void load_conf(state_t *s)
{
    static char t[16384];
    if (tgc_read(g_conf, t, sizeof t) < 0) t[0] = 0;
    const char *b = kv_find(t, "band");
    s->band = 4;   /* R */
    if (b) for (int i = 0; i < NBANDS; i++) if (LETTER[i] == *b) { s->band = i; break; }
    s->channel = kv_int(t, "channel", 0);
    if (s->channel < 0 || s->channel > 7) s->channel = 0;
    s->tuned_band = s->band;
    s->tuned_channel = s->channel;
}

static void load_status(state_t *s)
{
    char t[512];
    s->has_status = tgc_read(g_status, t, sizeof t) >= 0 && !strncmp(t, "state=viewing", 13);
    if (!s->has_status) { s->link = s->video = 0; return; }
    s->link = kv_int(t, "link", 0);
    s->video = kv_int(t, "video", 0);
    s->sync = kv_int(t, "sync", 0);
    s->signal_db = kv_int(t, "signal_db", -120);
    const char *st = kv_find(t, "standard");
    snprintf(s->standard, sizeof s->standard, "%.*s", st ? (int)strcspn(st, "\n") : 0, st ? st : "");
    char p[TGC_PATH_MAX];
    s->armed = access(tgc_join(p, sizeof p, g_dir, FILES_FLYING), F_OK) == 0;
}

/* The channel list's conf_write, for the keys of a tune: all or nothing */
static int conf_tuned(int band, int channel)
{
    static char cur[16384], out[16384 + 256];
    char b[2] = { LETTER[band], 0 }, ch[8], fr[16];
    snprintf(ch, sizeof ch, "%d", channel);
    snprintf(fr, sizeof fr, "%d", MHZ[band][channel]);
    const struct { const char *k, *v; } kv[] = {
        { "mode", "1" }, { "band", b }, { "channel", ch }, { "freq_mhz", fr }, { "locked", "1" },
    };
    enum { NKV = sizeof kv / sizeof kv[0] };
    int done[NKV] = { 0 };
    const int lock = files_lock(g_conf);
    if (lock < 0) return -1;
    const long n = tgc_read(g_conf, cur, sizeof cur);
    if (n < 0) cur[0] = 0;
    int ok = n < 0 ? files_missing(g_conf) : n < (long)sizeof cur - 1;
    size_t o = 0;
    for (const char *p = cur; ok && p && *p;) {
        const char *eol = strchr(p, '\n');
        size_t len = eol ? (size_t)(eol - p) : strlen(p);
        int set = -1;
        for (int i = 0; i < NKV && set < 0; i++) {
            size_t kl = strlen(kv[i].k);
            if (!done[i] && len > kl && !memcmp(p, kv[i].k, kl) && p[kl] == '=') set = i;
        }
        const int k = set >= 0 ? snprintf(out + o, sizeof out - o, "%s=%s\n", kv[set].k, kv[set].v)
                               : snprintf(out + o, sizeof out - o, "%.*s\n", (int)len, p);
        if (set >= 0) done[set] = 1;
        if (k < 0 || (size_t)k >= sizeof out - o) ok = 0;
        else o += (size_t)k;
        p = eol ? eol + 1 : NULL;
    }
    for (int i = 0; ok && i < NKV; i++) if (!done[i]) {
        const int k = snprintf(out + o, sizeof out - o, "%s=%s\n", kv[i].k, kv[i].v);
        if (k < 0 || (size_t)k >= sizeof out - o) ok = 0;
        else o += (size_t)k;
    }
    ok = ok && tgc_write_atomic(g_conf, out, o, 0644) == 0;
    close(lock);
    return ok ? 0 : -1;
}

/* 0 tuned, -1 not sent, -2 refused (armed), -3 out of the radio's range (never sent, never saved) */
static int tune(const state_t *s)
{
    char p[TGC_PATH_MAX], line[64];
    if (!tunable(s->band, s->channel)) return -3;
    if (access(tgc_join(p, sizeof p, g_dir, FILES_FLYING), F_OK) == 0) return -2;
    snprintf(line, sizeof line, "set-mode analog band %c ch %d freq %d", LETTER[s->band], s->channel + 1,
             MHZ[s->band][s->channel]);
    if (cmd_append(g_cmd, line) != 0) return -1;
    if (conf_tuned(s->band, s->channel) != 0)
        tgc_log('W', "analog", "quickbar: %c%d tuned, not saved", LETTER[s->band], s->channel + 1);
    tgc_log('I', "analog", "quickbar: %c%d %d MHz", LETTER[s->band], s->channel + 1, MHZ[s->band][s->channel]);
    return 0;
}

/* A new search, then the channel list waits it out and shows it (as the Select Aircraft entry does) */
static int search(void)
{
    char p[TGC_PATH_MAX], conf[16384], prefix[TGC_PATH_MAX], path[TG_REQUEST_PATH];
    if (access(tgc_join(p, sizeof p, g_dir, FILES_FLYING), F_OK) == 0) return -2;
    if (tgc_read(g_conf, conf, sizeof conf) < 0) conf[0] = 0;
    const char *line = kv_int(conf, "scan_bands", 0) ? "search common" : "search all";
    static const char req[] = CHANNELS_ENTRY " --entry-search\n";
    tgc_join(prefix, sizeof prefix, TG_PATH_RUN, TG_FILE_LAUNCH);
    if (cmd_append(g_cmd, line) != 0 ||
        tg_request_put(prefix, "quickbar", req, sizeof req - 1, path, sizeof path) != 0) return -1;
    tgc_log('I', "analog", "quickbar: %s + the list", line);
    return 0;
}

/* ---- drawing ------------------------------------------------------------------ */

/* a small filled triangle, pointing up (dir -1) or down (1), centred on cx with its flat side at y */
static void triangle(tg_ui *ui, int cx, int y, int size, int dir, uint32_t argb)
{
    uint32_t *px = tg_ui_pixels(ui);
    for (int r = 0; r < size; r++) {
        int half = size - r, yy = y + dir * r;
        for (int x = cx - half; x <= cx + half; x++) px[(size_t)yy * TG_UI_W + x] = argb;
    }
}

static void bars(tg_ui *ui, int x, int y, int level, uint32_t on)
{
    for (int i = 0; i < 5; i++) {
        int h = 8 + i * 6;
        tg_ui_rect(ui, x + i * 9, y - h, 6, h, 2, i < level ? on : C_DIM);
    }
}

static int tile_x(int i) { return BAR_X + PAD + i * (TILE_W + GAP) + (i >= T_FREQ ? SEP : 0); }

static void tile(tg_ui *ui, int i, int focused, const char *caption, const char *value, const char *unit,
                 uint32_t value_color, int arrows, int shift, uint32_t fill)
{
    const int x = tile_x(i), y = BAR_Y + PAD;
    tg_ui_rect(ui, x, y, TILE_W, TILE_H, 18, fill ? fill : focused ? C_TILE_ON : C_TILE);
    if (focused) tg_ui_outline(ui, x, y, TILE_W, TILE_H, 18, 3, C_FOCUS);
    const int cw = tg_ui_text_width(ui, TG_FONT_SMALL, caption);
    tg_ui_text(ui, TG_FONT_SMALL, x + (TILE_W - cw) / 2, y + 14, caption, C_CAPTION);
    const int vw = tg_ui_text_width(ui, TG_FONT_TITLE, value);
    const int uw = unit ? tg_ui_text_width(ui, TG_FONT_SMALL, unit) + 8 : 0;
    const int vh = tg_ui_line_height(ui, TG_FONT_TITLE);
    const int vx = x + shift + (TILE_W - shift - vw - uw) / 2, vy = y + 16 + (TILE_H - 16 - vh) / 2 + VALUE_DROP;
    tg_ui_text(ui, TG_FONT_TITLE, vx, vy, value, value_color);
    if (unit) tg_ui_text(ui, TG_FONT_SMALL, vx + vw + 8, vy + vh - tg_ui_line_height(ui, TG_FONT_SMALL) - UNIT_LIFT, unit, C_CAPTION);
    if (arrows) {
        const int cx = x + TILE_W - 26;
        triangle(ui, cx, y + TILE_H / 2 - 10 + VALUE_DROP, 9, -1, C_VALUE);
        triangle(ui, cx, y + TILE_H / 2 + 10 + VALUE_DROP, 9, 1, C_VALUE);
    }
}

/* All of the popup as it was before anything was on it */
static void wipe(tg_ui *ui)
{
    uint32_t *px = tg_ui_pixels(ui);
    for (int y = POP_Y; y < POP_Y + POP_H; y++) memset(px + (size_t)y * TG_UI_W + BAR_X, 0, BAR_W * 4);
}

static void draw(tg_ui *ui, const state_t *s, int focus, const char *search_note, const char *apply_note)
{
    wipe(ui);
    tg_ui_rect(ui, BAR_X, BAR_Y, BAR_W, BAR_H, 28, C_BAR);
    tg_ui_outline(ui, BAR_X, BAR_Y, BAR_W, BAR_H, 28, 1, C_BAR_EDGE);
    const int sep = tile_x(T_FREQ) - SEP / 2 - GAP / 2;
    tg_ui_rect(ui, sep - 1, BAR_Y + PAD + 18, 2, TILE_H - 36, 1, C_BAR_EDGE);

    const int pending = s->band != s->tuned_band || s->channel != s->tuned_channel;
    char band[4], ch[4], fr[8];
    snprintf(band, sizeof band, "%c", LETTER[s->band]);
    snprintf(ch, sizeof ch, "%d", s->channel + 1);
    snprintf(fr, sizeof fr, "%d", MHZ[s->band][s->channel]);
    tile(ui, T_SEARCH, focus == T_SEARCH, "SEARCH", search_note ? search_note : "Scan", NULL,
         search_note ? C_PENDING : C_VALUE, 0, 0, 0);
    tile(ui, T_PICTURE, focus == T_PICTURE, "PICTURE", "Adjust", NULL, C_VALUE, 0, 0, 0);
    tile(ui, T_BAND, focus == T_BAND, "BAND", band, NULL, pending ? C_PENDING : C_VALUE, focus == T_BAND, 0, 0);
    tile(ui, T_CHANNEL, focus == T_CHANNEL, "CHANNEL", ch, NULL, pending ? C_PENDING : C_VALUE, focus == T_CHANNEL, 0, 0);
    /* what OK would tune, or what the last OK did */
    if (apply_note) tile(ui, T_FREQ, 0, "FREQUENCY", apply_note, NULL, C_PENDING, 0, 0, 0);
    else tile(ui, T_FREQ, 0, pending ? "OK TO TUNE" : "FREQUENCY", fr, "MHz", pending ? C_PENDING : C_VALUE, 0, 0, 0);
    /* the signal: its level, and green with a picture, amber with a carrier only */
    char sig[16], cap[32];
    const uint32_t col = s->video ? C_GOOD : s->link ? C_PENDING : C_DIM;
    if (s->has_status && s->link) snprintf(sig, sizeof sig, "%d", s->signal_db);
    else snprintf(sig, sizeof sig, "--");
    snprintf(cap, sizeof cap, s->has_status && s->link && s->standard[0] ? "SIGNAL · %s" : "SIGNAL", s->standard);
    tile(ui, T_SIGNAL, 0, cap, sig, s->has_status && s->link ? "dB" : NULL, s->link ? C_VALUE : C_DIM, 0, 56, 0);
    const int level = !s->link ? 0 : s->sync >= 90 ? 5 : s->sync >= 70 ? 4 : s->sync >= 45 ? 3 : s->sync >= 20 ? 2 : 1;
    bars(ui, tile_x(T_SIGNAL) + 16, BAR_Y + PAD + TILE_H - BARS_LIFT, level, col);
    tg_ui_present(ui);
}

/* ---- the bar ------------------------------------------------------------------ */

int main(void)
{
    tgc_path(g_dir, sizeof g_dir, TG_PATH_ANALOG_DIR);
    tgc_join(g_conf, sizeof g_conf, g_dir, "analog.conf");
    tgc_join(g_status, sizeof g_status, g_dir, "analog.status");
    tgc_join(g_cmd, sizeof g_cmd, g_dir, "analog.cmd");

    tg_ui *ui = tg_ui_open_popup_at("analog", BAR_X, POP_Y, BAR_W, POP_H);
    if (!ui) return 1;
    tg_ui_key_sounds(ui);
    tg_ui_key_sound(ui, TG_UI_UP);      /* the push that opened the bar */
    state_t s = { 0 };
    load_conf(&s);
    load_status(&s);
    if (!tunable(s.band, s.channel))     /* an old conf: offer one the radio takes */
        band_step(&s.band, &s.channel, band_usable(s.band) ? 0 : 1);
    int focus = T_BAND;
    int64_t last_key = tgc_mono_ms(), search_armed = 0;
    const char *search_note = NULL, *apply_note = NULL;
    draw(ui, &s, focus, search_note, apply_note);

    for (;;) {
        const int k = tg_ui_key(ui, POLL_MS);
        const int64_t now = tgc_mono_ms();
        if (k == TG_UI_EXIT || k == TG_UI_BACK) break;
        if (k != TG_UI_NONE) {
            last_key = now;
            apply_note = NULL;
            if (k != TG_UI_OK || focus != T_SEARCH) { search_note = NULL; search_armed = 0; }
        }
        if (search_armed && now - search_armed > CONFIRM_MS) { search_armed = 0; search_note = NULL; }
        int close_after = 0;
        switch (k) {
        case TG_UI_LEFT: if (focus > T_SEARCH) focus--; break;
        case TG_UI_RIGHT: if (focus < T_CHANNEL) focus++; break;
        case TG_UI_UP:
        case TG_UI_DOWN: {
            const int dir = k == TG_UI_UP ? 1 : -1;
            if (focus == T_BAND) band_step(&s.band, &s.channel, dir);
            else if (focus == T_CHANNEL) s.channel = channel_step(s.band, s.channel, dir);
            break;
        }
        case TG_UI_OK:
            if (focus == T_SEARCH) {
                /* a search takes the picture away for about 13 s: on air, only on a second OK */
                if ((s.link || s.video) && !search_armed) { search_armed = now; search_note = "OK?"; break; }
                const int r = search();
                if (r == 0) close_after = 1;
                else { search_note = r == -2 ? "Armed" : "Failed"; search_armed = 0; }
            } else if (focus == T_PICTURE) {
                wipe(ui);
                adjust_page(ui);
                close_after = 1;
            } else if (s.band != s.tuned_band || s.channel != s.tuned_channel) {
                const int r = tune(&s);
                if (r == 0) { s.tuned_band = s.band; s.tuned_channel = s.channel; }
                else apply_note = r == -2 ? "Armed" : r == -3 ? "Range" : "Failed";
            }
            break;
        }
        if (close_after) break;
        if (now - last_key > IDLE_MS) break;
        load_status(&s);
        draw(ui, &s, focus, search_note, apply_note);
    }
    tg_ui_close(ui);
    adjust_finish();
    return 0;
}
