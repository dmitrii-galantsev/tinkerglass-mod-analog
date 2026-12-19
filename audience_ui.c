/*
 * audience: the grid of channels, a full-screen tg_ui app.
 *
 * The radio belongs to the audience child (view/audience.c); this app only shows what it
 * publishes on run/analog/audience.sock (one memfd of tiles, text lines back) and appends
 * `audience start` / `audience stop` to analog.cmd, as channels.c appends `search`. It never
 * touches the radio or analog.conf. Layout, tile ring and control lines: the audience contract.
 *
 * The grid is an opaque full-screen overlay drawn by core.display over the video plane
 * (tg_ui_open_overlay), as the channel list's popup is, so it needs no plane and no display
 * memory while the picture winds down; the open is still retried while the console's own popup
 * closes. The start command goes first, as for the channel list's search.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "tg_ui.h"
#include "files_lock.h"
#include "tgc.h"

/* ---- the contract's tile ring ------------------------------------------------ */

/* The child's own header: one definition of the ring, with its 64-byte structs asserted there. */
#include "view/audtile.h"

#define AUD_SOCKET "audience.sock"
#define AUD_CMD_START "audience start"
#define AUD_CMD_STOP "audience stop"
#define AUD_LINE_STOP "stop\n"
#define AUD_WAIT_MS 15000
#define AUD_OPEN_MS 10000

/* ---- geometry ------------------------------------------------------------------ */

#define FOOTER_H 70
#define GAP 24
#define HALO 8                     /* the selection outline lies inside this margin round a tile */

typedef struct { int x, y, w, h; } aud_rect_t;

/* Tiles 1..2: one row of 800x600. 3: one 960x720 and two 464x348 beside it, no empty corner. 4: 2x2 of 640x480,
 * the largest 2x that leaves the footer room (2x2 of 800x600 is 1224 high). 5..8: 4x2 of 440x330. The set is
 * centred above the footer. */
static int aud_cols(int tiles) { return tiles <= 4 ? 2 : 4; }

static int aud_layout3(aud_rect_t r[AUD_TILES_MAX])
{
    const int gw = 960 + GAP + 464, x0 = (TG_UI_W - gw) / 2, y0 = (TG_UI_H - FOOTER_H - 720) / 2;
    r[0] = (aud_rect_t){ x0, y0, 960, 720 };
    r[1] = (aud_rect_t){ x0 + 960 + GAP, y0, 464, 348 };
    r[2] = (aud_rect_t){ x0 + 960 + GAP, y0 + 348 + GAP, 464, 348 };
    return 3;
}

static int aud_layout(int tiles, aud_rect_t r[AUD_TILES_MAX])
{
    if (tiles < 1) tiles = 1;
    if (tiles > AUD_TILES_MAX) tiles = AUD_TILES_MAX;
    if (tiles == 3) return aud_layout3(r);
    const int cols = aud_cols(tiles), rows = (tiles + cols - 1) / cols;
    const int w = tiles <= 2 ? 800 : tiles <= 4 ? 640 : 440;
    const int h = tiles <= 2 ? 600 : tiles <= 4 ? 480 : 330;
    const int used = tiles < cols ? tiles : cols;
    const int gw = used * w + (used - 1) * GAP, gh = rows * h + (rows - 1) * GAP;
    const int x0 = (TG_UI_W - gw) / 2, y0 = (TG_UI_H - FOOTER_H - gh) / 2;
    for (int i = 0; i < tiles; i++)
        r[i] = (aud_rect_t){ x0 + (i % cols) * (w + GAP), y0 + (i / cols) * (h + GAP), w, h };
    return tiles;
}

/* The grid's neighbour, wrapping inside a row and inside a column; a shorter last row takes the
 * nearest tile of its own. */
static int aud_move(int sel, int tiles, int key)
{
    if (tiles < 1) return 0;
    if (sel < 0 || sel >= tiles) sel = 0;
    if (tiles == 3) {                           /* the big one, and the two beside it */
        if (key == TG_UI_LEFT || key == TG_UI_RIGHT) return sel == 0 ? 1 : 0;
        return sel == 0 ? 0 : key == TG_UI_UP || key == TG_UI_DOWN ? 3 - sel : sel;
    }
    const int cols = aud_cols(tiles), rows = (tiles + cols - 1) / cols;
    int row = sel / cols, col = sel % cols;
    int len = tiles - row * cols < cols ? tiles - row * cols : cols;
    if (key == TG_UI_LEFT) col = (col + len - 1) % len;
    else if (key == TG_UI_RIGHT) col = (col + 1) % len;
    else if (key == TG_UI_UP || key == TG_UI_DOWN) {
        row = key == TG_UI_UP ? (row + rows - 1) % rows : (row + 1) % rows;
        len = tiles - row * cols < cols ? tiles - row * cols : cols;
        if (col >= len) col = len - 1;
    }
    return row * cols + col;
}

/* Keys pressed before the grid exists ("Starting") wait here and are acted on, in order, once it is up. */
enum { KEYQ_MAX = 8 };
typedef struct { int k[KEYQ_MAX], n; } keyq_t;

/* The key to act on now, given the one just read: none while the grid is not up (the key is kept), else the oldest kept
 * key (the new one goes behind it), else the new one. A full queue drops the new key. */
static int keyq_next(keyq_t *q, int key, int ready)
{
    if (key != TG_UI_NONE && (!ready || q->n) && q->n < KEYQ_MAX) q->k[q->n++] = key;
    if (!ready || !q->n) return ready ? key : TG_UI_NONE;
    const int out = q->k[0];
    memmove(q->k, q->k + 1, (size_t)--q->n * sizeof *q->k);
    return out;
}

/* ---- control lines ------------------------------------------------------------------ */

enum { ACT_NONE = 0, ACT_MOVE, ACT_PICK, ACT_STOP };

static int aud_line(char *out, size_t n, const char *verb, int slot)
{
    return snprintf(out, n, "%s %d\n", verb, slot);
}

/* What a key does: the selection it leads to and the line for the child (empty when none). */
static int aud_on_key(int key, int *sel, int tiles, char *line, size_t n)
{
    line[0] = 0;
    switch (key) {
    case TG_UI_UP: case TG_UI_DOWN: case TG_UI_LEFT: case TG_UI_RIGHT: {
        const int next = aud_move(*sel, tiles, key);
        if (next == *sel) return ACT_NONE;
        *sel = next;
        aud_line(line, n, "sel", next);
        return ACT_MOVE;
    }
    case TG_UI_OK:
        aud_line(line, n, "pick", *sel);
        return ACT_PICK;
    case TG_UI_BACK: case TG_UI_EXIT:
        snprintf(line, n, "%s", AUD_LINE_STOP);
        return ACT_STOP;
    }
    return ACT_NONE;
}

/* ---- tiles ------------------------------------------------------------------------ */

typedef struct {
    uint32_t seq;
    uint8_t band, ch, state, standard;
    uint16_t mhz;
    int8_t dbm;
    uint64_t pts_us;
    uint8_t nv12[AUD_TILE_BYTES];
} aud_copy_t;

/* A whole tile, or nothing: 1 copied, 0 never written, mid-write or overwritten while copied, -1 the slot is out of
 * the mapping. */
static int aud_read_tile(const uint8_t *map, size_t len, uint32_t slot_size, int i, aud_copy_t *t)
{
    if (slot_size < sizeof(aud_slot_t) + AUD_TILE_BYTES || i < 0) return -1;
    const size_t off = sizeof(aud_hdr_t) + (size_t)i * slot_size;
    if (off + slot_size > len) return -1;
    const aud_slot_t *s = (const aud_slot_t *)(map + off);
    const uint32_t a = atomic_load_explicit(&s->seq, memory_order_acquire);
    if (a == 0 || (a & 1)) return 0;
    t->band = s->band;
    t->ch = s->ch;
    t->mhz = s->mhz;
    t->state = s->state;
    t->standard = s->standard;
    t->dbm = s->dbm;
    t->pts_us = s->pts_us;
    memcpy(t->nv12, (const uint8_t *)(s + 1), AUD_TILE_BYTES);
    atomic_thread_fence(memory_order_acquire);
    if (atomic_load_explicit(&s->seq, memory_order_relaxed) != a) return 0;
    t->seq = a;
    return 1;
}

static inline uint32_t clamp8(int v) { return (uint32_t)(v < 0 ? 0 : v > 255 ? 255 : v); }

/* NV12 (BT.709, video range, 320x240) to the canvas at dst, scaled to w x h by nearest neighbour. */
static void aud_nv12_to_bgra(const uint8_t *nv12, uint32_t *dst, int stride, int w, int h)
{
    const uint8_t *yp = nv12, *uv = nv12 + AUD_W * AUD_H;
    int sx[800];
    for (int x = 0; x < w && x < 800; x++) sx[x] = x * AUD_W / w;
    for (int y = 0; y < h; y++) {
        const int sy = y * AUD_H / h;
        const uint8_t *yr = yp + sy * AUD_W, *cr = uv + (sy / 2) * AUD_W;
        uint32_t *o = dst + (size_t)y * stride;
        for (int x = 0; x < w; x++) {
            const int s = sx[x];
            const int c = 298 * ((int)yr[s] - 16), d = (int)cr[s & ~1] - 128, e = (int)cr[s | 1] - 128;
            o[x] = 0xff000000u | clamp8((c + 459 * e + 128) >> 8) << 16 | clamp8((c - 55 * d - 136 * e + 128) >> 8) << 8 |
                   clamp8((c + 541 * d + 128) >> 8);
        }
    }
}

/* 4 bars from -55 dBm, then -65, -75, -85; none below */
static int aud_bars(int dbm)
{
    return dbm >= -55 ? 4 : dbm >= -65 ? 3 : dbm >= -75 ? 2 : dbm >= -85 ? 1 : 0;
}

static void aud_label(char *out, size_t n, const aud_copy_t *t)
{
    snprintf(out, n, "%c%d %u", t->band >= 'A' && t->band <= 'Z' ? t->band : '?', t->ch, t->mhz);
}

/* ---- palette ------------------------------------------------------------------------ */

typedef struct { uint32_t bg, deep, text, muted, accent, ink, line, chip; } pal_t;

static pal_t pal_default(void)
{
    return (pal_t){ .bg = 0xff050a0bu, .deep = 0xff0f1719u, .text = 0xffe8f1f1u, .muted = 0xffa3b5b7u,
                    .accent = 0xff5fd4c4u, .ink = 0xff062320u, .line = 0x30ffffffu, .chip = 0xff1c2d30u };
}

/* The toolkit keeps its palette to itself; read the same file for the colours drawn here. */
static pal_t pal_load(void)
{
    pal_t p = pal_default();
    char path[TGC_PATH_MAX];
    tgc_join(path, sizeof path, TG_PATH_RUN, TG_FILE_UI_PALETTE);
    tg_palette_file f;
    FILE *fp = fopen(path, "rb");
    if (!fp) return p;
    const size_t n = fread(&f, 1, sizeof f, fp);
    fclose(fp);
    if (n != sizeof f || f.magic != TG_PALETTE_MAGIC || f.version != TG_PALETTE_VERSION) return p;
    p.bg = f.palette.color[TG_PAL_BG_BOTTOM] | 0xff000000u;
    p.deep = f.palette.color[TG_PAL_DEEP] | 0xff000000u;
    p.text = f.palette.color[TG_PAL_TEXT];
    p.muted = f.palette.color[TG_PAL_MUTED];
    p.accent = f.palette.color[TG_PAL_ACCENT];
    p.ink = f.palette.color[TG_PAL_ACCENT_INK];
    p.line = f.palette.color[TG_PAL_LINE];
    p.chip = f.palette.color[TG_PAL_CHIP] | 0xff000000u;
    return p;
}

/* ---- the screen ------------------------------------------------------------------------ */

/* How old a live tile's last field is, as a step of its dot: 0 under 0.7 s, 1 under 1.5 s, 2 under 3 s, 3 older */
static int aud_age_level(int64_t age_ms)
{
    return age_ms < 700 ? 0 : age_ms < 1500 ? 1 : age_ms < 3000 ? 2 : 3;
}

/* the dot of a live tile: the accent, fainter as the field ages, amber at the last step */
static uint32_t aud_age_colour(int level, uint32_t accent)
{
    static const uint32_t alpha[3] = { 0xff, 0x9a, 0x55 };
    return level >= 3 ? TG_UI_DOT_AMBER : (accent & 0x00ffffffu) | (alpha[level] << 24);
}

/* "No video" is written on a tile that has had no picture this long; before, it is just dark, so a tile that is
 * between two channels does not flash text */
#define NONE_TEXT_MS 1500
static int aud_none_text(int64_t none_at, int64_t now) { return none_at > 0 && now - none_at >= NONE_TEXT_MS; }

typedef struct {
    int tiles, sel;
    aud_rect_t r[AUD_TILES_MAX];
    aud_copy_t t[AUD_TILES_MAX];
    uint32_t *pic[AUD_TILES_MAX];      /* the tile's converted picture, redone only for a new seq */
    int dirty[AUD_TILES_MAX], age[AUD_TILES_MAX];
    int lvl[AUD_TILES_MAX];            /* aud_age_level of a live tile */
    int64_t none_at[AUD_TILES_MAX];    /* when the tile was first seen without a picture, 0: it has one */
    int text[AUD_TILES_MAX];           /* "No video" is shown */
    int written;                       /* tiles with a picture or a state from the child */
    int full;                          /* everything was redrawn: present the whole canvas */
} grid_t;

static void draw_bars(tg_ui *ui, int x, int y, int level, uint32_t on)
{
    for (int i = 0; i < 4; i++) {
        const int bh = 6 + i * 4;
        tg_ui_rect(ui, x + i * 8, y + 18 - bh, 5, bh, 1, i < level ? on : 0x50ffffffu);
    }
}

static void draw_tile(tg_ui *ui, const pal_t *P, const grid_t *g, int i)
{
    const aud_rect_t r = g->r[i];
    const aud_copy_t *t = &g->t[i];
    const int sel = i == g->sel, seen = t->seq != 0;
    const int none = !seen || t->state == AUD_NONE;
    tg_ui_rect(ui, r.x - HALO, r.y - HALO, r.w + 2 * HALO, r.h + 2 * HALO, 0, P->bg);
    if (!none && g->pic[i]) {
        uint32_t *px = tg_ui_pixels(ui);
        for (int y = 0; y < r.h; y++)
            memcpy(px + (size_t)(r.y + y) * TG_UI_W + r.x, g->pic[i] + (size_t)y * r.w, (size_t)r.w * 4);
    } else {
        tg_ui_rect(ui, r.x, r.y, r.w, r.h, 0, P->deep);
        if (g->text[i]) {
            const int font = r.w >= 640 ? TG_FONT_BODY : TG_FONT_SMALL;
            const int tw = tg_ui_text_width(ui, font, "No video");
            tg_ui_text(ui, font, r.x + (r.w - tw) / 2, r.y + (r.h - tg_ui_line_height(ui, font)) / 2, "No video", P->muted);
        }
    }
    if (seen) {
        const int font = r.w >= 640 ? TG_FONT_STRONG : TG_FONT_BODY;
        const int bh = tg_ui_line_height(ui, font) + 14, by = r.y + r.h - bh;
        tg_ui_rect(ui, r.x, by, r.w, bh, 0, 0xb4000000u);
        char label[24];
        aud_label(label, sizeof label, t);
        tg_ui_text(ui, font, r.x + 14, by + 7, label, P->text);
        int rx = r.x + r.w - 14 - 29;
        draw_bars(ui, rx, by + (bh - 18) / 2, none ? 0 : aud_bars(t->dbm), P->text);
        rx -= 14 + 12;
        const uint32_t dot = t->state == AUD_LIVE ? aud_age_colour(g->lvl[i], P->accent) : t->state == AUD_STALE ? TG_UI_DOT_AMBER : P->muted;
        tg_ui_rect(ui, rx, by + (bh - 14) / 2, 14, 14, 7, dot);
        if (t->state == AUD_STALE) {
            char age[12];
            snprintf(age, sizeof age, "%ds", g->age[i]);
            const int aw = tg_ui_text_width(ui, TG_FONT_SMALL, age);
            tg_ui_text(ui, TG_FONT_SMALL, rx - 10 - aw, by + (bh - tg_ui_line_height(ui, TG_FONT_SMALL)) / 2, age,
                       TG_UI_DOT_AMBER);
        }
    }
    if (sel) tg_ui_outline(ui, r.x - 6, r.y - 6, r.w + 12, r.h + 12, 10, 4, P->accent);
    else tg_ui_outline(ui, r.x - 1, r.y - 1, r.w + 2, r.h + 2, 0, 1, P->line);
}

static void draw_keycap(tg_ui *ui, const pal_t *P, int *x, int y, const char *cap, const char *what)
{
    const int cw = tg_ui_text_width(ui, TG_FONT_SMALL, cap) + 28, ch = 40;
    tg_ui_rect(ui, *x, y, cw, ch, 10, P->chip);
    tg_ui_outline(ui, *x, y, cw, ch, 10, 1, P->line);
    tg_ui_text(ui, TG_FONT_SMALL, *x + 14, y + (ch - tg_ui_line_height(ui, TG_FONT_SMALL)) / 2, cap, P->text);
    *x += cw + 12;
    *x += tg_ui_text(ui, TG_FONT_BODY, *x, y + (ch - tg_ui_line_height(ui, TG_FONT_BODY)) / 2, what, P->muted);
}

static void draw_footer(tg_ui *ui, const pal_t *P)
{
    const int y = TG_UI_H - FOOTER_H + (FOOTER_H - 40) / 2;
    const int w = tg_ui_text_width(ui, TG_FONT_SMALL, "OK") + 28 + 12 + tg_ui_text_width(ui, TG_FONT_BODY, "Watch") + 48 +
                  tg_ui_text_width(ui, TG_FONT_SMALL, "BACK") + 28 + 12 + tg_ui_text_width(ui, TG_FONT_BODY, "Close");
    int x = (TG_UI_W - w) / 2;
    draw_keycap(ui, P, &x, y, "OK", "Watch");
    x += 48;
    draw_keycap(ui, P, &x, y, "BACK", "Close");
}

static void draw_full(tg_ui *ui, const pal_t *P, grid_t *g)
{
    tg_ui_gradient(ui, P->bg, P->bg);
    draw_footer(ui, P);
    for (int i = 0; i < g->tiles; i++) g->dirty[i] = 1;
    g->full = 1;
}

/* A new layout: pictures are sized to the tiles. */
static int grid_set(grid_t *g, int tiles)
{
    for (int i = 0; i < AUD_TILES_MAX; i++) { free(g->pic[i]); g->pic[i] = NULL; }
    g->tiles = aud_layout(tiles, g->r);
    for (int i = 0; i < g->tiles; i++) {
        g->pic[i] = malloc((size_t)g->r[i].w * g->r[i].h * 4);
        if (!g->pic[i]) return -1;
        if (g->t[i].seq && g->t[i].state != AUD_NONE)
            aud_nv12_to_bgra(g->t[i].nv12, g->pic[i], g->r[i].w, g->r[i].w, g->r[i].h);
        g->dirty[i] = 1;
        g->none_at[i] = 0;
        g->text[i] = g->lvl[i] = 0;
    }
    if (g->sel >= g->tiles) g->sel = 0;
    return 0;
}

/* ---- the child's socket ---------------------------------------------------------------- */

typedef struct {
    int fd;
    const uint8_t *map;
    size_t len;
    const aud_hdr_t *hdr;
} link_t;

static void link_close(link_t *l)
{
    if (l->map) munmap((void *)l->map, l->len);
    if (l->fd >= 0) close(l->fd);
    *l = (link_t){ .fd = -1 };
}

/* 0 connected, -1 not yet (no socket, no message), -2 a ring this app does not read */
static int link_open(link_t *l, const char *path)
{
    *l = (link_t){ .fd = -1 };
    struct sockaddr_un a = { .sun_family = AF_UNIX };
    if (strlen(path) >= sizeof a.sun_path) return -1;
    int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0) return -1;
    memcpy(a.sun_path, path, strlen(path));
    if (connect(fd, (struct sockaddr *)&a, sizeof a) < 0) { close(fd); return -1; }
    struct pollfd pf = { fd, POLLIN, 0 };
    char b;
    struct iovec iov = { &b, 1 };
    union { char buf[CMSG_SPACE(sizeof(int))]; struct cmsghdr align; } cb;
    struct msghdr m = { .msg_iov = &iov, .msg_iovlen = 1, .msg_control = cb.buf, .msg_controllen = sizeof cb.buf };
    int mfd = -1;
    if (poll(&pf, 1, 1000) == 1 && recvmsg(fd, &m, MSG_CMSG_CLOEXEC) == 1) {
        struct cmsghdr *c = CMSG_FIRSTHDR(&m);
        if (c && c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_RIGHTS) memcpy(&mfd, CMSG_DATA(c), sizeof mfd);
    }
    struct stat st;
    if (mfd < 0 || fstat(mfd, &st) != 0 || st.st_size < (off_t)sizeof(aud_hdr_t)) {
        if (mfd >= 0) close(mfd);
        close(fd);
        return -1;
    }
    void *map = mmap(NULL, (size_t)st.st_size, PROT_READ, MAP_SHARED, mfd, 0);
    close(mfd);
    if (map == MAP_FAILED) { close(fd); return -1; }
    const aud_hdr_t *h = map;
    const int ok = h->magic == AUD_MAGIC && h->version == AUD_VERSION && h->tiles >= 1 && h->tiles <= AUD_TILES_MAX &&
                   h->width == AUD_W && h->height == AUD_H && h->slot_size >= sizeof(aud_slot_t) + AUD_TILE_BYTES &&
                   sizeof(aud_hdr_t) + (size_t)h->tiles * h->slot_size <= (size_t)st.st_size;
    if (!ok) { munmap(map, (size_t)st.st_size); close(fd); return -2; }
    *l = (link_t){ .fd = fd, .map = map, .len = (size_t)st.st_size, .hdr = h };
    return 0;
}

static int link_send(const link_t *l, const char *line)
{
    if (l->fd < 0) return -1;
    const size_t n = strlen(line);
    return send(l->fd, line, n, MSG_NOSIGNAL | MSG_DONTWAIT) == (ssize_t)n ? 0 : -1;
}

/* The child closes its end when it ends. */
static int link_ended(const link_t *l)
{
    char b[64];
    for (;;) {
        const ssize_t r = recv(l->fd, b, sizeof b, MSG_DONTWAIT);
        if (r == 0) return 1;
        if (r < 0) return errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR;
    }
}

/* ---- main ------------------------------------------------------------------------------- */

static void say_more(tg_ui *ui, const char *title, const char *text)
{
    tgc_log('I', "audience", "%s%s%s", title, text ? ": " : "", text ? text : "");
    tg_ui_message(ui, title, text);
    tg_ui_present(ui);
}

static void say(tg_ui *ui, const char *title) { say_more(ui, title, NULL); }

/* Nothing starts: a popup says why over the picture, which keeps the plane. The console's own popup is gone by the
 * time the app starts (it publishes the launch after closing), but a moment's retry costs nothing. */
static int refuse(const char *why, const char *what_to_do)
{
    tgc_log('I', "audience", "refused: %s", why);
    tg_ui *ui = NULL;
    for (int i = 0; i < 10 && !(ui = tg_ui_open_popup("audience")); i++) tgc_sleep_ms(100);
    if (!ui) return 1;
    say_more(ui, why, what_to_do);
    tg_ui_key(ui, 3000);
    tg_ui_close(ui);
    return 0;
}

static int kv_mode(const char *path)
{
    char text[4096];
    if (tgc_read(path, text, sizeof text) < 0) return 0;
    for (const char *p = text; p && *p;) {
        if (!strncmp(p, "mode=", 5)) return atoi(p + 5);
        p = strchr(p, '\n');
        if (p) p++;
    }
    return 0;
}

static int g_stop_sent;

static void stop_child(const link_t *l, const char *cmd_p)
{
    g_stop_sent = 1;
    if (link_send(l, AUD_LINE_STOP) != 0) cmd_append(cmd_p, AUD_CMD_STOP);
}

int main(void)
{
    char dir[TGC_PATH_MAX], cmd_p[TGC_PATH_MAX], conf_p[TGC_PATH_MAX], flying_p[TGC_PATH_MAX], sock_p[TGC_PATH_MAX];
    tgc_path(dir, sizeof dir, TG_PATH_ANALOG_DIR);
    tgc_join(cmd_p, sizeof cmd_p, dir, "analog.cmd");
    tgc_join(conf_p, sizeof conf_p, dir, "analog.conf");
    tgc_join(flying_p, sizeof flying_p, dir, FILES_FLYING);
    tgc_join(sock_p, sizeof sock_p, TG_PATH_RUN "/analog", AUD_SOCKET);
    tgc_mkdirs(dir, 0755);

    if (access(flying_p, F_OK) == 0) return refuse("Not while flying", "An O4 aircraft is armed.");
    if (!kv_mode(conf_p)) return refuse("Analog is off", "Select ANALOG in Select Aircraft first.");

    int wait_ms = AUD_WAIT_MS;
#ifdef TG_HOST
    if (getenv("TG_AUDIENCE_WAIT_MS")) wait_ms = atoi(getenv("TG_AUDIENCE_WAIT_MS"));
#endif
    if (cmd_append(cmd_p, AUD_CMD_START) != 0) return refuse("Not sent", NULL);
    const int64_t t0 = tgc_mono_ms();

    tg_ui *ui = NULL;
    for (int64_t t = t0; !(ui = tg_ui_open_overlay("audience")) && t - t0 < AUD_OPEN_MS; t = tgc_mono_ms()) tgc_sleep_ms(250);
    if (!ui) {
        cmd_append(cmd_p, AUD_CMD_STOP);
        return 1;
    }

    pal_t P = pal_load();
    tg_ui_load_palette(ui);
    static grid_t g;
    link_t l = { .fd = -1 };
    int64_t next_try = 0, next_pal = tgc_mono_ms() + 1000, hold_until = 0;
    uint32_t last_hdr_sel = 0;
    int rc = 0, shown_grid = 0, picked = 0;
    char line[24];
    keyq_t kq = { { 0 }, 0 };

    say(ui, "Starting");
    for (;;) {
        const int64_t now = tgc_mono_ms();
        if (l.fd < 0 && now >= next_try) {
            next_try = now + 150;
            const int r = link_open(&l, sock_p);
            if (r == -2) { say(ui, "Audience ended"); tg_ui_key(ui, 2500); break; }
            if (r == 0) {
                last_hdr_sel = atomic_load_explicit(&l.hdr->selected, memory_order_relaxed);
                g.sel = last_hdr_sel < l.hdr->tiles ? (int)last_hdr_sel : 0;
                if (grid_set(&g, (int)l.hdr->tiles) != 0) { stop_child(&l, cmd_p); rc = 1; break; }
            }
        }

        const int k = tg_ui_key(ui, 40);
        if (k == TG_UI_BACK || k == TG_UI_EXIT) {
            stop_child(&l, cmd_p);
            break;
        }
        const int ak = keyq_next(&kq, k, l.fd >= 0 && shown_grid);
        if (ak != TG_UI_NONE) {
            const int was = g.sel, act = aud_on_key(ak, &g.sel, g.tiles, line, sizeof line);
            if (act == ACT_PICK) {
                if (link_send(&l, line) == 0) picked = 1;
                else { say(ui, "Audience ended"); tg_ui_key(ui, 2500); }
                break;
            }
            if (act == ACT_MOVE) {
                link_send(&l, line);
                hold_until = now + 300;
                g.dirty[was] = g.dirty[g.sel] = 1;
            }
        }

        if (l.fd >= 0) {
            if (link_ended(&l)) { say(ui, "Audience ended"); tg_ui_key(ui, 2500); break; }
            const uint32_t hs = atomic_load_explicit(&l.hdr->selected, memory_order_relaxed);
            if (hs != last_hdr_sel) {
                last_hdr_sel = hs;
                if (now >= hold_until && hs < (uint32_t)g.tiles && (int)hs != g.sel) {
                    g.dirty[g.sel] = g.dirty[hs] = 1;
                    g.sel = (int)hs;
                }
            }
            if (l.hdr->tiles != (uint32_t)g.tiles && l.hdr->tiles >= 1 && l.hdr->tiles <= AUD_TILES_MAX) {
                if (grid_set(&g, (int)l.hdr->tiles) != 0) { stop_child(&l, cmd_p); rc = 1; break; }
                shown_grid = 0;
            }
            for (int i = 0; i < g.tiles; i++) {
                static aud_copy_t fresh;
                if (aud_read_tile(l.map, l.len, l.hdr->slot_size, i, &fresh) == 1 && fresh.seq != g.t[i].seq) {
                    g.t[i] = fresh;
                    g.lvl[i] = 0;
                    if (fresh.state != AUD_NONE)
                        aud_nv12_to_bgra(fresh.nv12, g.pic[i], g.r[i].w, g.r[i].w, g.r[i].h);
                    g.dirty[i] = 1;
                    g.written++;
                }
                struct timespec ts;
                clock_gettime(CLOCK_MONOTONIC, &ts);
                const int64_t mono_us = (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
                if (g.t[i].seq && g.t[i].state == AUD_STALE) {
                    int age = (int)((mono_us - (int64_t)g.t[i].pts_us) / 1000000);
                    age = age < 0 ? 0 : age > 999 ? 999 : age;
                    if (age != g.age[i]) { g.age[i] = age; g.dirty[i] = 1; }
                }
                if (g.t[i].seq && g.t[i].state == AUD_LIVE) {
                    const int lvl = aud_age_level((mono_us - (int64_t)g.t[i].pts_us) / 1000);
                    if (lvl != g.lvl[i]) { g.lvl[i] = lvl; g.dirty[i] = 1; }
                }
                if (g.t[i].seq && g.t[i].state == AUD_NONE) {
                    if (!g.none_at[i]) g.none_at[i] = now;
                    if (!g.text[i] && aud_none_text(g.none_at[i], now)) { g.text[i] = 1; g.dirty[i] = 1; }
                } else if (g.none_at[i] || g.text[i]) {
                    g.none_at[i] = 0;
                    g.text[i] = 0;
                }
            }
            if (g.written && !shown_grid) { draw_full(ui, &P, &g); shown_grid = 1; }
        }

        if (now >= next_pal) {
            next_pal = now + 1000;
            if (tg_ui_load_palette(ui)) {
                P = pal_load();
                if (shown_grid) draw_full(ui, &P, &g);
            }
        }

        if (shown_grid) {
            tg_ui_box boxes[AUD_TILES_MAX];
            int n = 0;
            for (int i = 0; i < g.tiles; i++) if (g.dirty[i]) {
                draw_tile(ui, &P, &g, i);
                boxes[n++] = (tg_ui_box){ (int16_t)(g.r[i].x - HALO), (int16_t)(g.r[i].y - HALO),
                                          (int16_t)(g.r[i].w + 2 * HALO), (int16_t)(g.r[i].h + 2 * HALO) };
                g.dirty[i] = 0;
            }
            if (n) {
                if (g.full) tg_ui_present(ui);
                else tg_ui_present_rects(ui, boxes, n);
                g.full = 0;
            }
        } else if (now - t0 > wait_ms) {
            say(ui, "No radio");
            stop_child(&l, cmd_p);
            tg_ui_key(ui, 2500);
            break;
        }
    }
    /* Whatever ended the app, the child must not be left hopping for nobody: a dead one may have been restarted by the
     * service. The service ignores a stop when no audience runs. */
    if (!picked && !g_stop_sent) stop_child(&l, cmd_p);
    link_close(&l);
    tg_ui_close(ui);
    for (int i = 0; i < AUD_TILES_MAX; i++) free(g.pic[i]);
    return rc;
}
