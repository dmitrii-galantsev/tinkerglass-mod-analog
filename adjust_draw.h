// SPDX-License-Identifier: AGPL-3.0-or-later
/* The adjuster's bar (adjust.c), apart from the program so that a host test can draw it. In the quick
 * bar's place and style. */
#ifndef ANALOG_ADJUST_DRAW_H
#define ANALOG_ADJUST_DRAW_H

#include <stdio.h>
#include <string.h>
#include "tone.h"
#include "tg_ui.h"

enum { AD_CAMERA, AD_BRIGHT, AD_CONTRAST, AD_COLOUR, AD_RESET, AD_TILES };

#define AD_TILE_W 220
#define AD_TILE_H 132
#define AD_GAP 14
#define AD_PAD 18
#define AD_HINT 44
#define AD_W (AD_TILES * AD_TILE_W + (AD_TILES - 1) * AD_GAP + 2 * AD_PAD)
#define AD_H (AD_TILE_H + 2 * AD_PAD + AD_HINT)
#define AD_X ((TG_UI_W - AD_W) / 2)
#define AD_Y (TG_UI_H - AD_H - 36)

#define AD_CARD    0xd8101214u
#define AD_EDGE    0x40ffffffu
#define AD_TILE    0xff1c1f23u
#define AD_TILE_ON 0xff2c3137u
#define AD_FOCUS   0xffffffffu
#define AD_CAPTION 0xff8e969du
#define AD_VALUE   0xffffffffu
#define AD_DIM     0xff3a4046u
#define AD_CHANGED 0xffffb020u

/* The value a tile sets, NULL for the others */
static inline int8_t *adjust_value(tone_file_t *t, int tile)
{
    tone_set_t *s = &t->set[t->camera];
    return tile == AD_BRIGHT ? &s->bright : tile == AD_CONTRAST ? &s->contrast : tile == AD_COLOUR ? &s->colour : NULL;
}

/* Up or Down on a tile. 1: something changed. The camera goes round, a value stops at its ends */
static inline int adjust_step(tone_file_t *t, int tile, int dir)
{
    if (tile == AD_CAMERA) { t->camera = (t->camera + dir + TONE_CAMERAS) % TONE_CAMERAS; return 1; }
    int8_t *v = adjust_value(t, tile);
    if (!v) return 0;
    const int8_t was = *v;
    *v = tone_step(was + dir);
    return *v != was;
}

static inline int adjust_reset(tone_file_t *t)
{
    const uint32_t was = tone_pack(t->set[t->camera]);
    t->set[t->camera] = (tone_set_t){ 0, 0, 0 };
    return tone_pack(t->set[t->camera]) != was;
}

/* note: over the keys' line, e.g. that it could not be saved, or NULL */
static inline void adjust_draw(tg_ui *ui, tone_file_t *t, int focus, const char *note)
{
    static const char *const CAPTION[AD_TILES] = { "CAMERA", "BRIGHTNESS", "CONTRAST", "COLOUR", "RESET" };
    uint32_t *px = tg_ui_pixels(ui);
    for (int y = AD_Y; y < AD_Y + AD_H; y++) memset(px + (size_t)y * TG_UI_W + AD_X, 0, AD_W * 4);
    tg_ui_rect(ui, AD_X, AD_Y, AD_W, AD_H, 28, AD_CARD);
    tg_ui_outline(ui, AD_X, AD_Y, AD_W, AD_H, 28, 1, AD_EDGE);
    for (int i = 0; i < AD_TILES; i++) {
        const int x = AD_X + AD_PAD + i * (AD_TILE_W + AD_GAP), y = AD_Y + AD_PAD;
        const int8_t *v = adjust_value(t, i);
        tg_ui_rect(ui, x, y, AD_TILE_W, AD_TILE_H, 18, i == focus ? AD_TILE_ON : AD_TILE);
        if (i == focus) tg_ui_outline(ui, x, y, AD_TILE_W, AD_TILE_H, 18, 3, AD_FOCUS);
        tg_ui_text(ui, TG_FONT_SMALL, x + (AD_TILE_W - tg_ui_text_width(ui, TG_FONT_SMALL, CAPTION[i])) / 2, y + 14, CAPTION[i], AD_CAPTION);
        char s[8];
        if (v) snprintf(s, sizeof s, *v > 0 ? "+%d" : "%d", *v);
        else if (i == AD_CAMERA) snprintf(s, sizeof s, "%d", t->camera + 1);
        const char *text = i == AD_RESET ? "OK" : s;
        tg_ui_text(ui, TG_FONT_TITLE, x + (AD_TILE_W - tg_ui_text_width(ui, TG_FONT_TITLE, text)) / 2, y + 44, text, v && *v ? AD_CHANGED : AD_VALUE);
        const int gx = x + 24, gw = AD_TILE_W - 48, gy = y + AD_TILE_H - 20;
        if (v) {                        /* where it is between its ends, from the middle */
            tg_ui_rect(ui, gx, gy, gw, 6, 3, AD_DIM);
            const int mid = gx + gw / 2, d = *v * (gw / 2) / TONE_MOST;
            if (d) tg_ui_rect(ui, d < 0 ? mid + d : mid, gy, d < 0 ? -d : d, 6, 3, AD_CHANGED);
            tg_ui_rect(ui, mid - 1, gy - 3, 2, 12, 1, AD_VALUE);
        } else if (i == AD_CAMERA) for (int c = 0; c < TONE_CAMERAS; c++)
            tg_ui_rect(ui, x + AD_TILE_W / 2 - TONE_CAMERAS * 10 + c * 20 + 5, gy - 2, 10, 10, 5, c == t->camera ? AD_VALUE : AD_DIM);
    }
    const char *keys = "UP DOWN  change  \xc2\xb7  LEFT RIGHT  next  \xc2\xb7  BACK  save and close";
    tg_ui_text(ui, TG_FONT_SMALL, AD_X + AD_PAD + 12, AD_Y + AD_H - AD_HINT - 2, note ? note : keys, note ? AD_CHANGED : AD_CAPTION);
}

/* adjust.c */
void adjust_page(tg_ui *ui);            /* takes the keys until Back or a while without one */
void adjust_finish(void);               /* once the card is closed: what is not on flash yet */
#endif
