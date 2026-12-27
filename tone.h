// SPDX-License-Identifier: AGPL-3.0-or-later
/* tone — the picture's brightness, contrast and colour: the settings, one set for each of four
 * cameras, as the adjuster (adjust.c) keeps them in picture.conf and sends them to the viewer, and what they do to a line
 * (view/picture.c). No system calls, for the host test. */
#ifndef ANALOG_TONE_H
#define ANALOG_TONE_H

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TONE_FILE    "picture.conf"             /* in the analog dir, beside analog.status */
#define TONE_SOCKET  "analog/picture.sock"      /* in the run directory: the viewer listens (view/hud.c) */
#define TONE_CAMERAS 4
#define TONE_MOST    10                         /* steps either way */

typedef struct { int8_t bright, contrast, colour; } tone_set_t;
typedef struct { int camera; tone_set_t set[TONE_CAMERAS]; } tone_file_t;      /* camera: 0.., the one in use */

static inline int8_t tone_step(long v) { return (int8_t)(v < -TONE_MOST ? -TONE_MOST : v > TONE_MOST ? TONE_MOST : v); }

/* `n` numbers with a space between, to the end of the line. strtol, not sscanf: a number too long is its largest, not
 * undefined */
static inline int tone_numbers(const char *p, long *v, int n)
{
    for (int i = 0; i < n; i++) {
        char *e;
        if (i && *p++ != ' ') return 0;
        if (*p != '-' && (*p < '0' || *p > '9')) return 0;     /* strtol would go on over spaces and into the next line */
        v[i] = strtol(p, &e, 10);
        if (e == p) return 0;
        p = e;
    }
    if (*p == '\r') p++;
    return !*p || *p == '\n';
}

/* "camera=2" and "1=3 0 -2" (brightness, contrast, colour) a line; what is missing or not understood is 0 */
static inline void tone_parse(tone_file_t *t, const char *text)
{
    memset(t, 0, sizeof *t);
    for (const char *p = text; p && *p;) {
        long v[3];
        if (!strncmp(p, "camera=", 7)) { if (tone_numbers(p + 7, v, 1) && v[0] >= 1 && v[0] <= TONE_CAMERAS) t->camera = (int)v[0] - 1; }
        else if (*p >= '1' && *p <= '0' + TONE_CAMERAS && p[1] == '=' && tone_numbers(p + 2, v, 3))
            t->set[*p - '1'] = (tone_set_t){ tone_step(v[0]), tone_step(v[1]), tone_step(v[2]) };
        p = strchr(p, '\n');
        if (p) p++;
    }
}

/* The length, or -1 */
static inline int tone_print(char *out, size_t n, const tone_file_t *t)
{
    int k = snprintf(out, n, "camera=%d\n", t->camera + 1);
    for (int i = 0; i < TONE_CAMERAS && k > 0 && (size_t)k < n; i++)
        k += snprintf(out + k, n - (size_t)k, "%d=%d %d %d\n", i + 1, t->set[i].bright, t->set[i].contrast, t->set[i].colour);
    return k > 0 && (size_t)k < n ? k : -1;
}

/* A set in one word: for the socket, and for an atomic */
#define TONE_MAGIC 0x54u
static inline uint32_t tone_pack(tone_set_t s)
{
    return TONE_MAGIC << 24 | (uint32_t)(uint8_t)s.colour << 16 | (uint32_t)(uint8_t)s.contrast << 8 | (uint8_t)s.bright;
}
static inline tone_set_t tone_unpack(uint32_t w)        /* anything else: nothing changed */
{
    if (w >> 24 != TONE_MAGIC) return (tone_set_t){ 0, 0, 0 };
    return (tone_set_t){ tone_step((int8_t)(w & 255u)), tone_step((int8_t)(w >> 8 & 255u)), tone_step((int8_t)(w >> 16 & 255u)) };
}

/* What a set does. Luma: y c / 128 + k / 128, about the middle grey (126 of the video range's 16 to 235): a step of
 * contrast is 5 %, one of brightness 5 codes (2 % of the range). Colour: its distance from grey times s / 64, from none
 * (-10) to 1.94 times (+10). All of it keeps the order of the levels: a brighter pixel never gets darker than another. */
#define TONE_GREY 126
typedef struct { int on, c, k, s; } tone_t;
static inline tone_t tone_make(tone_set_t s)
{
    tone_t t = { .on = s.bright || s.contrast || s.colour };
    t.c = 128 + (s.contrast * 64 + (s.contrast < 0 ? -5 : 5)) / 10;
    t.k = TONE_GREY * (128 - t.c) + s.bright * 5 * 128 + 64;
    t.s = s.colour < 0 ? (64 * (10 + s.colour) + 5) / 10 : 64 + s.colour * 6;
    return t;
}
static inline uint8_t tone_luma(const tone_t *t, uint8_t y)
{
    int v = y * t->c + t->k;
    v = v < 0 ? 0 : v >> 7;
    return (uint8_t)(v > 255 ? 255 : v);
}
static inline uint8_t tone_chroma(const tone_t *t, uint8_t c)
{
    const int v = 128 + (((c - 128) * t->s + 32) >> 6);
    return (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
}
#endif
