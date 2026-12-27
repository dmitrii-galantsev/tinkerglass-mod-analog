// SPDX-License-Identifier: AGPL-3.0-or-later
/* The picture's brightness, contrast and colour: the settings' file and word (tone.h), what they do to
 * a level, field_tone over whole lines against that, that the filters before it do not notice it, and the adjuster's keys
 * (adjust_draw.h, without its drawing). */
#include <stdio.h>
#include "../view/picture.c"

#undef RING                             /* icons.h has one of its own */
#include "../adjust_draw.h"

static int fails;
#define CHECK(c) do { if (!(c)) { if (fails++ < 20) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static int same(tone_set_t a, tone_set_t b) { return a.bright == b.bright && a.contrast == b.contrast && a.colour == b.colour; }

static void files(void)
{
    tone_file_t t, u;
    char text[128];
    tone_parse(&t, "");
    CHECK(t.camera == 0 && same(t.set[0], (tone_set_t){ 0, 0, 0 }) && same(t.set[3], (tone_set_t){ 0, 0, 0 }));
    tone_parse(&t, "camera=3\n1=1 2 3\n3=-10 10 -1\n");
    CHECK(t.camera == 2 && same(t.set[0], (tone_set_t){ 1, 2, 3 }) && same(t.set[1], (tone_set_t){ 0, 0, 0 }) && same(t.set[2], (tone_set_t){ -10, 10, -1 }));
    CHECK(tone_print(text, sizeof text, &t) > 0);
    tone_parse(&u, text);
    CHECK(!memcmp(&t, &u, sizeof t));
    /* out of range, cut short, not ours: nothing wild */
    tone_parse(&t, "camera=9\n0=1 1 1\n5=1 1 1\n2=99 -99 300\n4=7 7\nhello\n\n=\n1=3 3 3");
    CHECK(t.camera == 0 && same(t.set[1], (tone_set_t){ 10, -10, 10 }) && same(t.set[3], (tone_set_t){ 0, 0, 0 }) && same(t.set[0], (tone_set_t){ 3, 3, 3 }));
    /* numbers too long for an int, something after them, a line that ends early and does not take from the next, CRLF */
    tone_parse(&t, "camera=3\ncamera=4294967297\n1=999999999999999999999 -999999999999999999999 2\n2=2 3 4x\n3=1 2\n4=5 6 7\r\ncamera=2 1\n");
    CHECK(t.camera == 2 && same(t.set[0], (tone_set_t){ 10, -10, 2 }) && same(t.set[1], (tone_set_t){ 0, 0, 0 }));
    CHECK(same(t.set[2], (tone_set_t){ 0, 0, 0 }) && same(t.set[3], (tone_set_t){ 5, 6, 7 }));
    tone_parse(&t, "1=4 5 6\rx\n2=1 2 3\r"); CHECK(same(t.set[0], (tone_set_t){ 0, 0, 0 }) && same(t.set[1], (tone_set_t){ 1, 2, 3 }));
    for (int i = 0; i < TONE_CAMERAS; i++) t.set[i] = (tone_set_t){ -10, -10, -10 };
    CHECK(tone_print(text, sizeof text, &t) > 0 && tone_print(text, 20, &t) == -1);
    CHECK(same(tone_unpack(0), (tone_set_t){ 0, 0, 0 }) && same(tone_unpack(0x00050505u), (tone_set_t){ 0, 0, 0 }));
    CHECK(same(tone_unpack(TONE_MAGIC << 24 | 0x7f807fu), (tone_set_t){ 10, -10, 10 }));
}

static field_t f, g, was;
static uint32_t rs = 1;
static int rnd(void) { rs = rs * 1103515245u + 12345u; return (int)(rs >> 16 & 0x7fff); }

static void levels(void)
{
    static scaler_t s;
    for (int b = -10; b <= 10; b++) for (int c = -10; c <= 10; c++) for (int s2 = -10; s2 <= 10; s2++) {
        const tone_set_t set = { (int8_t)b, (int8_t)c, (int8_t)s2 };
        CHECK(same(tone_unpack(tone_pack(set)), set));
        const tone_t t = tone_make(set);
        g.h = 240;
        picture_begin(&s, &g);
        CHECK(t.on == (b || c || set.colour));
        /* a whole line of every level, as the levels one by one; never turned round, and the thresholds never 0 */
        for (int x = 0; x < FIELD_W; x++) g.y[0][x] = (uint8_t)x;
        for (int x = 0; x < FIELD_W / 2; x++) g.c[0][0][x] = g.c[1][0][x] = (uint8_t)x;
        field_tone(&s, &t, &g, 0, 1);
        for (int x = 0; x < FIELD_W; x++) CHECK(g.y[0][x] == tone_luma(&t, (uint8_t)x));
        for (int x = 0; x < FIELD_W / 2; x++) CHECK(g.c[0][0][x] == tone_chroma(&t, (uint8_t)x) && g.c[1][0][x] == g.c[0][0][x]);
        for (int x = 1; x < 256; x++) CHECK(g.y[0][x] >= g.y[0][x - 1] && g.c[0][0][x] >= g.c[0][0][x - 1]);
        CHECK(s.osd_white > s.osd_black && s.osd_black > 0 && g.c[0][0][128] == 128);
        CHECK(s.osd_white == tone_luma(&t, OSD_WHITE) && s.osd_black == tone_luma(&t, OSD_BLACK));      /* the text's levels move along */
    }
    tone_t t = tone_make((tone_set_t){ 0, 0, 0 });
    for (int x = 0; x < 256; x++) CHECK(tone_luma(&t, (uint8_t)x) == x && tone_chroma(&t, (uint8_t)x) == x);
    t = tone_make((tone_set_t){ 2, 0, 0 }); CHECK(tone_luma(&t, 100) == 110);
    t = tone_make((tone_set_t){ 0, 10, 0 }); CHECK(tone_luma(&t, 126) == 126 && tone_luma(&t, 146) == 156 && tone_luma(&t, 106) == 96);
    t = tone_make((tone_set_t){ 0, 0, -10 }); for (int x = 0; x < 256; x++) CHECK(tone_chroma(&t, (uint8_t)x) == 128);
    t = tone_make((tone_set_t){ 0, 0, 10 }); CHECK(tone_chroma(&t, 148) >= 166 && tone_chroma(&t, 148) <= 168);
}

/* A noisy field with clicks, coming in two lines at a time: what field_calm makes of it with the settings after each piece is
 * what it makes without them, changed afterwards */
static void filters(void)
{
    static calm_t a, b;
    static scaler_t s;                  /* only its thresholds are used here */
    const tone_t t = tone_make((tone_set_t){ 3, -4, 7 });
    int clicks = 0;
    for (int n = 0; n < 12; n++) {
        f.h = 240; f.lower = n & 1;
        for (int l = 0; l < 240; l++) {
            f.noise[l] = (uint8_t)(rnd() % 40 == 0 ? 20 : 0); f.tip[l] = (uint8_t)(20 + rnd() % 20);
            for (int x = 0; x < FIELD_W; x++) f.y[l][x] = (uint8_t)(60 + (x / 80 * 20 + n) % 120 + rnd() % 30);
            for (int x = 0; x < FIELD_W / 2; x++) { f.c[0][l][x] = (uint8_t)(150 + rnd() % 12); f.c[1][l][x] = (uint8_t)(90 + rnd() % 12); }
            memset(f.click[l], 0, sizeof f.click[l]);
            for (int k = 0; k < 6; k++) { const int x = rnd() % FIELD_W; f.click[l][x >> 3] |= (uint8_t)(1u << (x & 7)); f.y[l][x] = 5; f.c[0][l][x >> 1] = 250; clicks++; }
        }
        g = f;
        was = f;
        for (int l = 0; l < 240; l += 2) { field_calm(&a, &f, l, l + 2); field_tone(&s, &t, &f, l, l + 2); }
        field_calm(&b, &g, 0, 240);
        CHECK(n < 4 || memcmp(g.c, was.c, sizeof g.c));                 /* the filters did something */
        field_tone(&s, &t, &g, 0, 240);
        CHECK(!memcmp(f.y, g.y, sizeof f.y) && !memcmp(f.c, g.c, sizeof f.c));
        CHECK(!memcmp(&a, &b, sizeof a));
    }
    CHECK(clicks > 1000);
}

static void keys(void)
{
    tone_file_t t;
    tone_parse(&t, "");
    CHECK(adjust_step(&t, AD_CAMERA, -1) && t.camera == TONE_CAMERAS - 1 && adjust_step(&t, AD_CAMERA, 1) && t.camera == 0);
    for (int i = 0; i < 10; i++) CHECK(adjust_step(&t, AD_BRIGHT, 1));
    CHECK(!adjust_step(&t, AD_BRIGHT, 1) && t.set[0].bright == 10 && t.set[1].bright == 0);
    CHECK(adjust_step(&t, AD_COLOUR, -1) && t.set[0].colour == -1 && !adjust_step(&t, AD_RESET, 1));
    adjust_step(&t, AD_CAMERA, 1);
    CHECK(adjust_step(&t, AD_CONTRAST, 1) && t.set[1].contrast == 1 && t.set[0].contrast == 0);
    CHECK(adjust_reset(&t) && t.set[1].contrast == 0 && t.set[0].bright == 10 && !adjust_reset(&t));
}

int main(void)
{
    files();
    levels();
    filters();
    keys();
    if (fails) { printf("%d failed\n", fails); return 1; }
    printf("tone: ok\n");
    return 0;
}
