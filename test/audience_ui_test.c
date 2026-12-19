// SPDX-License-Identifier: AGPL-3.0-or-later
/* The audience grid app's parts that decide something (audience_ui.c, no screen): the layout of 1 to 8 tiles, NV12 to
 * BGRA, selection moves, a tile read while the child writes it, and the control lines against the contract. */
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>

#define main audience_ui_main
#include "../audience_ui.c"
#undef main

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s: ", #c); printf(__VA_ARGS__); puts(""); } } while (0)

static void layout(void)
{
    for (int n = 1; n <= AUD_TILES_MAX; n++) {
        aud_rect_t r[AUD_TILES_MAX];
        CHECK(aud_layout(n, r) == n, "n=%d", n);
        for (int i = 0; i < n; i++) {
            const aud_rect_t a = r[i];
            CHECK(a.x - HALO >= 0 && a.y - HALO >= 0 && a.x + a.w + HALO <= TG_UI_W && a.y + a.h + HALO <= TG_UI_H - FOOTER_H,
                  "tile %d of %d outside: %d,%d %dx%d", i, n, a.x, a.y, a.w, a.h);
            CHECK(a.w * 3 == a.h * 4, "tile %d of %d is not 4:3", i, n);
            for (int j = i + 1; j < n; j++) {
                const aud_rect_t b = r[j];
                const int apart = a.x + a.w + 2 * HALO <= b.x || b.x + b.w + 2 * HALO <= a.x ||
                                  a.y + a.h + 2 * HALO <= b.y || b.y + b.h + 2 * HALO <= a.y;
                CHECK(apart, "tiles %d and %d of %d touch (outlines included)", i, j, n);
            }
            if (i) CHECK(r[i].y > r[i - 1].y || (r[i].y == r[i - 1].y && r[i].x > r[i - 1].x), "slot order, n=%d", n);
        }
        int lo = TG_UI_W, hi = 0;
        for (int i = 0; i < n; i++) { if (r[i].x < lo) lo = r[i].x; if (r[i].x + r[i].w > hi) hi = r[i].x + r[i].w; }
        CHECK(abs(lo - (TG_UI_W - hi)) <= 1, "n=%d is not centred: %d left, %d right", n, lo, TG_UI_W - hi);
    }
    aud_rect_t r[AUD_TILES_MAX];
    aud_layout(2, r);
    CHECK(r[0].w == 800 && r[0].h == 600, "1 to 2 tiles are 800x600");
    aud_layout(4, r);
    CHECK(r[0].w == 640 && r[3].x == r[1].x && r[3].y == r[2].y && r[2].x == r[0].x, "3 to 4 tiles are 2x2 of 640x480");
    aud_layout(3, r);
    CHECK(r[0].w == 960 && r[0].h == 720 && r[1].w == 464 && r[1].h == 348 && r[2].x == r[1].x, "3 tiles: one big, two beside it");
    CHECK(r[1].y == r[0].y && r[2].y + r[2].h == r[0].y + r[0].h, "3 tiles: the two small ones span the big one's height");
    CHECK(aud_move(0, 3, TG_UI_RIGHT) == 1 && aud_move(1, 3, TG_UI_LEFT) == 0 && aud_move(2, 3, TG_UI_LEFT) == 0 &&
          aud_move(1, 3, TG_UI_DOWN) == 2 && aud_move(2, 3, TG_UI_UP) == 1 && aud_move(0, 3, TG_UI_DOWN) == 0 &&
          aud_move(2, 3, TG_UI_RIGHT) == 0, "3 tiles: moves");
    aud_layout(5, r);
    CHECK(r[0].w == 440 && r[0].h == 330 && r[4].x == r[0].x && r[4].y == r[0].y + 330 + GAP, "5 to 8 tiles are 4x2 of 440x330");
    aud_layout(8, r);
    CHECK(r[7].x == r[3].x && r[7].y == r[3].y + 330 + GAP, "slot 7 is under slot 3");
}

static void age_dot(void)
{
    CHECK(aud_age_level(0) == 0 && aud_age_level(699) == 0 && aud_age_level(700) == 1 && aud_age_level(1499) == 1 &&
          aud_age_level(1500) == 2 && aud_age_level(2999) == 2 && aud_age_level(3000) == 3, "age steps");
    const uint32_t acc = 0xff20c0a0u;
    CHECK(aud_age_colour(0, acc) == acc, "a fresh dot is the accent");
    CHECK((aud_age_colour(1, acc) >> 24) < 0xff && (aud_age_colour(2, acc) >> 24) < (aud_age_colour(1, acc) >> 24), "it fades");
    CHECK((aud_age_colour(1, acc) & 0xffffff) == (acc & 0xffffff), "same hue");
    CHECK(aud_age_colour(3, acc) == TG_UI_DOT_AMBER, "old is amber");
    CHECK(!aud_none_text(1000, 1000) && !aud_none_text(1000, 2499) && aud_none_text(1000, 2500) && !aud_none_text(0, 9999),
          "No video waits 1.5 s");
}

static uint8_t *nv12_flat(uint8_t y, uint8_t u, uint8_t v, uint8_t *buf)
{
    memset(buf, y, AUD_W * AUD_H);
    for (int i = 0; i < AUD_W * AUD_H / 2; i += 2) { buf[AUD_W * AUD_H + i] = u; buf[AUD_W * AUD_H + i + 1] = v; }
    return buf;
}

static int near(uint32_t px, int r, int g, int b, int tol)
{
    return abs((int)((px >> 16) & 255) - r) <= tol && abs((int)((px >> 8) & 255) - g) <= tol && abs((int)(px & 255) - b) <= tol &&
           (px >> 24) == 255;
}

static void colour(void)
{
    static uint8_t nv[AUD_TILE_BYTES];
    static uint32_t out[TG_UI_W * 480];
    aud_nv12_to_bgra(nv12_flat(16, 128, 128, nv), out, TG_UI_W, 640, 480);
    CHECK(out[0] == 0xff000000u, "video black is %08x", out[0]);
    aud_nv12_to_bgra(nv12_flat(235, 128, 128, nv), out, TG_UI_W, 640, 480);
    CHECK(near(out[100], 255, 255, 255, 1), "video white is %08x", out[100]);
    aud_nv12_to_bgra(nv12_flat(63, 102, 240, nv), out, TG_UI_W, 640, 480);
    CHECK(near(out[5 * TG_UI_W + 5], 255, 0, 0, 4), "709 red is %08x", out[5 * TG_UI_W + 5]);
    aud_nv12_to_bgra(nv12_flat(32, 240, 118, nv), out, TG_UI_W, 640, 480);
    CHECK(near(out[5 * TG_UI_W + 5], 0, 0, 255, 6), "709 blue is %08x", out[5 * TG_UI_W + 5]);

    /* left half red, right half green; chroma is shared by 2x2 samples, the split at 160 is even */
    for (int row = 0; row < AUD_H; row++)
        for (int c = 0; c < AUD_W; c++) nv[row * AUD_W + c] = c < 160 ? 63 : 173;
    for (int row = 0; row < AUD_H / 2; row++)
        for (int c = 0; c < AUD_W; c += 2) {
            nv[AUD_W * AUD_H + row * AUD_W + c] = c < 160 ? 102 : 42;
            nv[AUD_W * AUD_H + row * AUD_W + c + 1] = c < 160 ? 240 : 26;
        }
    memset(out, 0, sizeof out);
    aud_nv12_to_bgra(nv, out, TG_UI_W, 440, 330);
    CHECK(near(out[10 * TG_UI_W + 219], 255, 0, 0, 4), "last red column is %08x", out[10 * TG_UI_W + 219]);
    CHECK(near(out[10 * TG_UI_W + 220], 0, 255, 0, 4), "first green column is %08x", out[10 * TG_UI_W + 220]);
    CHECK(near(out[329 * TG_UI_W + 439], 0, 255, 0, 4), "bottom right corner is %08x", out[329 * TG_UI_W + 439]);
    CHECK(out[330 * TG_UI_W] == 0, "nothing is written under the tile");
}

static void moves(void)
{
    CHECK(aud_move(0, 4, TG_UI_RIGHT) == 1 && aud_move(1, 4, TG_UI_RIGHT) == 0, "right wraps in a row of 2");
    CHECK(aud_move(0, 4, TG_UI_LEFT) == 1, "left wraps");
    CHECK(aud_move(0, 4, TG_UI_DOWN) == 2 && aud_move(2, 4, TG_UI_DOWN) == 0, "down wraps");
    CHECK(aud_move(0, 4, TG_UI_UP) == 2 && aud_move(3, 4, TG_UI_UP) == 1, "up wraps");
    CHECK(aud_move(1, 5, TG_UI_DOWN) == 4, "down into a short last row takes its only tile");
    CHECK(aud_move(4, 5, TG_UI_RIGHT) == 4 && aud_move(4, 5, TG_UI_LEFT) == 4, "a row of one stays");
    CHECK(aud_move(4, 5, TG_UI_UP) == 0, "up from the short row");
    CHECK(aud_move(3, 8, TG_UI_RIGHT) == 0 && aud_move(0, 8, TG_UI_LEFT) == 3, "rows of 4 wrap");
    CHECK(aud_move(3, 8, TG_UI_DOWN) == 7 && aud_move(7, 8, TG_UI_DOWN) == 3, "4x2 down and back");
    CHECK(aud_move(3, 6, TG_UI_DOWN) == 5 && aud_move(5, 6, TG_UI_RIGHT) == 4, "6 tiles: the last row has 2");
    CHECK(aud_move(3, 5, TG_UI_DOWN) == 4, "5 tiles: the last row has 1");
    for (int k = TG_UI_UP; k <= TG_UI_RIGHT; k++) CHECK(aud_move(0, 1, k) == 0, "one tile stays, key %d", k);
    CHECK(aud_move(0, 4, TG_UI_OK) == 0 && aud_move(2, 4, TG_UI_BACK) == 2, "other keys do not move");
}

static void lines(void)
{
    char l[24];
    int sel = 0;
    CHECK(aud_on_key(TG_UI_RIGHT, &sel, 4, l, sizeof l) == ACT_MOVE && sel == 1 && !strcmp(l, "sel 1\n"), "move: %s", l);
    CHECK(aud_on_key(TG_UI_DOWN, &sel, 4, l, sizeof l) == ACT_MOVE && sel == 3 && !strcmp(l, "sel 3\n"), "move: %s", l);
    CHECK(aud_on_key(TG_UI_OK, &sel, 4, l, sizeof l) == ACT_PICK && !strcmp(l, "pick 3\n"), "pick: %s", l);
    CHECK(aud_on_key(TG_UI_BACK, &sel, 4, l, sizeof l) == ACT_STOP && !strcmp(l, "stop\n"), "stop: %s", l);
    CHECK(aud_on_key(TG_UI_EXIT, &sel, 4, l, sizeof l) == ACT_STOP && !strcmp(l, "stop\n"), "exit: %s", l);
    sel = 0;
    CHECK(aud_on_key(TG_UI_UP, &sel, 1, l, sizeof l) == ACT_NONE && !l[0], "a move that goes nowhere sends nothing");
    CHECK(aud_on_key(TG_UI_NONE, &sel, 4, l, sizeof l) == ACT_NONE && !l[0], "no key sends nothing");
    CHECK(!strcmp(AUD_CMD_START, "audience start") && !strcmp(AUD_CMD_STOP, "audience stop"), "service commands");
    CHECK(!strcmp(AUD_SOCKET, "audience.sock"), "socket name");

    aud_copy_t t = { .band = 'R', .ch = 5, .mhz = 5806 };
    aud_label(l, sizeof l, &t);
    CHECK(!strcmp(l, "R5 5806"), "label %s", l);
    CHECK(aud_bars(-40) == 4 && aud_bars(-55) == 4 && aud_bars(-56) == 3 && aud_bars(-65) == 3 && aud_bars(-66) == 2 &&
          aud_bars(-75) == 2 && aud_bars(-76) == 1 && aud_bars(-85) == 1 && aud_bars(-86) == 0 && aud_bars(-120) == 0,
          "bars");
}

/* ---- a tile read while it is written ---------------------------------------------------- */

#define SLOT (sizeof(aud_slot_t) + AUD_TILE_BYTES)

static uint8_t *ring(int slots)
{
    uint8_t *m = mmap(NULL, sizeof(aud_hdr_t) + (size_t)slots * SLOT, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    if (m == MAP_FAILED) { perror("mmap"); exit(2); }
    return m;
}

static aud_slot_t *slot_at(uint8_t *m, int i) { return (aud_slot_t *)(m + sizeof(aud_hdr_t) + (size_t)i * SLOT); }

static void keys_in_starting(void)
{
    keyq_t q = { { 0 }, 0 };
    CHECK(keyq_next(&q, TG_UI_RIGHT, 0) == TG_UI_NONE && keyq_next(&q, TG_UI_DOWN, 0) == TG_UI_NONE &&
          keyq_next(&q, TG_UI_NONE, 0) == TG_UI_NONE && q.n == 2, "keys wait while the grid is not up, %d kept", q.n);
    CHECK(keyq_next(&q, TG_UI_OK, 1) == TG_UI_RIGHT, "the oldest comes first");
    CHECK(keyq_next(&q, TG_UI_NONE, 1) == TG_UI_DOWN && keyq_next(&q, TG_UI_NONE, 1) == TG_UI_OK && q.n == 0, "then in order");
    CHECK(keyq_next(&q, TG_UI_LEFT, 1) == TG_UI_LEFT && keyq_next(&q, TG_UI_NONE, 1) == TG_UI_NONE, "no queue: the key at once");
    for (int i = 0; i < 12; i++) keyq_next(&q, TG_UI_UP, 0);
    CHECK(q.n == KEYQ_MAX, "a full queue stops at %d", q.n);
}

static void fill(aud_slot_t *s, uint8_t v, uint32_t seq)
{
    s->band = 'R'; s->ch = (uint8_t)(seq & 7); s->mhz = (uint16_t)(5600 + (seq & 255)); s->state = AUD_LIVE; s->dbm = -60;
    memset(s + 1, v, AUD_TILE_BYTES);
    atomic_store(&s->seq, seq);
}

static void reads(void)
{
    uint8_t *m = ring(3);
    static aud_copy_t t;
    fill(slot_at(m, 1), 7, 2);
    atomic_store(&slot_at(m, 2)->seq, 5);                                  /* a write in progress */
    CHECK(aud_read_tile(m, sizeof(aud_hdr_t) + 3 * SLOT, SLOT, 0, &t) == 0, "never written (seq 0) is skipped");
    CHECK(aud_read_tile(m, sizeof(aud_hdr_t) + 3 * SLOT, SLOT, 2, &t) == 0, "odd seq is skipped");
    CHECK(aud_read_tile(m, sizeof(aud_hdr_t) + 3 * SLOT, SLOT, 1, &t) == 1 && t.seq == 2 && t.nv12[0] == 7 &&
          t.nv12[AUD_TILE_BYTES - 1] == 7 && t.band == 'R' && t.state == AUD_LIVE && t.dbm == -60, "a whole tile is copied");
    CHECK(aud_read_tile(m, sizeof(aud_hdr_t) + 3 * SLOT, SLOT, 3, &t) == -1, "a slot past the mapping is refused");
    CHECK(aud_read_tile(m, sizeof(aud_hdr_t) + 3 * SLOT, SLOT - 1, 1, &t) == -1, "a slot too small for a tile is refused");
    munmap(m, sizeof(aud_hdr_t) + 3 * SLOT);
}

static _Atomic int writer_done;

/* Whole once in a while: a pause of up to ~20 us after each write, so some reads find a tile between two writes. */
static void *writer(void *arg)
{
    aud_slot_t *s = arg;
    for (uint32_t k = 0; k < 20000; k++) {
        atomic_store_explicit(&s->seq, 2 * k + 1, memory_order_release);
        atomic_thread_fence(memory_order_release);
        s->mhz = (uint16_t)((k + 1) & 0xffff);
        memset(s + 1, (int)((k + 1) & 255), AUD_TILE_BYTES);
        atomic_store_explicit(&s->seq, 2 * k + 2, memory_order_release);
        for (volatile uint32_t d = 0; d < k * 2654435761u % 20000; d++) {}
    }
    atomic_store(&writer_done, 1);
    return NULL;
}

/* The child overwrites a tile while it is read: what comes back is one write's, never a mix of two. */
static void torn(void)
{
    uint8_t *m = ring(1);
    static aud_copy_t t;
    pthread_t th;
    pthread_create(&th, NULL, writer, slot_at(m, 0));
    int got = 0, skipped = 0, mixed = 0;
    while (!atomic_load(&writer_done)) {
        if (aud_read_tile(m, sizeof(aud_hdr_t) + SLOT, SLOT, 0, &t) != 1) { skipped++; continue; }
        got++;
        const uint8_t v = (uint8_t)((t.seq / 2) & 255);
        int ok = t.mhz == (uint16_t)(t.seq / 2);
        for (int i = 0; i < AUD_TILE_BYTES; i += 997) ok &= t.nv12[i] == v;
        ok &= t.nv12[0] == v && t.nv12[AUD_TILE_BYTES - 1] == v;
        mixed += !ok;
    }
    pthread_join(th, NULL);
    CHECK(mixed == 0, "%d of %d tiles read were a mix of two writes", mixed, got);
    CHECK(got > 100 && skipped > 0, "the test must meet the writer: %d read, %d skipped", got, skipped);
    munmap(m, sizeof(aud_hdr_t) + SLOT);
}

int main(void)
{
    layout();
    colour();
    age_dot();
    moves();
    lines();
    keys_in_starting();
    reads();
    torn();
    if (fails) { printf("%d failed\n", fails); return 1; }
    puts("ok");
    return 0;
}
