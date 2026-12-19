// SPDX-License-Identifier: AGPL-3.0-or-later
/* view/audience.c and audtile.h on the host. The pure parts first: the tile set, the scale to 320x240, the mosaic's
 * rectangles, the status text, the control lines and the ring a reader never sees torn. Then the whole child with a
 * pretended radio that carries a flat NTSC picture of a different brightness on each live channel: every tile shows
 * its own channel's picture, a channel that goes away is marked stale with its last picture, the mosaic on cast.sock
 * has each tile in its rectangle, `pick` appends the channel's set-mode line and ends the child, and a radio that
 * gives nothing ends it with SCAN_DEAF. */
#define _GNU_SOURCE
#define AUD_MIN_HOP_MS 20               /* the host's radio is a few ms away, not a hundred */
#include "../files_lock.h"
static int spy_cmd_append(const char *path, const char *line);
#define cmd_append spy_cmd_append       /* sees what the pick has set by the time its command goes out */
static char g_settings[240];            /* the mod's settings file (TG_PATH_CONFIG/analog.conf), empty: none */
#define AUD_SETTINGS g_settings
static int g_idle_ms = 60000;           /* no client for this long ends the child: far off, but for the test of it */
#define AUD_IDLE_MS g_idle_ms
#include "../view/audience.c"
#include <assert.h>
#include <ftw.h>
#include <math.h>
#include <sys/wait.h>
#include <time.h>

static int g_flags_at_append = -1;      /* the last pick line's pick_want * 10 + leave_tuned, then */
#undef cmd_append
static int spy_cmd_append(const char *path, const char *line) {
    if (!strncmp(line, "set-mode", 8)) g_flags_at_append = atomic_load(&A.pick_want) * 10 + atomic_load(&A.leave_tuned);
    return cmd_append(path, line);
}

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __func__, __LINE__, #c); fails++; } } while (0)

/* ---- the pretended radio ---- */
#define FS 15360000.0
static const double PL = FS / 15734.2657;
static const double US = FS / 1e6;
static _Atomic int g_mhz, g_streaming, g_mute, g_tunes, g_starts, g_stuck;   /* stuck: radio_tune does not return */
static _Atomic int g_trace[1024], g_trace_n;                                  /* channel of each tune, in order */
static double g_n0, g_phase;
static long g_fed;
static uint64_t g_rs = 88172645463325252ull;
static _Atomic int g_bright[1000];      /* per MHz - 5000: picture brightness in 1/100 of the range; 0: nothing there */
static long g_last_fed[1000];           /* samples handed over in the last visit on that MHz */
static _Atomic int g_visit_count[1000]; /* visits started on that MHz */
static _Atomic uint32_t g_flags_seen;   /* the flags of the last stream asked for */
static unsigned g_chunk_frames;         /* frames the last stream asked for in a request */
static int g_noise_peak = 80;
static double g_noise_amp = 0.08;       /* phase noise a sample */
static int g_salt;                      /* 1: each visit's noise is new (the same picture, other noise) */

static double urand(void) { g_rs ^= g_rs << 13; g_rs ^= g_rs >> 7; g_rs ^= g_rs << 17; return (double)(g_rs >> 11) / 9007199254740992.0; }

/* sync_test.c's NTSC: frequency in radians a sample, blanking -0.65, sync 0.45 below, white 1.1 above blanking */
static double video(double n, double b) {
    const double t = (n - g_n0) / PL;
    const long hl = (long)floor(2 * t);
    const long j = ((hl % 1050) + 1050) % 1050, fj = j % 525;
    const double x = (2 * t - (double)hl) * PL / 2 / US;
    const int eq = fj < 6 || (fj >= 12 && fj < 18), broad = fj >= 6 && fj < 12, start = j % 2 == 0, normal = fj >= 18;
    if ((eq && x < 2.3) || (broad && x < 27.1) || (normal && start && x < 4.7)) return -0.65 - 0.45;
    const double lx = start ? x : x + PL / 2 / US;
    if (normal && fj >= 42 && lx > 10.9 && lx < 62.0) return -0.65 + 1.1 * b;
    return -0.65;
}

static _Atomic int g_closes, g_tuned_closes;
int radio_open(void) { return 0; }
void radio_close(void) { g_streaming = 0; g_closes++; }
void radio_close_tuned(void) { g_streaming = 0; g_tuned_closes++; }
void radio_gain(int db) { (void)db; }
void radio_gain_again(int db) { (void)db; }
int radio_tune(int mhz) {
    usleep(5000); while (g_stuck) usleep(1000);
    const int n = atomic_load(&g_trace_n);
    if (n < 1024) { atomic_store(&g_trace[n], mhz); atomic_store(&g_trace_n, n + 1); }
    g_mhz = mhz; g_tunes++; return 0;
}
int radio_start_chunks(int antennas, uint32_t flags, unsigned frames) {
    (void)antennas;
    atomic_store(&g_flags_seen, flags);
    g_chunk_frames = frames;
    g_streaming = !g_mute;
    /* the same stream of a channel on every visit (so a tile's picture is the same each time it is made), a line phase of
     * its own: nobody's transmitter is in step with the goggles */
    g_fed = 0;
    g_phase = 0;
    g_rs = 88172645463325252ull ^ ((uint64_t)g_mhz * 2654435761u) ^ (g_salt ? (uint64_t)g_starts * 0x9e3779b97f4a7c15ull : 0);
    g_n0 = 1000.0 + (g_mhz % 97) * 977.3;
    g_starts++;
    if (g_mhz >= 5000 && g_mhz < 6000) g_visit_count[g_mhz - 5000]++;
    return 0;
}
int radio_start(int antennas, uint32_t flags) { return radio_start_chunks(antennas, flags, 64); }
void radio_stop(void) { g_streaming = 0; if (g_mhz >= 5000 && g_mhz < 6000) g_last_fed[g_mhz - 5000] = g_fed; }
void radio_done(void) {}
radio_frame_t *radio_next(int ms) {
    static radio_frame_t f;
    if (!g_streaming) { usleep((useconds_t)ms * 1000); return NULL; }
    const int n = 8176, b100 = g_bright[g_mhz - 5000];
    memset(&f, 0, sizeof f);
    f.gain = RADIO_GAIN_NONE;
    f.u.h.n = (uint16_t)n;
    f.u.h.peak = (uint16_t)(b100 ? 450 : g_noise_peak);
    uint8_t *ph = f.u.bytes + sizeof f.u.h;
    for (int i = 0; i < n; i++) {
        const double at = (double)(g_fed + i);
        g_phase += (b100 ? video(at, b100 / 100.0) : 0) + g_noise_amp * (urand() + urand() + urand() - 1.5);
        ph[i] = b100 ? (uint8_t)((long)lrint(g_phase * 256 / (2 * M_PI)) & 255) : (uint8_t)(urand() * 256);
    }
    g_fed += n;
    return &f;
}
void radio_stats(radio_stats_t *s) { memset(s, 0, sizeof *s); }
uint64_t now_us(void) { return cast_now_us(); }

/* ---- helpers ---- */
static int rm_one(const char *p, const struct stat *st, int type, struct FTW *w) { (void)st; (void)type; (void)w; return remove(p); }
static void rm_rf(const char *dir) { nftw(dir, rm_one, 8, FTW_DEPTH | FTW_PHYS); }

static void put(const char *path, const char *text) {
    FILE *f = fopen(path, "w");
    assert(f);
    fputs(text, f);
    fclose(f);
}

static int get(const char *path, char *b, size_t n) {
    FILE *f = fopen(path, "r");
    if (!f) return -1;
    const size_t k = fread(b, 1, n - 1, f);
    fclose(f);
    b[k] = 0;
    return (int)k;
}

static double mean(const uint8_t *p, int stride, int x0, int y0, int w, int h) {
    double s = 0;
    for (int y = y0; y < y0 + h; y++) for (int x = x0; x < x0 + w; x++) s += p[y * stride + x];
    return s / (w * h);
}

/* ---- tile set ---- */
static const char *SCAN =
    "# band ch freq_mhz nf_hex rms est_dbm hit\n"
    "A 1 5865 0x0a10 40.00 -70 0\n"
    "R 1 5658 0x0a10 800.00 -48 1\n"          /* a hit */
    "R 5 5806 0x0a10 400.00 -55 1\n"          /* a hit, also remembered below */
    "F 4 5800 0x0a10 90.00 -61 1\n"           /* a hit */
    "F 8 5880 0x0a10 100.00 -60 1\n"
    "R 7 5880 0x0a10 100.00 -60 1\n"          /* the same frequency as F8: once */
    "L 1 5333 0x0a10 100.00 -50 1\n"          /* below the radio's range: never */
    "X 1 4990 0x0a10 100.00 -50 1\n"
    "B 1 5733 0x0a10 20.00 -80 0\n";

static void tile_set(void) {
    aud_tile_t t[AUD_TILES_MAX];
    int n = aud_tiles_build(AUD_SRC_DETECTED, SCAN, -1, 0, t);
    CHECK(n == 4);                                      /* R1, R5, F4, F8/R7 */
    for (int i = 1; i < n; i++) CHECK(t[i - 1].mhz < t[i].mhz);
    CHECK(t[0].mhz == 5658 && t[0].band == 'R' && t[0].ch == 1);
    for (int i = 0; i < n; i++) CHECK(analog_tunable(analog_band_index(t[i].band), t[i].ch - 1));
    int fs = 0;
    for (int i = 0; i < n; i++) fs += t[i].mhz == 5880;
    CHECK(fs == 1);

    /* the remembered channel joins, once, under its own name */
    n = aud_tiles_build(AUD_SRC_DETECTED, SCAN, analog_band_index('R'), 4, t);
    CHECK(n == 4);
    n = aud_tiles_build(AUD_SRC_DETECTED, SCAN, analog_band_index('A'), 7, t);   /* A8 5725 */
    CHECK(n == 5);
    int a8 = 0;
    for (int i = 0; i < n; i++) a8 += t[i].mhz == 5725 && t[i].band == 'A' && t[i].ch == 8;
    CHECK(a8 == 1);

    /* an empty or hitless search: Raceband */
    n = aud_tiles_build(AUD_SRC_DETECTED, "", -1, 0, t);
    CHECK(n == 8 && t[0].band == 'R' && t[0].mhz == 5658 && t[7].mhz == 5917);
    n = aud_tiles_build(AUD_SRC_DETECTED, "R 1 5658 0x0a10 800.00 -48 0\n", analog_band_index('A'), 0, t);
    CHECK(n == 8 && t[0].band == 'R');
    n = aud_tiles_build(AUD_SRC_DETECTED, NULL, -1, 0, t);
    CHECK(n == 8);

    /* never more than eight, the weakest cut, the remembered one kept */
    char many[4096] = "";
    int off = 0;
    for (int c = 0; c < 8; c++) off += snprintf(many + off, sizeof many - (size_t)off, "A %d %d 0x0 10.00 %d 1\n", c + 1, ANALOG_MHZ[0][c], -50 - c);
    for (int c = 0; c < 8; c++) off += snprintf(many + off, sizeof many - (size_t)off, "R %d %d 0x0 10.00 %d 1\n", c + 1, ANALOG_MHZ[4][c], -60 - c);
    n = aud_tiles_build(AUD_SRC_DETECTED, many, analog_band_index('R'), 7, t);   /* R8 is the weakest hit of all */
    CHECK(n == 8);
    int r8 = 0;
    for (int i = 0; i < n; i++) { r8 += t[i].mhz == 5917; CHECK(i == 0 || t[i - 1].mhz < t[i].mhz); }
    CHECK(r8 == 1);

    /* a band: its tunable channels, all of them */
    n = aud_tiles_build(AUD_SRC_BOSCAM_B, SCAN, -1, 0, t);
    CHECK(n == 8 && t[0].band == 'B' && t[0].mhz == 5733 && t[7].mhz == 5866);
    n = aud_tiles_build(AUD_SRC_RACEBAND, "", -1, 0, t);
    CHECK(n == 8 && t[4].mhz == 5806);
    CHECK(aud_source_parse("Fatshark") == AUD_SRC_FATSHARK && aud_source_parse("Boscam E") == AUD_SRC_BOSCAM_E && aud_source_parse("x") == AUD_SRC_LIVE && aud_source_parse("Detected") == AUD_SRC_DETECTED);
    n = aud_tiles_build(AUD_SRC_FATSHARK, "", -1, 0, t);
    CHECK(n == 8 && t[0].band == 'F' && t[0].mhz == 5740);

    aud_conf_t c;
    aud_conf_reset(&c);
    aud_conf_parse("mode=1\nband=R\nchannel=4\n", &c);          /* the state file: the remembered channel */
    CHECK(c.src == AUD_SRC_LIVE && !c.smooth && c.colour && c.rem_band == analog_band_index('R') && c.rem_ch0 == 4);
    aud_conf_parse_settings("audience_channels=Boscam A\naudience_dwell=Smooth\naudience_colour=0\n", &c);
    CHECK(c.src == AUD_SRC_BOSCAM_A && c.smooth && !c.colour && c.rem_band == analog_band_index('R') && c.rem_ch0 == 4);
    aud_conf_reset(&c);
    aud_conf_parse("band=R\nchannel=4\n", &c);          /* analog was never on: nothing remembered */
    CHECK(c.src == AUD_SRC_LIVE && !c.smooth && c.colour && c.rem_band == -1);
    aud_conf_parse_settings(NULL, &c);                  /* no settings file: defaults stay */
    CHECK(c.src == AUD_SRC_LIVE);
    aud_conf_parse_settings("audience_channels=Detected\n", &c);
    CHECK(c.src == AUD_SRC_DETECTED);
    aud_conf_parse_settings("audience_channels=Live\n", &c);
    CHECK(c.tiles == 4);                                /* four tiles unless the setting says otherwise */
    aud_conf_parse_settings("audience_tiles=2\n", &c);
    CHECK(c.tiles == 2);
    aud_conf_parse_settings("audience_tiles=8\n", &c);
    CHECK(c.tiles == 8);
    aud_conf_parse_settings("audience_tiles=5\n", &c);
    CHECK(c.tiles == 4);
    CHECK(c.src == AUD_SRC_LIVE && !c.smooth && c.colour);
    CHECK(c.wide == 1);                                 /* the picture's bandwidth: 20 MHz unless the setting says 10 */
    aud_conf_parse_settings("bandwidth=10 MHz\n", &c);
    CHECK(c.wide == 0);
    aud_conf_parse_settings("bandwidth=20 MHz\n", &c);
    CHECK(c.wide == 1);
}

/* ---- scale ---- */
static void scale(void) {
    static uint8_t y[288][640], cb[288][320], cr[288][320], out[AUD_TILE_BYTES];
    /* NTSC: luma = 2 * line + (x even ? 0 : 1) -> each row averages its two pixels, one line each */
    for (int l = 0; l < 240; l++) {
        for (int x = 0; x < 640; x++) y[l][x] = (uint8_t)(l + (x & 1) * 2);
        memset(cb[l], 100 + l / 4, 320);
        memset(cr[l], 200 - l / 4, 320);
    }
    aud_scale_nv12(&y[0][0], &cb[0][0], &cr[0][0], 240, out);
    int bad = 0;
    for (int r = 0; r < 240; r++) for (int x = 0; x < 320; x++) bad += out[r * 320 + x] != r + 1;
    CHECK(bad == 0);
    const uint8_t *uv = out + 320 * 240;
    /* chroma rows average two lines: (100 + (2r)/4 + 100 + (2r+1)/4) / 2 */
    bad = 0;
    for (int r = 0; r < 120; r++) for (int x = 0; x < 160; x++) {
        const int e = (100 + (2 * r) / 4 + 100 + (2 * r + 1) / 4 + 1) / 2, f = (200 - (2 * r) / 4 + 200 - (2 * r + 1) / 4 + 1) / 2;
        bad += uv[r * 320 + 2 * x] != e || uv[r * 320 + 2 * x + 1] != f;
    }
    CHECK(bad == 0);

    /* PAL: 288 lines to 240 rows, six lines to five: a ramp of the line number comes out as the mean of its lines */
    for (int l = 0; l < 288; l++) { memset(y[l], l * 255 / 287, 640); memset(cb[l], 128, 320); memset(cr[l], 128, 320); }
    aud_scale_nv12(&y[0][0], &cb[0][0], &cr[0][0], 288, out);
    double worst = 0;
    for (int r = 0; r < 240; r++) {
        double s = 0, lo = r * 1.2, hi = (r + 1) * 1.2;
        for (int k = (int)lo; k < 288 && k < hi; k++) s += (k + 1 > hi ? hi : k + 1) > lo ? ((k + 1 < hi ? k + 1 : hi) - (k > lo ? k : lo)) * (k * 255 / 287) : 0;
        const double e = s / 1.2, d = fabs(e - out[r * 320 + 7]);
        if (d > worst) worst = d;
    }
    CHECK(worst <= 1.0);
    CHECK(out[0] == 0 && out[239 * 320] >= 253);
    CHECK(out[320 * 240] == 128 && out[320 * 240 + 1] == 128);
}

/* ---- mosaic ---- */
static void mosaic_layout(void) {
    /* tiles 1, 2, 4: (i % 2) * 320, (i / 2) * 240, 320x240; 3: 428x320 at (0, 80), two 212x160 at (428, 80) and (428, 240);
     * 5..8: (i % 4) * 160, (i / 4) * 240, 160x240 (Screen Cast's tileRect must give the same) */
    for (int tiles = 1; tiles <= 8; tiles++)
        for (int i = 0; i < tiles; i++) {
            int x, y, w, h;
            aud_rect(tiles, i, &x, &y, &w, &h);
            if (tiles == 3) CHECK(i == 0 ? (x == 0 && y == 80 && w == 428 && h == 320) : (x == 428 && y == 80 + (i - 1) * 160 && w == 212 && h == 160));
            else if (tiles <= 4) CHECK(x == (i % 2) * 320 && y == (i / 2) * 240 && w == 320 && h == 240);
            else CHECK(x == (i % 4) * 160 && y == (i / 4) * 240 && w == 160 && h == 240);
            CHECK(x + w <= 640 && y + h <= 480);
        }
    static uint8_t fy[AUD_FIELD_W * AUD_FIELD_H], fcb[320 * AUD_FIELD_H], fcr[320 * AUD_FIELD_H], px[AUD_TILE_BYTES];
    for (int tiles = 3; tiles <= 8; tiles += tiles == 3 ? 1 : 4) {
        aud_mosaic_clear(fy, fcb, fcr);
        for (int i = 0; i < tiles; i++) {
            memset(px, 40 + 20 * i, AUD_W * AUD_H);
            memset(px + AUD_W * AUD_H, 60 + 10 * i, AUD_W * AUD_H / 2);
            aud_mosaic_place(fy, fcb, fcr, tiles, i, px);
        }
        int wrong = 0;
        for (int row = 0; row < 480; row++) for (int col = 0; col < 640; col++) {      /* the 640x480 frame the viewer sees */
            int slot = -1;
            for (int i = 0; i < tiles && slot < 0; i++) {
                int x, y, w, h;
                aud_rect(tiles, i, &x, &y, &w, &h);
                if (col >= x && col < x + w && row >= y && row < y + h) slot = i;
            }
            if (slot < 0) wrong += fy[(row / 2) * AUD_FIELD_W + col] != 16;                  /* outside the tiles: black (3 tiles) */
            else wrong += fy[(row / 2) * AUD_FIELD_W + col] != 40 + 20 * slot || fcb[(row / 2) * 320 + col / 2] != 60 + 10 * slot;
        }
        CHECK(wrong == 0);
        aud_mosaic_frame(fy, fcb, fcr, tiles, 1);
        int x, y, w, h;
        aud_field_rect(tiles, 1, &x, &y, &w, &h);
        CHECK(fy[y * AUD_FIELD_W + x + 1] == 235 && fy[(y + h - 1) * AUD_FIELD_W + x + w / 2] == 235 && fy[(y + h / 2) * AUD_FIELD_W + x + w - 2] == 235);
        CHECK(fy[(y + h / 2) * AUD_FIELD_W + x + w / 2] == 60);             /* inside: the tile */
        CHECK(fy[(y + h / 2) * AUD_FIELD_W + x + 2] == 60);
    }
}

/* ---- status text ---- */
static void status_text(void) {
    aud_row_t r[AUD_TILES_MAX] = { { 'R', 1, 5658, AUD_LIVE, 1, -52, 140 }, { 'R', 2, 5695, AUD_NONE, 0, -90, 0 }, { 'F', 4, 5800, AUD_STALE, 2, -61, 2500 } }, p[AUD_TILES_MAX];
    char text[512];
    CHECK(aud_status_format(text, sizeof text, 3, 17, 2, 162, r) > 0);
    CHECK(!strncmp(text, "tiles=3 cycle=17 selected=2 hop_ms=162\n0 R 1 5658 live ntsc -52 140\n1 R 2 5695 none - -90 0\n2 F 4 5800 stale pal -61 2500\n", 100));
    int tiles, sel, hop;
    unsigned cycle;
    CHECK(aud_status_parse(text, &tiles, &cycle, &sel, &hop, p) == 0);
    CHECK(tiles == 3 && cycle == 17 && sel == 2 && hop == 162);
    for (int i = 0; i < 3; i++)
        CHECK(p[i].band == r[i].band && p[i].ch == r[i].ch && p[i].mhz == r[i].mhz && p[i].state == r[i].state && p[i].standard == r[i].standard &&
              p[i].dbm == r[i].dbm && p[i].age_ms == r[i].age_ms);
    CHECK(aud_status_format(text, 20, 3, 17, 2, 162, r) < 0);
    CHECK(aud_status_parse("tiles=2 cycle=1 selected=0 hop_ms=5\n0 R 1 5658 live ntsc -52 140\n", &tiles, &cycle, &sel, &hop, p) < 0);
}

/* ---- control lines, pick ---- */
static void controls(void) {
    int slot = -1;
    CHECK(aud_ctl_parse("pick 3", 5, &slot) == AUD_CTL_PICK && slot == 3);
    CHECK(aud_ctl_parse("sel 0", 5, &slot) == AUD_CTL_SEL && slot == 0);
    CHECK(aud_ctl_parse("stop", 5, &slot) == AUD_CTL_STOP);
    CHECK(aud_ctl_parse("pick 5", 5, &slot) == AUD_CTL_NONE && aud_ctl_parse("pick -1", 5, &slot) == AUD_CTL_NONE);
    CHECK(aud_ctl_parse("pick 3x", 5, &slot) == AUD_CTL_NONE && aud_ctl_parse("pick", 5, &slot) == AUD_CTL_NONE && aud_ctl_parse("hello", 5, &slot) == AUD_CTL_NONE);

    char dir[] = "/tmp/tg-aud-XXXXXX", cmd[200], b[256];
    assert(mkdtemp(dir));
    snprintf(cmd, sizeof cmd, "%s/analog.cmd", dir);
    memset(&A, 0, sizeof A);
    snprintf(A.cmd, sizeof A.cmd, "%s", cmd);
    snprintf(A.conf, sizeof A.conf, "%s/analog.conf", dir);
    aud_tile_t t[AUD_TILES_MAX];
    A.tiles = aud_tiles_build(AUD_SRC_RACEBAND, "", -1, 0, t);
    memcpy(A.tile, t, sizeof t);
    static uint8_t map[AUD_MAP_SIZE];
    A.map = map;
    aud_ring_init(map, A.tiles, t);
    control("sel 3");
    CHECK(atomic_load(&aud_hdr(map)->selected) == 3);
    control("sel 9");
    CHECK(atomic_load(&aud_hdr(map)->selected) == 3);
    control("nonsense");
    CHECK(access(cmd, F_OK) != 0 && !atomic_load(&A.end));
    put(A.conf, "mode=1\nband=B\nchannel=1\naudience_dwell=Smooth\nfreq_mhz=5752\n");
    control("pick 3");
    get(cmd, b, sizeof b);
    CHECK(!strcmp(b, "set-mode analog band R ch 4 freq 5769\n") && atomic_load(&A.end));
    CHECK(g_flags_at_append == 41);     /* the service may end us the moment the line is out: the handoff is already asked for */
    CHECK(atomic_load(&A.pick_want) == 4 && atomic_load(&A.leave_tuned));
    char conf[200];
    get(A.conf, conf, sizeof conf);
    CHECK(!strcmp(conf, "mode=1\nband=R\nchannel=3\naudience_dwell=Smooth\nfreq_mhz=5769\nlocked=1\n"));
    unlink(cmd);
    atomic_store(&A.end, 0);
    control("stop");
    get(cmd, b, sizeof b);
    CHECK(!strcmp(b, "audience stop\n") && atomic_load(&A.end));
    get(A.conf, conf, sizeof conf);
    CHECK(strstr(conf, "channel=3\n") && strstr(conf, "freq_mhz=5769\n"));

    /* a command that cannot be written: no pick, and no handoff for a pick that did not happen */
    {
        char keep[sizeof A.cmd];
        memcpy(keep, A.cmd, sizeof keep);
        snprintf(A.cmd, sizeof A.cmd, "%s/no/such/dir/analog.cmd", dir);
        atomic_store(&A.end, 0);
        atomic_store(&A.pick_want, 0);
        atomic_store(&A.leave_tuned, 0);
        control("pick 1");
        CHECK(!atomic_load(&A.end) && atomic_load(&A.pick_want) == 0 && !atomic_load(&A.leave_tuned));
        memcpy(A.cmd, keep, sizeof keep);
    }

    /* a conf that cannot be written does not keep the pick from going */
    unlink(cmd);
    atomic_store(&A.end, 0);
    unlink(A.conf);
    mkdir(A.conf, 0755);
    control("pick 0");
    get(cmd, b, sizeof b);
    CHECK(!strcmp(b, "set-mode analog band R ch 1 freq 5658\n") && atomic_load(&A.end));
    rmdir(A.conf);

    /* conf text: keys in place, new ones appended, other lines and duplicates as they were */
    {
        const char *const kv[][2] = { { "mode", "1" }, { "band", "R" }, { "locked", "1" } };
        char o[128];
        CHECK(aud_conf_set(NULL, kv, 3, o, sizeof o) == 23 && !strcmp(o, "mode=1\nband=R\nlocked=1\n"));
        CHECK(aud_conf_set("a=1\nmode=0\nband=A\nmode=0\n", kv, 3, o, sizeof o) > 0 && !strcmp(o, "a=1\nmode=1\nband=R\nmode=0\nlocked=1\n"));
        CHECK(aud_conf_set("modest=1\n", kv, 3, o, sizeof o) > 0 && !strcmp(o, "modest=1\nmode=1\nband=R\nlocked=1\n"));
        CHECK(aud_conf_set("a=1\n", kv, 3, o, 10) == -1);   /* too small: refused, not cut */
    }
    rm_rf(dir);
}

/* ---- the ring ---- */
static aud_slot_t g_meta_w;
static uint8_t *g_ring_map;
static _Atomic int g_ring_stop;
static void *ring_writer(void *a) {
    (void)a;
    static uint8_t px[AUD_TILE_BYTES];
    for (uint64_t n = 1; !g_ring_stop; n++) {
        memset(px, (int)(n & 0xff), sizeof px);
        g_meta_w.pts_us = n;
        g_meta_w.mhz = (uint16_t)(n & 0xffff);
        g_meta_w.hop_ms = (uint32_t)(n & 0xffffffffu);
        aud_ring_write(g_ring_map, 2, &g_meta_w, px);
        usleep(50);                     /* a tile is written every 100 ms or so; flat out the reader would never get one */
    }
    return NULL;
}

static void ring(void) {
    static uint8_t map[AUD_MAP_SIZE], px[AUD_TILE_BYTES];
    aud_tile_t t[AUD_TILES_MAX];
    const int n = aud_tiles_build(AUD_SRC_RACEBAND, "", -1, 0, t);
    aud_ring_init(map, n, t);
    g_ring_map = map;
    g_meta_w = (aud_slot_t){ .band = 'R', .ch = 3, .state = AUD_LIVE };
    aud_slot_t m;
    CHECK(aud_ring_read(map, 2, &m, px) < 0);                       /* never written */
    CHECK(aud_slot(map, 2)->mhz == 5732 && aud_slot(map, 2)->ch == 3);  /* but named */
    pthread_t th;
    pthread_create(&th, NULL, ring_writer, NULL);
    struct timespec t0;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    long ok = 0, rejected = 0, torn = 0;
    for (;;) {
        struct timespec t1;
        clock_gettime(CLOCK_MONOTONIC, &t1);
        if ((t1.tv_sec - t0.tv_sec) * 1000 + (t1.tv_nsec - t0.tv_nsec) / 1000000 >= 2000) break;
        if (aud_ring_read(map, 2, &m, px) < 0) { rejected++; continue; }
        ok++;
        const uint8_t v = (uint8_t)(m.pts_us & 0xff);
        int same = m.mhz == (uint16_t)(m.pts_us & 0xffff) && m.hop_ms == (uint32_t)(m.pts_us & 0xffffffffu);
        for (int i = 0; i < AUD_TILE_BYTES && same; i += 64) same = px[i] == v;
        same = same && px[AUD_TILE_BYTES - 1] == v;
        torn += !same;
        CHECK(m.band == 'R' && m.state == AUD_LIVE && !(atomic_load(&m.seq) & 1) && atomic_load(&m.seq) != 0);
    }
    g_ring_stop = 1;
    pthread_join(th, NULL);
    printf("ring: %ld whole tiles read, %ld refused while written, %ld torn\n", ok, rejected, torn);
    CHECK(ok > 100 && torn == 0);
    g_ring_stop = 0;
}

/* ---- the picked tile handed to the picture child ---- */
static void pick_tile(void) {
    static uint8_t tile[AUD_TILE_BYTES], file[sizeof(aud_pick_t)], out[AUD_TILE_BYTES];
    for (int y = 0; y < AUD_H; y++)
        for (int x = 0; x < AUD_W; x++) tile[y * AUD_W + x] = (uint8_t)((x * 3 + y * 5) & 255);
    for (int i = 0; i < AUD_W * AUD_H / 4; i++) {
        tile[AUD_W * AUD_H + 2 * i] = (uint8_t)((i + 7) & 255);
        tile[AUD_W * AUD_H + 2 * i + 1] = (uint8_t)((i * 3 + 11) & 255);
    }
    aud_pick_format(file, 5880, 'R', 7, tile);
    CHECK(aud_pick_parse(file, sizeof file, 5880, out) == 1 && !memcmp(out, tile, AUD_TILE_BYTES));
    CHECK(aud_pick_parse(file, sizeof file, 5806, NULL) == 0);
    CHECK(aud_pick_parse(file, sizeof file - 1, 5880, NULL) == 0);
    file[0] ^= 1;
    CHECK(aud_pick_parse(file, sizeof file, 5880, NULL) == 0);
    file[0] ^= 1;

    /* 2x the tile: exactly every second pixel of the source */
    static uint8_t y2[640 * 480], uv2[640 * 240];
    aud_tile_to_picture(tile, y2, uv2, 640, 640, 480);
    for (int y = 0; y < 480; y += 71)
        for (int x = 0; x < 640; x += 67) CHECK(y2[y * 640 + x] == tile[(y / 2) * AUD_W + x / 2]);
    for (int y = 0; y < 240; y += 37)
        for (int x = 0; x < 640; x += 41) {
            const int sx = (x / 2) * (AUD_W / 2) / (640 / 2), sy = y * (AUD_H / 2) / 240;
            CHECK(uv2[y * 640 + x] == tile[AUD_W * AUD_H + sy * AUD_W + 2 * sx + (x & 1)]);
        }
    /* the 4:3 picture: nearest neighbour against the exact source pixel of each destination pixel */
    static uint8_t bigy[1440 * 1080], biguv[1440 * 540];
    aud_tile_to_picture(tile, bigy, biguv, 1440, 1440, 1080);
    for (int y = 0; y < 1080; y += 53)
        for (int x = 0; x < 1440; x += 97) {
            const int sx = (int)((long)x * AUD_W / 1440), sy = (int)((long)y * AUD_H / 1080);
            CHECK(bigy[(size_t)y * 1440 + x] == tile[sy * AUD_W + sx]);
        }
    for (int y = 0; y < 540; y += 29)
        for (int x = 0; x < 1440; x += 61) {
            const int p = (x / 2) * 160 / 720, sy = (int)((long)y * 120 / 540);
            CHECK(biguv[(size_t)y * 1440 + x] == tile[AUD_W * AUD_H + sy * AUD_W + 2 * p + (x & 1)]);
        }
}

/* ---- the child with a pretended radio ---- */
static char g_dir[120], g_run[200];
static volatile int g_stop;
static int g_rc = -1;
static _Atomic int g_done;
static void *child(void *a) { (void)a; g_rc = audience_run(g_dir, g_run, &g_stop); g_done = 1; return NULL; }
static void start_child(pthread_t *th) {
    g_done = 0;
    g_rc = -1;
    pthread_create(th, NULL, child, NULL);
}
/* the child must end by itself within 5 s of what should end it; else it is told to, and the check fails */
static void end_child(pthread_t th) {
    for (int i = 0; i < 500 && !g_done; i++) usleep(10000);
    if (!g_done) { printf("FAIL %s: the child did not end\n", __func__); fails++; g_stop = 1; }
    pthread_join(th, NULL);
    g_stop = 0;
}

static int connect_to(const char *path, int *ring) {
    int s = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    struct sockaddr_un a = { .sun_family = AF_UNIX };
    snprintf(a.sun_path, sizeof a.sun_path, "%s", path);
    for (int i = 0; i < 300 && connect(s, (struct sockaddr *)&a, sizeof a) != 0; i++) usleep(10000);
    char one;
    struct iovec iov = { &one, 1 };
    union { char b[CMSG_SPACE(sizeof(int))]; struct cmsghdr align; } cb;
    struct msghdr m = { .msg_iov = &iov, .msg_iovlen = 1, .msg_control = cb.b, .msg_controllen = sizeof cb.b };
    assert(recvmsg(s, &m, 0) == 1);
    memcpy(ring, CMSG_DATA(CMSG_FIRSTHDR(&m)), sizeof(int));
    return s;
}

static int status_until(const char *want_states, aud_row_t *rows, int *tiles, unsigned min_cycle) {
    char st[300], text[1024];
    snprintf(st, sizeof st, "%s/%s", g_run, TG_AUDIENCE_STATUS);
    for (int i = 0; i < 1000; i++, usleep(10000)) {
        int sel, hop;
        unsigned cycle;
        if (get(st, text, sizeof text) <= 0 || aud_status_parse(text, tiles, &cycle, &sel, &hop, rows) != 0 || cycle < min_cycle) continue;
        int ok = 1;
        for (int k = 0; k < *tiles; k++) ok &= want_states[k] == 'l' ? rows[k].state == AUD_LIVE : want_states[k] == 's' ? rows[k].state == AUD_STALE : rows[k].state == AUD_NONE;
        if (ok) return 0;
    }
    return -1;
}

static void end_to_end(void) {
    snprintf(g_dir, sizeof g_dir, "/tmp/tg-aud-XXXXXX");
    assert(mkdtemp(g_dir));
    snprintf(g_run, sizeof g_run, "%s/run", g_dir);
    assert(mkdir(g_run, 0755) == 0);
    char p[300];
    snprintf(p, sizeof p, "%s/analog.conf", g_dir);
    put(p, "mode=1\nband=R\nchannel=4\n");   /* R5 is the channel that was on */
    snprintf(p, sizeof p, "%s/audience.sock", g_run);

    /* R1 .. R8: 5658 5695 5732 5769 5806 5843 5880 5917; brightness in 1/100 (the decoder reads a flat picture below
     * half of the range as noise: the levels of a real picture are higher) */
    memset((void *)g_bright, 0, sizeof g_bright);
    g_bright[5658 - 5000] = 50; g_bright[5732 - 5000] = 75; g_bright[5806 - 5000] = 100;
    g_mute = 0;
    pthread_t th;
    start_child(&th);

    int ring;
    const int s = connect_to(p, &ring);
    struct stat st;
    assert(fstat(ring, &st) == 0 && (size_t)st.st_size == AUD_MAP_SIZE);
    uint8_t *map = mmap(NULL, AUD_MAP_SIZE, PROT_READ, MAP_SHARED, ring, 0);
    assert(map != MAP_FAILED);
    const aud_hdr_t *h = (const aud_hdr_t *)map;
    CHECK(h->magic == AUD_MAGIC && h->version == 1 && h->tiles == 8 && h->width == 320 && h->height == 240 && h->slot_size == 64 + 320 * 240 * 3 / 2);
    CHECK(atomic_load(&h->selected) == 4);                   /* the grid starts on R5 */

    aud_row_t rows[AUD_TILES_MAX];
    int tiles = 0;
    /* live: R1 R3 R5; none: the others */
    static const char EXPECT[] = "lnlnlnnn";
    CHECK(status_until(EXPECT, rows, &tiles, 2) == 0);
    CHECK(tiles == 8 && rows[0].band == 'R' && rows[0].ch == 1 && rows[0].mhz == 5658 && rows[0].standard == 1);
    for (int i = 0; i < 8; i += 2) CHECK(rows[i].dbm > -120 && rows[i].age_ms < 5000);

    /* each live tile has its own channel's picture: brighter channel, brighter tile, spaced as the signals are */
    static uint8_t px[AUD_TILE_BYTES];
    double y[8];
    for (int i = 0; i < 8; i++) {
        aud_slot_t m;
        y[i] = -1;
        if (aud_ring_read((uint8_t *)map, i, &m, px) == 0) y[i] = mean(px, AUD_W, 60, 60, 200, 120);
    }
    printf("tile luma: R1 %.0f, R3 %.0f, R5 %.0f (a flat .5, .75, 1.0 of the range: about 126, 180, 235)\n", y[0], y[2], y[4]);
    CHECK(y[0] > 100 && y[2] > 100 && y[4] > 100);
    for (int i = 0; i < 8; i++) CHECK(i == 0 || i == 2 || i == 4 || fabs(y[i] - 16) < 0.5);       /* no picture: black */
    CHECK(y[0] < y[2] && y[2] < y[4] && y[2] - y[0] > 25 && y[4] - y[2] > 25);
    CHECK(fabs(y[0] - 126) < 30 && fabs(y[2] - 180) < 30 && fabs(y[4] - 235) < 30);

    /* the mosaic has each tile in its own rectangle: the cast frame is 640x480, 8 tiles of 160x240 */
    snprintf(p, sizeof p, "%s/%s", g_run, TG_CAST_SOCKET);
    int cring;
    const int cs = connect_to(p, &cring);
    struct stat cst;
    assert(fstat(cring, &cst) == 0);
    uint8_t *cmap = mmap(NULL, (size_t)cst.st_size, PROT_READ, MAP_SHARED, cring, 0);
    assert(cmap != MAP_FAILED);
    const uint32_t *ch = (const uint32_t *)cmap;
    for (int i = 0; i < 400 && ch[8] == 0; i++) usleep(10000);
    CHECK(ch[8] != 0);
    {
        const uint8_t *slot = cmap + 64 + (size_t)((ch[8] - 1) % ch[2]) * ch[6], *cy = slot + 64;
        double c[8];
        for (int i = 0; i < 8; i++) {
            int x, yy, w, hh;
            aud_rect(8, i, &x, &yy, &w, &hh);
            c[i] = mean(cy, 640, x + 20, yy + 40, w - 40, hh - 80);
        }
        printf("mosaic luma: %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f\n", c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7]);
        for (int i = 0; i < 8; i += 2) CHECK(i > 4 || fabs(c[i] - y[i]) < 3);
        for (int i = 0; i < 8; i++) CHECK(i == 0 || i == 2 || i == 4 || c[i] < 20);    /* nothing there: black */
        int x, yy, w, hh;
        aud_rect(8, 4, &x, &yy, &w, &hh);                               /* the selected tile has its frame */
        CHECK(cy[(yy + 1) * 640 + x + w / 2] == 235 || cy[(yy) * 640 + x + w / 2] == 235);
    }
    close(cs);
    munmap(cmap, (size_t)cst.st_size);
    close(cring);

    /* sel through the socket: the ring's new channel is visited next, not a round later, so a pick lands warm */
    {
        static const int RMHZ[8] = { 5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917 };
        int cur = 0;
        while (cur < 8 && RMHZ[cur] != atomic_load(&g_mhz)) cur++;
        CHECK(cur < 8);
        const int target = (cur + 4) % 8, want_mhz = RMHZ[target];
        const int n0 = atomic_load(&g_trace_n);
        char line[24];
        const int ln = snprintf(line, sizeof line, "sel %d\n", target);
        CHECK(send(s, line, (size_t)ln, 0) == ln);
        for (int i = 0; i < 300 && atomic_load(&h->selected) != (uint32_t)target; i++) usleep(10000);
        CHECK(atomic_load(&h->selected) == (uint32_t)target);
        for (int i = 0; i < 400 && atomic_load(&g_trace_n) < n0 + 2; i++) usleep(5000);
        const int n = atomic_load(&g_trace_n);
        CHECK(n >= n0 + 2 && n0 + 2 <= 1024);
        CHECK(atomic_load(&g_trace[n0]) == want_mhz || atomic_load(&g_trace[n0 + 1]) == want_mhz);
    }

    /* R3 goes away: its tile keeps its last picture and is marked stale; R1 stays live */
    static uint8_t kept[AUD_TILE_BYTES];
    {
        aud_slot_t k;
        CHECK(aud_ring_read((uint8_t *)map, 2, &k, kept) == 0 && k.state == AUD_LIVE);
    }
    unsigned cyc = atomic_load(&h->cycle);
    g_bright[5732 - 5000] = 0;
    CHECK(status_until("lnsnlnnn", rows, &tiles, cyc + 1) == 0);
    aud_slot_t m;
    CHECK(aud_ring_read((uint8_t *)map, 2, &m, px) == 0 && m.state == AUD_STALE);
    CHECK(memcmp(px, kept, sizeof px) == 0);                        /* the last good picture, untouched */
    CHECK(rows[2].age_ms > 0);

    /* R7 gets a picture, so a pick of it hands a tile to the picture child */
    g_bright[5880 - 5000] = 75;
    const unsigned cyc7 = atomic_load(&h->cycle);
    CHECK(status_until("lnsnlnln", rows, &tiles, cyc7 + 1) == 0);
    static uint8_t picked[AUD_TILE_BYTES];
    {
        aud_slot_t pm;
        CHECK(aud_ring_read((uint8_t *)map, 6, &pm, picked) == 0 && pm.state == AUD_LIVE);
    }

    /* pick: the line is appended and the child ends with 0, without waiting out the threads' polls, with the radio
     * left tuned to the picked channel and the tile saved for the picture child */
    const int closes0 = atomic_load(&g_closes), tuned0 = atomic_load(&g_tuned_closes);
    struct timespec pt0, pt1;
    clock_gettime(CLOCK_MONOTONIC, &pt0);
    CHECK(send(s, "pick 6\n", 7, 0) == 7);
    end_child(th);
    clock_gettime(CLOCK_MONOTONIC, &pt1);
    const double pick_ms = (double)(pt1.tv_sec - pt0.tv_sec) * 1000.0 + (double)(pt1.tv_nsec - pt0.tv_nsec) / 1e6;
    printf("pick to child exit: %.1f ms, tuned to %d MHz\n", pick_ms, atomic_load(&g_mhz));
    CHECK(pick_ms < 150.0);
    CHECK(g_rc == 0);
    CHECK(atomic_load(&g_mhz) == 5880);
    CHECK(atomic_load(&g_tuned_closes) == tuned0 + 1 && atomic_load(&g_closes) == closes0);
    {
        static uint8_t handfile[sizeof(aud_pick_t)], handed[AUD_TILE_BYTES];
        snprintf(p, sizeof p, "%s/%s", g_run, AUD_PICK_FILE);
        FILE *hf = fopen(p, "rb");
        CHECK(hf && fread(handfile, 1, sizeof handfile, hf) == sizeof handfile);
        if (hf) fclose(hf);
        CHECK(aud_pick_parse(handfile, sizeof handfile, 5880, handed) == 1 && !memcmp(handed, picked, AUD_TILE_BYTES));
    }
    char b[256];
    snprintf(p, sizeof p, "%s/analog.cmd", g_dir);
    get(p, b, sizeof b);
    CHECK(!strcmp(b, "set-mode analog band R ch 7 freq 5880\n"));
    snprintf(p, sizeof p, "%s/analog.conf", g_dir);
    get(p, b, sizeof b);
    CHECK(!strcmp(b, "mode=1\nband=R\nchannel=6\nfreq_mhz=5880\nlocked=1\n"));
    snprintf(p, sizeof p, "%s/%s", g_run, TG_AUDIENCE_STATUS);
    CHECK(access(p, F_OK) != 0);                                    /* no audience running */
    snprintf(p, sizeof p, "%s/%s", g_run, TG_CAST_SOCKET);
    CHECK(access(p, F_OK) != 0);
    snprintf(p, sizeof p, "%s/audience.sock", g_run);
    CHECK(access(p, F_OK) != 0);
    close(s);
    munmap(map, AUD_MAP_SIZE);
    close(ring);

    /* stop: appended too, and the radio is left tuned for the picture as after a pick */
    snprintf(p, sizeof p, "%s/analog.cmd", g_dir);
    unlink(p);
    const int closes1 = atomic_load(&g_closes), tuned1 = atomic_load(&g_tuned_closes);
    start_child(&th);
    snprintf(p, sizeof p, "%s/audience.sock", g_run);
    const int s2 = connect_to(p, &ring);
    CHECK(send(s2, "stop\n", 5, 0) == 5);
    end_child(th);
    snprintf(p, sizeof p, "%s/analog.cmd", g_dir);
    get(p, b, sizeof b);
    CHECK(g_rc == 0 && !strcmp(b, "audience stop\n"));
    CHECK(atomic_load(&g_tuned_closes) == tuned1 + 1 && atomic_load(&g_closes) == closes1);
    close(s2);
    close(ring);

    /* the signal to end: no command, 0, and the radio is put back as every other exit leaves it */
    unlink(p);
    const int closes2 = atomic_load(&g_closes), tuned2 = atomic_load(&g_tuned_closes);
    g_stop = 0;
    start_child(&th);
    usleep(300000);
    g_stop = 1;
    for (int i = 0; i < 500 && !g_done; i++) usleep(10000);
    CHECK(g_done);
    pthread_join(th, NULL);
    g_stop = 0;
    CHECK(g_rc == 0 && access(p, F_OK) != 0);
    CHECK(atomic_load(&g_closes) == closes2 + 1 && atomic_load(&g_tuned_closes) == tuned2);

    /* a radio that gives nothing: SCAN_DEAF after a round, no files left */
    g_stop = 0;
    g_mute = 1;
    const int closes3 = atomic_load(&g_closes), tuned3 = atomic_load(&g_tuned_closes);
    start_child(&th);
    end_child(th);
    CHECK(g_rc == SCAN_DEAF);
    CHECK(atomic_load(&g_closes) == closes3 + 1 && atomic_load(&g_tuned_closes) == tuned3);
    snprintf(p, sizeof p, "%s/%s", g_run, TG_AUDIENCE_STATUS);
    CHECK(access(p, F_OK) != 0);
    g_mute = 0;
    rm_rf(g_dir);
}

/* nobody there (the app was killed, or a restarted child finds none): the child ends itself, 0, radio left tuned for
 * the picture; a grid client or a Screen Cast viewer keeps it */
static void idle(void) {
    snprintf(g_dir, sizeof g_dir, "/tmp/tg-aud-XXXXXX");
    assert(mkdtemp(g_dir));
    snprintf(g_run, sizeof g_run, "%s/run", g_dir);
    assert(mkdir(g_run, 0755) == 0);
    char p[300];
    snprintf(p, sizeof p, "%s/analog.conf", g_dir);
    put(p, "mode=1\naudience_channels=Raceband\n");
    memset((void *)g_bright, 0, sizeof g_bright);
    g_bright[5658 - 5000] = 75;
    g_mute = g_stuck = 0;
    g_idle_ms = 1000;
    const int tuned0 = atomic_load(&g_tuned_closes);
    pthread_t th;

    start_child(&th);                                   /* no client at all */
    end_child(th);
    CHECK(g_rc == 0 && atomic_load(&g_tuned_closes) == tuned0 + 1);
    snprintf(p, sizeof p, "%s/analog.cmd", g_dir);
    CHECK(access(p, F_OK) != 0);                        /* the service takes a 0 exit as the way back to the picture */

    snprintf(p, sizeof p, "%s/audience.sock", g_run);
    start_child(&th);
    int ring;
    int s = connect_to(p, &ring);
    usleep(2500000);
    CHECK(!g_done);                                     /* a client, however quiet, is somebody */
    close(s);
    close(ring);
    end_child(th);                                      /* gone: a second's grace, then it ends */
    CHECK(g_rc == 0);

    start_child(&th);
    snprintf(p, sizeof p, "%s/%s", g_run, TG_CAST_SOCKET);
    int cring;
    s = connect_to(p, &cring);
    usleep(2500000);
    CHECK(!g_done);                                     /* a viewer of Screen Cast can pick */
    close(s);
    close(cring);
    end_child(th);
    CHECK(g_rc == 0);
    g_idle_ms = 60000;
    rm_rf(g_dir);
}

/* an empty channel is cut short after EARLY_MS of samples, a live one still decodes a whole field */
static void early(void) {
    snprintf(g_dir, sizeof g_dir, "/tmp/tg-aud-XXXXXX");
    assert(mkdtemp(g_dir));
    snprintf(g_run, sizeof g_run, "%s/run", g_dir);
    assert(mkdir(g_run, 0755) == 0);
    char p[300];
    snprintf(p, sizeof p, "%s/analog.conf", g_dir);
    put(p, "mode=1\naudience_channels=Raceband\n");
    memset((void *)g_bright, 0, sizeof g_bright);
    memset(g_last_fed, 0, sizeof g_last_fed);
    g_bright[5658 - 5000] = 75;
    g_mute = g_stuck = 0;
    g_chunk_frames = 0;
    pthread_t th;
    start_child(&th);
    for (int i = 0; i < 1000 && (!g_last_fed[5658 - 5000] || !g_last_fed[5695 - 5000]); i++) usleep(5000);
    CHECK(g_chunk_frames == CHUNK_FRAMES);              /* short stream requests: a stop waits out two of them */
    g_stop = 1;
    for (int i = 0; i < 500 && !g_done; i++) usleep(10000);
    CHECK(g_done);
    pthread_join(th, NULL);
    g_stop = 0;
    printf("early: live visit %ld samples, noise visit %ld samples (dwell %u)\n", g_last_fed[5658 - 5000], g_last_fed[5695 - 5000], RADIO_RATE / 1000 * TG_AUDIENCE_DWELL_MS);
    CHECK(g_last_fed[5658 - 5000] > RADIO_RATE / 1000 * 15);                  /* a clear field still takes its ~20 ms */
    CHECK(g_last_fed[5695 - 5000] >= RADIO_RATE / 1000 * EARLY_MS);           /* checked once after EARLY_MS ... */
    CHECK(g_last_fed[5695 - 5000] <= RADIO_RATE / 1000 * (EARLY_MS + 2));     /* ... and not much later */
    const uint32_t e = RADIO_RATE / 1000 * EARLY_MS;
    CHECK(!aud_no_signal(e - 1, e, 0, 0, 0));
    CHECK(aud_no_signal(e, e, 0, 6, 0));                  /* noise: no lock, 6 line syncs, 0 on time */
    CHECK(!aud_no_signal(e, e, 1, 60, 56));               /* a picture: locked, lines on time */
    CHECK(!aud_no_signal(e, e, 0, 20, 10));               /* unlocked but lines on time: keep looking */
    rm_rf(g_dir);
}

/* empty tiles are looked at less often than a tile with a picture: every 4th sweep once it has missed twice */
static void adapt(void) {
    snprintf(g_dir, sizeof g_dir, "/tmp/tg-aud-XXXXXX");
    assert(mkdtemp(g_dir));
    snprintf(g_run, sizeof g_run, "%s/run", g_dir);
    assert(mkdir(g_run, 0755) == 0);
    char p[300];
    snprintf(p, sizeof p, "%s/analog.conf", g_dir);
    put(p, "mode=1\naudience_channels=Raceband\n");
    memset((void *)g_bright, 0, sizeof g_bright);
    memset((void *)g_visit_count, 0, sizeof g_visit_count);
    g_bright[5658 - 5000] = 75;                         /* R1 only */
    g_mute = g_stuck = 0;
    pthread_t th;
    start_child(&th);
    snprintf(p, sizeof p, "%s/%s", g_run, TG_AUDIENCE_SOCKET);
    int ring = -1;
    const int s = connect_to(p, &ring);
    uint8_t *map = mmap(NULL, AUD_MAP_SIZE, PROT_READ, MAP_SHARED, ring, 0);
    assert(map != MAP_FAILED);
    const aud_hdr_t *h = (const aud_hdr_t *)map;
    usleep(600000);
    const unsigned cyc = atomic_load(&h->cycle);        /* sweeps with a visit count, even when R8 was skipped */
    g_stop = 1;
    for (int i = 0; i < 500 && !g_done; i++) usleep(10000);
    CHECK(g_done);
    pthread_join(th, NULL);
    g_stop = 0;
    close(s);
    munmap(map, AUD_MAP_SIZE);
    close(ring);
    const int live = g_visit_count[5658 - 5000];
    int empties = 0, least = 1 << 30;
    for (int i = 1; i < 8; i++) {
        const int c = g_visit_count[5658 - 5000 + i * 37];
        empties += c;
        if (c < least) least = c;
    }
    printf("adapt: live R1 %d visits, empties %d total, least %d, cycle %u\n", live, empties, least, cyc);
    CHECK(live >= 4);
    CHECK(live > 2 * least);
    CHECK(live < 4 * 8 + 20);                           /* but it does not spin */
    CHECK(cyc >= (unsigned)live / 2);                   /* every sweep that visited a tile bumps cycle, R8 skipped or not */
    rm_rf(g_dir);
}

/* what service.c watches: analog.status is touched while the hop loop goes round, and not once it hangs */
static int64_t mtime_ms(const char *path) {
    struct stat st;
    return stat(path, &st) == 0 ? (int64_t)st.st_mtim.tv_sec * 1000 + st.st_mtim.tv_nsec / 1000000 : -1;
}
static void watchdog(void) {
    snprintf(g_dir, sizeof g_dir, "/tmp/tg-aud-XXXXXX");
    assert(mkdtemp(g_dir));
    snprintf(g_run, sizeof g_run, "%s/run", g_dir);
    assert(mkdir(g_run, 0755) == 0);
    char p[300], st[300];
    snprintf(p, sizeof p, "%s/analog.conf", g_dir);
    put(p, "mode=1\n");
    snprintf(st, sizeof st, "%s/analog.status", g_dir);
    put(st, "state=audience\nlink=0\n");
    const struct timespec old[2] = { { 1000, 0 }, { 1000, 0 } };
    utimensat(AT_FDCWD, st, old, 0);                                /* as stale as the service would call it */
    g_bright[5658 - 5000] = 50;
    g_mute = g_stuck = 0;
    pthread_t th;
    start_child(&th);
    int64_t t = mtime_ms(st);
    for (int i = 0; i < 400 && t < 2000000; i++, usleep(10000)) t = mtime_ms(st);
    CHECK(t >= 2000000);                                            /* touched while hopping */
    char b[64];
    CHECK(get(st, b, sizeof b) > 0 && !strncmp(b, "state=audience", 14));   /* only touched: the service's text stays */

    g_stuck = 1;                                                    /* the hop loop hangs in a tune */
    usleep(1500000);                                                /* what is in flight is done: a touch is at most ALIVE_MS old */
    const int64_t frozen = mtime_ms(st);
    usleep(2500000);
    CHECK(mtime_ms(st) == frozen);                                  /* the service thread goes on, but tells nobody */
    g_stuck = 0;
    for (int i = 0; i < 400 && mtime_ms(st) == frozen; i++) usleep(10000);
    CHECK(mtime_ms(st) != frozen);                                  /* and starts again when the loop moves */
    g_stop = 1;
    for (int i = 0; i < 500 && !g_done; i++) usleep(10000);
    CHECK(g_done);
    pthread_join(th, NULL);
    g_stop = 0;
    rm_rf(g_dir);
}

/* The audience settings are the mod's config (TG_PATH_CONFIG/analog.conf), not the state file that holds the
 * remembered channel: a state file with old audience_* keys does not change the tile set, the settings file does. */
static void settings_files(void) {
    snprintf(g_dir, sizeof g_dir, "/tmp/tg-aud-XXXXXX");
    assert(mkdtemp(g_dir));
    snprintf(g_run, sizeof g_run, "%s/run", g_dir);
    assert(mkdir(g_run, 0755) == 0);
    char p[300], cdir[200], logp[300];
    snprintf(p, sizeof p, "%s/analog.conf", g_dir);
    put(p, "mode=1\nband=B\nchannel=4\naudience_channels=Boscam A\n");
    snprintf(cdir, sizeof cdir, "%s/config", g_dir);
    assert(mkdir(cdir, 0755) == 0);
    snprintf(g_settings, sizeof g_settings, "%s/analog.conf", cdir);
    put(g_settings, "audience_channels=Boscam B\naudience_dwell=Smooth\naudience_colour=0\n");
    snprintf(logp, sizeof logp, "%s/child.log", g_dir);

    g_mute = 0;
    memset((void *)g_bright, 0, sizeof g_bright);
    fflush(stderr);
    const int saved = dup(2);
    assert(saved >= 0);
    const int lf = open(logp, O_WRONLY | O_CREAT | O_TRUNC, 0600);
    assert(lf >= 0);
    assert(dup2(lf, 2) >= 0);
    close(lf);
    pthread_t th;
    start_child(&th);
    snprintf(p, sizeof p, "%s/audience.sock", g_run);
    int ring;
    const int s = connect_to(p, &ring);
    struct stat st;
    assert(fstat(ring, &st) == 0);
    uint8_t *map = mmap(NULL, (size_t)st.st_size, PROT_READ, MAP_SHARED, ring, 0);
    assert(map != MAP_FAILED);
    CHECK(aud_hdr(map)->magic == AUD_MAGIC && aud_hdr(map)->tiles == 8);
    CHECK(aud_slot(map, 0)->band == 'B' && aud_slot(map, 0)->mhz == 5733);
    CHECK(aud_slot(map, 7)->band == 'B' && aud_slot(map, 7)->mhz == 5866);
    CHECK(atomic_load(&aud_hdr(map)->selected) == 4);               /* B5, the remembered channel */
    CHECK(send(s, "stop\n", 5, 0) == 5);
    end_child(th);
    CHECK(g_rc == 0);
    munmap(map, (size_t)st.st_size);
    close(ring);
    close(s);
    fflush(stderr);
    dup2(saved, 2);
    close(saved);
    char b[2048];
    CHECK(get(logp, b, sizeof b) > 0 && strstr(b, "8 tiles, smooth, luma,") != NULL);
    g_settings[0] = 0;
    rm_rf(g_dir);
}

/* luma noise of the flat picture in a tile: the standard deviation over its middle */
static double tile_noise(const uint8_t *px) {
    double s = 0, s2 = 0;
    int n = 0;
    for (int y = 60; y < 200; y++)
        for (int x = 60; x < 260; x++) { const double v = px[y * AUD_W + x]; s += v; s2 += v * v; n++; }
    const double m = s / n;
    return sqrt(s2 / n - m * m);
}

/* the tile of a noisy channel: one field (what the tile was) against every clear field of a visit blended over
 * visits; and a new scene is shown as it is, not mixed with the old one */
static void clean(void) {
    memset((void *)g_bright, 0, sizeof g_bright);
    g_bright[5806 - 5000] = 60;
    g_mute = g_stuck = 0;
    g_salt = 1;
    atomic_store(&A.end, 0);              /* pick_tile left it set */
    H = (typeof(H)){ .last_gain = RADIO_GAIN_NONE, .colour = 1 };
    const aud_tile_t t = aud_tile_of(analog_band_index('R'), 4, 0);
    static const double AMP[] = { 0.08, 0.5, 0.8 };
    for (unsigned k = 0; k < sizeof AMP / sizeof *AMP; k++) {
        g_noise_amp = AMP[k];
        memset(&g_pic[0], 0, sizeof g_pic[0]);
        const visit_t one = visit(&t, &g_pic[0], 10, 1, TG_AUDIENCE_DWELL_MS, &g_stop);
        const double before = tile_noise(g_px);
        memset(&g_pic[0], 0, sizeof g_pic[0]);
        int fields = 0, resets = 0;
        for (int i = 0; i < 4; i++) {
            const visit_t v = visit(&t, &g_pic[0], 10, 1 << 20, TG_AUDIENCE_DWELL_MS, &g_stop);
            fields += v.good;
            resets += v.resets;
        }
        const double after = tile_noise(g_px);
        printf("clean: noise %.2f: luma sd one field %.2f (%d), 4 visits blended %.2f (%d fields, %d resets, tile of %d)\n",
               AMP[k], before, one.good, after, fields, resets, g_pic[0].bl.n);
        CHECK(one.good == 1);
        CHECK(fields >= 4 * 3);                         /* a 90 ms dwell holds 3 to 5 fields */
        if (AMP[k] <= 0.5) CHECK(resets == 1);          /* the same scene throughout (heavier noise moves the block means too) */
        if (AMP[k] >= 0.5) CHECK(after < 0.6 * before);
    }
    /* a new scene: the tile is the new picture, not a mix */
    g_noise_amp = 0.08;
    g_bright[5806 - 5000] = 95;
    const visit_t v = visit(&t, &g_pic[0], 10, 1 << 20, TG_AUDIENCE_DWELL_MS, &g_stop);
    CHECK(v.resets >= 1);
    uint8_t want[AUD_TILE_BYTES];
    memset(&g_pic[1], 0, sizeof g_pic[1]);
    visit(&t, &g_pic[1], 10, 1, TG_AUDIENCE_DWELL_MS, &g_stop);
    memcpy(want, g_px, sizeof want);
    memset(&g_pic[1], 0, sizeof g_pic[1]);
    visit(&t, &g_pic[0], 10, 1 << 20, TG_AUDIENCE_DWELL_MS, &g_stop);
    const double d = fabs(mean(g_px, AUD_W, 60, 60, 200, 140) - mean(want, AUD_W, 60, 60, 200, 140));
    printf("clean: after the change the tile is %.2f off the new picture\n", d);
    CHECK(d < 2.0);
    /* pure: a field of another scene starts over, the same scene averages */
    static aud_blend_t b;
    static uint8_t f1[AUD_TILE_BYTES], f2[AUD_TILE_BYTES], out[AUD_TILE_BYTES];
    memset(&b, 0, sizeof b);
    memset(f1, 100, sizeof f1);
    memset(f2, 104, sizeof f2);
    CHECK(aud_blend_field(&b, f1, out) == 1 && out[0] == 100);
    CHECK(aud_blend_field(&b, f2, out) == 0 && out[0] == 102 && b.n == 2);
    memset(f2, 140, sizeof f2);
    CHECK(aud_blend_field(&b, f2, out) == 1 && out[0] == 140 && b.n == 1);
    g_salt = 0;
    g_noise_amp = 0.08;
    memset((void *)g_bright, 0, sizeof g_bright);
}

/* ---- Live ---- */

/* The tests before Live ran on the fixed sets; they say so in the settings file */
static char g_fixed_dir[120];
static void fixed_settings(void) {
    snprintf(g_fixed_dir, sizeof g_fixed_dir, "/tmp/tg-aud-fixed-XXXXXX");
    assert(mkdtemp(g_fixed_dir));
    snprintf(g_settings, sizeof g_settings, "%s/analog.conf", g_fixed_dir);
    put(g_settings, "audience_channels=Detected\n");
}

/* A pretended air for the schedule: on[c] says channel c has a picture at time now */
typedef int (*air_fn)(int c, int64_t now);
#define VISIT_MS 169                            /* hop120: one tune per L1C step */
static unsigned g_visits[AUD_CANDS_MAX];
static int64_t sim(aud_sched_t *s, air_fn air, int64_t t0, int64_t t1, unsigned *scans) {
    int64_t now = t0;
    for (; now < t1; now += VISIT_MS) {
        int scan;
        const int c = aud_sched_next(s, &scan);
        g_visits[c]++;
        if (scans) *scans += (unsigned)scan;
        const int live = air(c, now);
        aud_sched_report(s, c, now, live ? 4 : 0, live ? -60 + c % 7 : -100);
    }
    return now;
}
static int idx_of(const aud_sched_t *s, int mhz) {
    for (int c = 0; c < s->n; c++) if (s->c[c].mhz == mhz) return c;
    return -1;
}
static int g_live_mhz[8], g_nlive;
static int64_t g_dark_at = -1, g_up_at = -1;   /* the first one goes dark at g_dark_at; the last comes up at g_up_at */
static const aud_sched_t *g_sim_s;
static int air_set(int c, int64_t now) {
    const int mhz = g_sim_s->c[c].mhz;
    for (int i = 0; i < g_nlive; i++) {
        if (abs(g_live_mhz[i] - mhz) > AUD_SAME_MHZ) continue;
        if (i == 0 && g_dark_at >= 0 && now >= g_dark_at) return 0;
        if (i == g_nlive - 1 && g_up_at >= 0 && now < g_up_at) return 0;
        return 1;
    }
    return 0;
}

static void live_sched(void) {
    static aud_tile_t c[AUD_CANDS_MAX];
    static aud_sched_t s;
    int rem;
    /* the sweep's channels: the remembered one, the hits, Raceband, the rest of the common bands; one per frequency */
    int n = aud_cands_build(SCAN, analog_band_index('E'), 0, c, &rem);
    CHECK(rem == 0 && c[0].band == 'E' && c[0].ch == 1);
    CHECK(c[1].mhz == 5658 && c[2].mhz == 5806 && c[3].mhz == 5880);   /* hits by strength: R1 -48, R5 -55, F8/R7 -60 */
    int seen = 0;
    for (int i = 0; i < n; i++) {
        for (int k = 0; k < i; k++) CHECK(abs(c[i].mhz - c[k].mhz) > AUD_SAME_MHZ);
        CHECK(c[i].mhz >= ANALOG_RADIO_MIN && c[i].mhz <= ANALOG_RADIO_MAX);
        seen += c[i].mhz == 5917;                                       /* R8 is in */
    }
    CHECK(seen == 1 && n >= 30 && n <= 40);
    printf("live: %d channels to sweep\n", n);

    /* refresh budget: 1, 2 and 4 live of the sweep, at the radio's ~5.9 visits a second */
    static const int LIVE[] = { 5658, 5732, 5806, 5880 };
    for (int k = 1; k <= 4; k *= 2) {
        n = aud_cands_build("", -1, 0, c, &rem);
        aud_sched_init(&s, c, n, rem, 4);
        g_sim_s = &s;
        g_nlive = k;
        memcpy(g_live_mhz, LIVE, sizeof LIVE);
        g_dark_at = g_up_at = -1;
        int64_t now = sim(&s, air_set, 0, 20000, NULL);            /* the first sweep and a settled while */
        CHECK(s.swept && s.shown == k);
        memset(g_visits, 0, sizeof g_visits);
        unsigned scans = 0;
        sim(&s, air_set, now, now + 60000, &scans);
        double min = 1e9, max = 0;
        for (int i = 0; i < k; i++) {
            const double hz = g_visits[idx_of(&s, LIVE[i])] / 60.0;
            if (hz < min) min = hz;
            if (hz > max) max = hz;
        }
        const double sweep_s = (double)(n - k) * 60.0 / (scans ? scans : 1);
        printf("live: %d live of %d channels: each tile %.2f-%.2f visits/s, %.2f sweep visits/s, a sweep of the rest %.1f s\n",
               k, n, min, max, scans / 60.0, sweep_s);
        const double share = s.shown < s.max ? (double)AUD_SCAN_OPEN / (AUD_SCAN_OPEN + 1) : (double)AUD_SCAN_FULL / (AUD_SCAN_FULL + 1);
        const double want = 1000.0 / VISIT_MS * share / k;
        CHECK(min > 0.9 * want && max < 1.1 * want);              /* blank channels take no visits of their own */
    }

    /* ranking: six live, four tiles: the remembered one first, then the strongest; the others wait as spares */
    n = aud_cands_build("", analog_band_index('R'), 6, c, &rem);   /* R7 5880 */
    aud_sched_init(&s, c, n, rem, 4);
    g_sim_s = &s;
    static const int SIX[] = { 5658, 5695, 5732, 5769, 5806, 5880 };
    g_nlive = 6;
    memcpy(g_live_mhz, SIX, sizeof SIX);
    g_dark_at = g_up_at = -1;
    int64_t now = sim(&s, air_set, 0, 15000, NULL);
    CHECK(s.shown == 4 && s.slot[0] == rem);
    for (int i = 0; i < s.n; i++)                                   /* nobody left out is stronger than a tile */
        if (aud_sched_tile(&s, i) < 0 && s.live_ms[i] >= 0)
            for (int t = 1; t < 4; t++) CHECK(s.score[i] <= s.score[s.slot[t]]);

    /* a tile that goes blank: a spare takes its place within ~3 s */
    const int first = s.slot[1];
    g_live_mhz[0] = s.c[first].mhz;                                /* that one goes dark */
    int k2 = 1;
    for (int i = 0; i < 6; i++) if (SIX[i] != s.c[first].mhz) g_live_mhz[k2++] = SIX[i];
    g_dark_at = now;
    int64_t gone = -1;
    for (int64_t t = now; t < now + 10000 && gone < 0; t = sim(&s, air_set, t, t + VISIT_MS, NULL))
        if (aud_sched_tile(&s, first) < 0) gone = t;
    printf("live: a blank tile was replaced after %.1f s, by %c%d\n", (gone - now) / 1000.0, s.c[s.slot[1]].band, s.c[s.slot[1]].ch);
    CHECK(gone >= now + AUD_BLANK_MS - 1000 && gone <= now + AUD_BLANK_MS + 1000);    /* 3 s from its last picture */
    CHECK(s.shown == 4 && s.live_ms[s.slot[1]] >= 0);

    /* fewer live than tiles: a blank one with no spare goes, the others close up */
    n = aud_cands_build("", -1, 0, c, &rem);
    aud_sched_init(&s, c, n, rem, 4);
    g_sim_s = &s;
    g_nlive = 2;
    g_live_mhz[0] = 5658; g_live_mhz[1] = 5806;
    g_dark_at = g_up_at = -1;
    now = sim(&s, air_set, 0, 15000, NULL);
    CHECK(s.shown == 2);
    g_dark_at = now;
    now = sim(&s, air_set, now, now + 5000, NULL);
    CHECK(s.shown == 1 && s.c[s.slot[0]].mhz == 5806);

    /* a pilot who powers up is on a tile within a sweep of the rest */
    g_nlive = 3;
    g_live_mhz[0] = 5806; g_live_mhz[1] = 5658; g_live_mhz[2] = 5945;  /* E8 comes up */
    g_dark_at = -1;
    g_up_at = now;
    int64_t up = -1;
    for (int64_t t = now; t < now + 60000 && up < 0; t = sim(&s, air_set, t, t + VISIT_MS, NULL))
        if (aud_sched_tile(&s, idx_of(&s, 5945)) >= 0) up = t;
    printf("live: a new pilot was on a tile after %.1f s\n", (up - now) / 1000.0);
    CHECK(up >= 0 && up - now <= (int64_t)n * VISIT_MS * (AUD_SCAN_OPEN + 1) + 1000);
}

/* SIMULATED (a schedule on a 169 ms visit grid, no radio): how fast the first sweep, a refresh and a new pilot are */
static void live_speed(void) {
    static aud_tile_t c[AUD_CANDS_MAX];
    static aud_sched_t s;
    int rem;
    int n = aud_cands_build("", -1, 0, c, &rem);
    /* the first sweep: nothing live, and one live with its tile refreshed between sweep visits */
    for (int k = 0; k <= 1; k++) {
        aud_sched_init(&s, c, n, rem, 4);
        g_sim_s = &s;
        g_nlive = k;
        g_live_mhz[0] = 5658;
        g_dark_at = g_up_at = -1;
        int64_t t = 0;
        while (!s.swept && t < 60000) t = sim(&s, air_set, t, t + VISIT_MS, NULL);
        printf("live: SIMULATED first sweep of %d channels, %d live: %.1f s\n", n, k, t / 1000.0);
        CHECK(s.swept && t <= (k ? 7500 : 5500));
    }
    /* settled with one live (1 sweep visit in 5): at least 4.5 visits a second; 1 in 7 gave 5.1 and a pilot found after
     * 6.2 s on average, 1 in 5 gives about 4.75 and 5.1 s (the first sweep and the warm visits behind it are over) */
    aud_sched_init(&s, c, n, rem, 4);
    g_nlive = 1;
    int64_t now = sim(&s, air_set, 0, 20000, NULL);
    memset(g_visits, 0, sizeof g_visits);
    sim(&s, air_set, now, now + 60000, NULL);
    const double hz = g_visits[idx_of(&s, 5658)] / 60.0;
    printf("live: SIMULATED 1 live: %.2f visits/s on its tile\n", hz);
    CHECK(hz >= 4.5 && hz <= 5.0);

    /* a new pilot on each of the likely channels (Raceband) and on a rare one: the time until it has a tile */
    double sum = 0, worst = 0;
    int cnt = 0;
    for (int i = 0; i < s.n; i++) {
        if (s.c[i].mhz == 5658) continue;
        for (int ph = 0; ph < 4; ph++) {
            aud_sched_init(&s, c, n, rem, 4);
            g_sim_s = &s;
            g_nlive = 2;
            g_live_mhz[0] = 5658; g_live_mhz[1] = s.c[i].mhz;
            g_dark_at = -1;
            g_up_at = 1000000;                              /* far: the second is dark through the settling */
            int64_t t = sim(&s, air_set, 0, 20000 + ph * 53, NULL);
            g_up_at = t;
            int64_t up = -1;
            for (int64_t u = t; u < t + 90000 && up < 0; u = sim(&s, air_set, u, u + VISIT_MS, NULL))
                if (aud_sched_tile(&s, i) >= 0) up = u - t;
            CHECK(up >= 0);
            if (i < s.prio) { sum += (double)up; cnt++; if (up > worst) worst = (double)up; }
        }
    }
    printf("live: SIMULATED a new pilot on a likely channel (%d of them): on a tile after mean %.1f s, worst %.1f s\n", s.prio, sum / cnt / 1000.0, worst / 1000.0);
    CHECK(sum / cnt <= 6000 && worst <= 11000);

    /* a lost pilot: sweeping speeds up for a few seconds, so the lost one or a successor is found again */
    aud_sched_init(&s, c, n, rem, 4);
    g_sim_s = &s;
    g_nlive = 2;
    g_live_mhz[0] = 5658; g_live_mhz[1] = 5806;
    g_dark_at = g_up_at = -1;
    now = sim(&s, air_set, 0, 20000, NULL);
    g_dark_at = now;                                        /* 5658 goes dark */
    unsigned scans = 0;
    for (int64_t u = now; u < now + 12000; u = sim(&s, air_set, u, u + VISIT_MS, NULL)) {
        if (s.warm >= AUD_WARM_VISITS - 1) scans = 0;      /* from the moment the tile is given up */
        if (s.warm > 0) { int sc; aud_sched_t copy = s; aud_sched_next(&copy, &sc); scans += (unsigned)sc; }
    }
    printf("live: SIMULATED after a lost pilot %u of %d warm visits sweep\n", scans, AUD_WARM_VISITS);
    CHECK(scans >= AUD_WARM_VISITS * 2 / 5);
}

/* SIMULATED L1C: the work after a tune (35 ms settle, 39 ms of start and stop, the dwell) is taken on a step grid
 * 169, 300, 431 ... ms from the tune (hop120: B3 hop 70, visit 169 at 60 ms dwell; B1 +90 ms: visit ~310) */
static int model_visit(uint32_t dwell, int *wait) {
    const int work = 35 + 39 + (int)dwell;
    int grid = 169;
    while (grid < work) grid = grid == 169 ? 300 : grid + 131;
    *wait = grid - work;
    return grid;
}

static void dwell_cap(void) {
    /* a dwell past the step is cut back, and does not come back above what fits */
    for (uint32_t start = 60; start <= 150; start += 30) {
        uint32_t cap = start, max = 150;
        int slow = 0, wait;
        for (int i = 0; i < 60; i++) {
            const int v = model_visit(cap, &wait);
            if (i >= 20 && v > AUD_SLOW_MS) slow++;
            cap = aud_dwell_cap(cap, max, v, wait);
        }
        printf("live: SIMULATED dwell cap from %u ms (max %u) settles at %u ms, %d slow visits after the first 20\n", start, max, cap, slow);
        CHECK(cap >= 80 && cap <= 95 && slow <= 1);
    }
    /* the configured 90 ms stays when it fits, a 120 ms Smooth dwell is brought under the step */
    uint32_t cap = 90;
    int wait;
    for (int i = 0; i < 40; i++) { const int v = model_visit(cap, &wait); cap = aud_dwell_cap(cap, 90, v, wait); }
    CHECK(cap >= 80 && cap <= 90);
    cap = 120;
    int v = model_visit(cap, &wait);
    CHECK(v == 300);
    for (int i = 0; i < 40; i++) { v = model_visit(cap, &wait); cap = aud_dwell_cap(cap, 120, v, wait); }
    CHECK(model_visit(cap, &wait) == 169 && cap >= 80);
    CHECK(aud_dwell_cap(AUD_DWELL_MIN, 90, 400, 0) == AUD_DWELL_MIN);
}

/* the child in Live against the pretended radio: two pictures among the channels become the only two tiles */
static void live_child(void) {
    snprintf(g_dir, sizeof g_dir, "/tmp/tg-aud-XXXXXX");
    assert(mkdtemp(g_dir));
    snprintf(g_run, sizeof g_run, "%s/run", g_dir);
    assert(mkdir(g_run, 0755) == 0);
    char p[300];
    snprintf(p, sizeof p, "%s/analog.conf", g_dir);
    put(p, "mode=1\nband=R\nchannel=4\n");             /* R5, nothing on it */
    g_settings[0] = 0;                                  /* no settings: Live, the default */
    memset((void *)g_bright, 0, sizeof g_bright);
    g_bright[5732 - 5000] = 75;                         /* R3 */
    g_bright[5905 - 5000] = 60;                         /* E6 */
    g_mute = g_stuck = 0;
    pthread_t th;
    start_child(&th);
    snprintf(p, sizeof p, "%s/%s", g_run, TG_AUDIENCE_SOCKET);
    int ring = -1;
    const int s = connect_to(p, &ring);
    uint8_t *map = mmap(NULL, AUD_MAP_SIZE, PROT_READ, MAP_SHARED, ring, 0);
    assert(map != MAP_FAILED);
    aud_row_t rows[AUD_TILES_MAX];
    int tiles = 0;
    int ok = 0;
    for (int i = 0; i < 1000 && !ok; i++) {             /* the sweep finds them one after the other */
        ok = status_until("ll", rows, &tiles, 1) == 0 && tiles == 2;
        if (!ok) usleep(10000);
    }
    CHECK(ok && aud_hdr(map)->tiles == 2);
    const int r3 = rows[0].mhz == 5732 ? 0 : 1;
    CHECK(rows[r3].band == 'R' && rows[r3].ch == 3 && rows[1 - r3].band == 'E' && rows[1 - r3].ch == 6);
    printf("live child: tiles %c%d %c%d\n", rows[0].band, rows[0].ch, rows[1].band, rows[1].ch);
    usleep(300000);
    CHECK(aud_hdr(map)->tiles == 2);                    /* no third: the rest of the sweep is empty */
    char line[32];
    snprintf(line, sizeof line, "pick %d\n", 1 - r3);
    CHECK(send(s, line, strlen(line), 0) == (ssize_t)strlen(line));
    end_child(th);
    CHECK(g_rc == 0);
    char cmd[512];
    snprintf(p, sizeof p, "%s/analog.cmd", g_dir);
    CHECK(get(p, cmd, sizeof cmd) > 0 && strstr(cmd, "set-mode analog band E ch 6 freq 5905") != NULL);
    close(s);
    munmap(map, AUD_MAP_SIZE);
    close(ring);
    memset((void *)g_bright, 0, sizeof g_bright);
    rm_rf(g_dir);
}

/* five pictures on air: four tiles by default, the Tiles setting's count when it says otherwise */
static unsigned live_count(const char *settings) {
    snprintf(g_dir, sizeof g_dir, "/tmp/tg-aud-XXXXXX");
    assert(mkdtemp(g_dir));
    snprintf(g_run, sizeof g_run, "%s/run", g_dir);
    assert(mkdir(g_run, 0755) == 0);
    char p[300];
    snprintf(p, sizeof p, "%s/analog.conf", g_dir);
    put(p, "mode=1\nband=R\nchannel=0\n");
    if (settings) {
        snprintf(g_settings, sizeof g_settings, "%s/settings.conf", g_dir);
        put(g_settings, settings);
    } else g_settings[0] = 0;
    memset((void *)g_bright, 0, sizeof g_bright);
    static const int ON[] = { 5658, 5732, 5806, 5880, 5905 };
    for (unsigned i = 0; i < 5; i++) g_bright[ON[i] - 5000] = 70;
    g_mute = g_stuck = 0;
    pthread_t th;
    start_child(&th);
    snprintf(p, sizeof p, "%s/%s", g_run, TG_AUDIENCE_SOCKET);
    int ring = -1;
    const int s = connect_to(p, &ring);
    uint8_t *map = mmap(NULL, AUD_MAP_SIZE, PROT_READ, MAP_SHARED, ring, 0);
    assert(map != MAP_FAILED);
    unsigned most = 0;
    for (int i = 0; i < 500; i++) {                     /* 5 s: the first sweep and more */
        const unsigned n = aud_hdr(map)->tiles;
        if (n > most) most = n;
        usleep(10000);
    }
    CHECK(send(s, "stop\n", 5, 0) == 5);
    end_child(th);
    close(s);
    munmap(map, AUD_MAP_SIZE);
    close(ring);
    memset((void *)g_bright, 0, sizeof g_bright);
    g_settings[0] = 0;
    rm_rf(g_dir);
    return most;
}
static void live_tiles(void) {
    const unsigned def = live_count(NULL), one = live_count("audience_tiles=1\n"), eight = live_count("audience_tiles=8\n");
    printf("live tiles: default %u, Tiles 1: %u, Tiles 8: %u (5 on air)\n", def, one, eight);
    CHECK(def == 4 && one == 1 && eight == 5);
    CHECK(atomic_load(&g_flags_seen) == RADIO_FLAGS_20);        /* the picture's 20 MHz: the radio needs no load for it */
    live_count("bandwidth=10 MHz\n");
    CHECK(atomic_load(&g_flags_seen) == RADIO_FLAGS);
}

/* The ring moves, and the pilot will pick: the radio stays near the selected channel, so a pick finds it tuned */
static double hold_share(void) {
    snprintf(g_dir, sizeof g_dir, "/tmp/tg-aud-XXXXXX");
    assert(mkdtemp(g_dir));
    snprintf(g_run, sizeof g_run, "%s/run", g_dir);
    assert(mkdir(g_run, 0755) == 0);
    char p[300];
    snprintf(p, sizeof p, "%s/analog.conf", g_dir);
    put(p, "mode=1\nband=R\nchannel=0\n");
    g_settings[0] = 0;
    memset((void *)g_bright, 0, sizeof g_bright);
    static const int ON[] = { 5658, 5732, 5806, 5880 };
    for (unsigned i = 0; i < 4; i++) g_bright[ON[i] - 5000] = 70;
    g_mute = g_stuck = 0;
    pthread_t th;
    start_child(&th);
    snprintf(p, sizeof p, "%s/%s", g_run, TG_AUDIENCE_SOCKET);
    int ring = -1;
    const int s = connect_to(p, &ring);
    uint8_t *map = mmap(NULL, AUD_MAP_SIZE, PROT_READ, MAP_SHARED, ring, 0);
    assert(map != MAP_FAILED);
    for (int i = 0; i < 1000 && aud_hdr(map)->tiles < 4; i++) usleep(10000);
    CHECK(aud_hdr(map)->tiles == 4);
    usleep(300000);
    aud_slot_t h;
    int sel = 3, mhz = 0;
    for (int k = 0; k < 3 && aud_ring_read(map, sel, &h, NULL) != 0; k++) usleep(1000);
    mhz = h.mhz;
    unsigned before[1000], total0 = 0, total1 = 0;
    for (int i = 0; i < 1000; i++) { before[i] = (unsigned)g_visit_count[i]; total0 += before[i]; }
    CHECK(send(s, "sel 3\n", 6, 0) == 6);
    usleep(1200000);
    for (int i = 0; i < 1000; i++) total1 += (unsigned)g_visit_count[i];
    const unsigned mine = (unsigned)g_visit_count[mhz - 5000] - before[mhz - 5000], all = total1 - total0;
    CHECK(send(s, "stop\n", 5, 0) == 5);
    end_child(th);
    close(s);
    munmap(map, AUD_MAP_SIZE);
    close(ring);
    memset((void *)g_bright, 0, sizeof g_bright);
    rm_rf(g_dir);
    CHECK(all >= 6);
    return all ? (double)mine / all : 0;
}
static void live_hold(void) {
    const double held = hold_share();
    printf("live hold: %.2f of the visits on the selected channel after a ring move\n", held);
    CHECK(held >= 0.6);
}

int main(void) {
    tile_set();
    scale();
    mosaic_layout();
    status_text();
    controls();
    ring();
    pick_tile();
    clean();
    live_sched();
    live_speed();
    dwell_cap();
    fixed_settings();
    end_to_end();
    idle();
    early();
    adapt();
    watchdog();
    settings_files();
    live_child();
    live_tiles();
    live_hold();
    rm_rf(g_fixed_dir);
    if (fails) { printf("%d checks failed\n", fails); return 1; }
    puts("ok");
    return 0;
}
