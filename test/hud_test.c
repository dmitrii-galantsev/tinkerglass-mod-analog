// SPDX-License-Identifier: AGPL-3.0-or-later
/* The reception HUD (view/hud.c): its settings, what it makes of the viewer's numbers, and the overlay frame file it
 * publishes: the sprite's rectangle, nothing for a frame without changes, a new file when it moves, none when off. */
#include "../view/settings.c"
#include "../view/hud.c"
#include <stdlib.h>
#include <sys/stat.h>
#include <time.h>

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static analog_settings_t from(const char *text) {
    char path[] = "/tmp/tg-hud-XXXXXX";
    const int fd = mkstemp(path);
    if (write(fd, text, strlen(text)) != (ssize_t)strlen(text)) abort();
    close(fd);
    analog_settings_t s;
    settings_read(path, &s);
    unlink(path);
    return s;
}

static ino_t inode(const char *p) {
    struct stat st;
    return stat(p, &st) == 0 ? st.st_ino : 0;
}

/* the antennas as the radio numbers them: by the Goggles 3's order, with left and right swapped where the goggles have them so */
#define ANTS(m) (TG_ANTS_HUD_SWAP ? ((m) & 5u) << 1 | ((m) & 10u) >> 1 : (unsigned)(m))
#define POWER(r0, r1, a2, a3) { [0 ^ TG_ANTS_HUD_SWAP] = r0, [1 ^ TG_ANTS_HUD_SWAP] = r1, [2 ^ TG_ANTS_HUD_SWAP] = a2, [3 ^ TG_ANTS_HUD_SWAP] = a3 }

/* until the HUD's thread, last in line for a core, has taken it: 2 s at most */
static int tone_comes(uint32_t w) {
    for (int i = 0; i < 400 && hud_tone() != w; i++) usleep(5000);
    return hud_tone() == w;
}

static g3h_cache_t cache;
static void still(hud_in_t *in) { *in = (hud_in_t){ .ants = ANTS(4), .channel = "R6" }; }

static char g_log[] = "/tmp/tg-batt-XXXXXX";
static void log_is(const char *text, char nul) {
    if (strstr(g_log, "XXXXXX")) close(mkstemp(g_log));
    FILE *f = fopen(g_log, "w");
    if (!f) abort();
    for (const char *c = text; *c; c++) fputc(nul && *c == nul ? 0 : *c, f);
    fclose(f);
}

/* the rows of the screen with something drawn, the shadow's faint edge aside */
static void ink(int *top, int *bottom) {
    *top = 9999; *bottom = -1;
    for (int y = 0; y < cache.main_h; y++)
        for (int x = 0; x < cache.main_w; x++)
            if (cache.main_px[y * cache.main_w + x] >> 24 > 8) { if (*top == 9999) *top = cache.main_y + y; *bottom = cache.main_y + y; }
}

int main(void) {
    /* settings: Center, Top, and Medium without a file; labels as Settings writes them */
    analog_settings_t d = from("");
    CHECK(d.hud_side == G3H_SIDE_CENTER && d.hud_vpos == G3H_VPOS_TOP && d.hud_size == G3H_SIZE_MEDIUM);
    analog_settings_t set = from("hud_side=Left\nhud_vpos=Middle\nhud_size=Extra large\n");
    CHECK(set.hud_side == G3H_SIDE_LEFT && set.hud_vpos == G3H_VPOS_MIDDLE && set.hud_size == G3H_SIZE_XLARGE);
    CHECK(from("hud_side=Off\n").hud_side == G3H_SIDE_OFF);
    CHECK(from("hud_side=Right\n").hud_side == G3H_SIDE_RIGHT);
    CHECK(from("hud_vpos=Bottom\n").hud_vpos == G3H_VPOS_BOTTOM);
    CHECK(from("hud_vpos=Sideways\n").hud_vpos == G3H_VPOS_TOP);        /* not an option: the default */
    CHECK(from("hud_size=Huge\n").hud_size == G3H_SIZE_MEDIUM);         /* not an option: the default */

    /* the goggles' battery: the last whole report; a look without one keeps the value for a while */
    {
        hud_battery_t b = HUD_BATTERY_NONE;
        log_is("I DUSS7F : 1,10,real_soc:84,bat_on_charge:0,temperature:250\nI DUSS7F : 1,10,real_soc:92,bat_on_charge:1,temperature:255\n", 0);
        hud_battery_look(&b, g_log); CHECK(b.pct == 92 && b.charging == 1);
        log_is("xx real_soc:97,bat_on_charge:1,a\nx real_soc:9", 0);
        hud_battery_look(&b, g_log); CHECK(b.pct == 97 && b.charging == 1);
        log_is("x real_soc:96,bat_on_charge:1,a\nx real_soc:95,bat", 0);
        hud_battery_look(&b, g_log); CHECK(b.pct == 96 && b.charging == 1);
        log_is("a line\n@@\nx real_soc:50,bat_on_charge:0,a\n", '@');    /* NULs before it */
        hud_battery_look(&b, g_log); CHECK(b.pct == 50 && b.charging == 0);
        log_is("xx real_soc:49,a\nother bat_on_charge:1\n", 0);
        hud_battery_look(&b, g_log); CHECK(b.pct == 49 && b.charging == 0);
        log_is("a new log\n", 0);
        for (int k = 1; k <= HUD_BATTERY_MISSED; k++) { hud_battery_look(&b, g_log); CHECK(b.pct == (k < HUD_BATTERY_MISSED ? 49 : -1)); }
        log_is("x real_soc:48,bat_on_charge:0,a\n", 0);
        hud_battery_look(&b, g_log); CHECK(b.pct == 48);
        /* no report any more, the last one still in the log: the value goes too, and does not come back by itself */
        for (int k = 1; k <= 3 * HUD_BATTERY_MISSED; k++) { hud_battery_look(&b, g_log); CHECK(b.pct == (k < HUD_BATTERY_MISSED ? 48 : -1)); }
        /* the same value in a new report counts; another 200 KB of the log do not hide it */
        FILE *f = fopen(g_log, "a");
        if (!f) abort();
        fputs("x real_soc:48,bat_on_charge:0,a\n", f);
        for (int k = 0; k < 2000; k++) fprintf(f, "%0100d\n", k);
        fclose(f);
        hud_battery_look(&b, g_log); CHECK(b.pct == 48);
        unlink(g_log);
        hud_battery_look(&b, g_log); CHECK(b.pct == 48);
    }

    /* the best one: it is lit beside its neighbour */
    const unsigned A2 = 1u << G3H_A2, A3 = 1u << G3H_A3, R0 = 1u << G3H_R0, R1 = 1u << G3H_R1;
    hud_shown_t shown = { 0 };
    g3h_params_t p;
    hud_in_t in = { .ants = ANTS(4), .bars_beside = 1, .video = 1, .sync = 95, .signal_db = -40, .channel = "B3" };
    hud_params(&in, &d, &shown, &p);
    CHECK(p.used == A2 && p.shown == (A2 | A3) && p.bars[G3H_A2] == 4 && p.bars[G3H_A3] == 0);
    CHECK(!strcmp(p.channel, "B3") && p.cvbs_ok == 1 && p.quality == 3 && p.is_4_3 == 1 && p.sig_db == -40);
    in.ants = ANTS(1); hud_params(&in, &d, &shown, &p);
    CHECK(p.used == R0 && p.shown == (R0 | R1));
    /* two combined: the pair that is, mixed too */
    in.ants = ANTS(1 | 8); hud_params(&in, &d, &shown, &p);
    CHECK(p.used == (R0 | A3) && p.shown == p.used);
    /* four: each one's own level, the strongest at the signal's */
    in = (hud_in_t){ .ants = 15, .four = 1, .power = POWER(0, 1, 100, 10), .bars_beside = 1, .video = 1, .sync = 95, .signal_db = -50, .channel = "R6" };
    hud_params(&in, &d, &shown, &p);
    CHECK(p.used == (A2 | A3 | R0 | R1) && p.shown == p.used);
    CHECK(p.bars[G3H_A2] == 4 && p.bars[G3H_A3] == 3 && p.bars[G3H_R1] == 2 && p.bars[G3H_R0] == 0);

    /* a receiver on its antenna in the headband: its row says so, in its place and with its bars; not with fewer than four */
    CHECK(p.headband == 0 && !strcmp(g3h_ant_name(&p, G3H_A2), "A2"));
    in.headband = 2; hud_params(&in, &d, &shown, &p);
    CHECK(p.headband == A3 && !strcmp(g3h_ant_name(&p, G3H_A2), "A2") && !strcmp(g3h_ant_name(&p, G3H_A3), "H3"));
    CHECK(!strcmp(g3h_ant_name(&p, G3H_R0), "R0") && !strcmp(g3h_ant_name(&p, G3H_R1), "R1") && p.bars[G3H_A3] == 3);
    in.four = 0; hud_params(&in, &d, &shown, &p); CHECK(p.headband == 0);
    in.four = 1; in.headband = 0;

    /* near the end of range: amber before the lines fail, once it has been down to one bar for 2 s; as long to go */
    in.signal_db = -74; hud_params(&in, &d, &shown, &p); CHECK(p.quality == 3);
    in.signal_db = -81;
    for (int k = 1; k <= 10; k++) { hud_params(&in, &d, &shown, &p); CHECK(p.quality == (k < 10 ? 3 : 2) && p.bars[G3H_A2] == 1); }
    in.signal_db = -60;
    for (int k = 1; k <= 10; k++) { hud_params(&in, &d, &shown, &p); CHECK(p.quality == (k < 10 ? 2 : 3)); }
    /* a signal that was gone starts anew */
    in.signal_db = -81; for (int k = 0; k < 10; k++) hud_params(&in, &d, &shown, &p);
    CHECK(p.quality == 2);
    in.video = 0; hud_params(&in, &d, &shown, &p);
    in.video = 1; in.signal_db = -60; hud_params(&in, &d, &shown, &p); CHECK(p.quality == 3);
    /* a fading signal that crosses one bar with every look does not flicker */
    for (int k = 0; k < 100; k++) { in.signal_db = k & 1 ? -82 : -66; hud_params(&in, &d, &shown, &p); CHECK(p.quality == 3); }

    /* a wobble is no redraw */
    shown = (hud_shown_t){ 0 };
    in.signal_db = -40; hud_params(&in, &d, &shown, &p);
    in.signal_db = -41; hud_params(&in, &d, &shown, &p); CHECK(p.sig_db == -40);
    in.signal_db = -42; hud_params(&in, &d, &shown, &p); CHECK(p.sig_db == -42);
    /* the colour from the lines on time; without a picture no level and no bars */
    in.sync = 85; hud_params(&in, &d, &shown, &p); CHECK(p.quality == 3);
    /* around a step it stays what it was */
    for (int k = 0; k < 10; k++) { in.sync = k & 1 ? 83 : 78; hud_params(&in, &d, &shown, &p); CHECK(p.quality == 2); }
    in.sync = 62; hud_params(&in, &d, &shown, &p); CHECK(p.quality == 2);
    in.sync = 54; hud_params(&in, &d, &shown, &p); CHECK(p.quality == 1);
    in.sync = 62; hud_params(&in, &d, &shown, &p); CHECK(p.quality == 2);
    in.sync = 10; hud_params(&in, &d, &shown, &p);               /* bad, but a picture: red, with its level */
    CHECK(p.cvbs_ok == 1 && p.quality == 1 && p.sig_db == -42 && p.bars[G3H_A2] == 4);
    in.video = 0; hud_params(&in, &d, &shown, &p);
    CHECK(p.cvbs_ok == 0 && p.sig_db == 0 && p.bars[G3H_A2] == 0);
    CHECK(g3h_accent_rgb(4, 0, 1) == 0xff5252u && g3h_accent_rgb(1, 1, 1) == 0xff5252u && g3h_accent_rgb(2, 1, 1) == 0xffbe3bu
          && g3h_accent_rgb(3, 1, 1) == 0x34f5a4u && g3h_accent_rgb(3, 1, 0) == 0x38e0ffu);

    /* the lines on time: of the last five looks (3000 lines each), from counters that wrap, one after the other */
    {
        hud_lines_t w = { 0 };
        uint32_t all = 0u - 20000u, kept = 0u - 8000u;
        for (int k = 0; k < 5; k++) { all += 3000; kept += 2940; hud_lines(&w, (uint64_t)kept << 32 | all); }
        for (int k = 0; k < 5; k++) { all += 3000; kept += 2940; CHECK(hud_lines(&w, (uint64_t)kept << 32 | all) == 98); }
        /* the picture goes: a fifth of the second with each look */
        all += 3000; kept += 150; CHECK(hud_lines(&w, (uint64_t)kept << 32 | all) == 79);
        all += 3000; kept += 150; CHECK(hud_lines(&w, (uint64_t)kept << 32 | all) == 60);
        for (int k = 0; k < 3; k++) { all += 3000; kept += 150; hud_lines(&w, (uint64_t)kept << 32 | all); }
        all += 3000; kept += 150; CHECK(hud_lines(&w, (uint64_t)kept << 32 | all) == 5);
        /* and comes back; then the stream stands still: nothing at the second look, not after a second */
        for (int k = 0; k < 5; k++) { all += 3000; kept += 2940; hud_lines(&w, (uint64_t)kept << 32 | all); }
        CHECK(hud_lines(&w, (uint64_t)kept << 32 | all) == 98 && hud_lines(&w, (uint64_t)kept << 32 | all) == 0);
        all += 3000; kept += 2940; CHECK(hud_lines(&w, (uint64_t)kept << 32 | all) == 98);
        /* before the first field, and the first look after it */
        hud_lines_t first = { 0 };
        CHECK(hud_lines(&first, 0) == 0 && hud_lines(&first, (uint64_t)255 << 32 | 262) == 97);
    }

    /* every size, side (Left / Right / Center), and vertical position (Bottom / Middle / Top): on screen, inside the buffers */
    for (int beside = 0; beside < 2; beside++) for (int four = 0; four < 2; four++)
        for (int size = 0; size < G3H_SIZE_COUNT; size++) for (int side = G3H_SIDE_LEFT; side <= G3H_SIDE_CENTER; side++)
            for (int vpos = G3H_VPOS_BOTTOM; vpos <= G3H_VPOS_TOP; vpos++) {
                in = (hud_in_t){ .ants = four ? 15 : ANTS(4), .four = four, .power = { 1, 1, 1, 1 }, .bars_beside = beside,
                                 .video = 1, .sync = 95, .signal_db = -40, .channel = "R8", .batt_pct = 87, .batt_charging = vpos == G3H_VPOS_TOP };
                d.hud_side = side; d.hud_vpos = vpos; d.hud_size = size;
                hud_params(&in, &d, &shown, &p);
                g3h_update_cache(&cache, &p);
                const int x0 = cache.main_x, y0 = cache.main_y, x1 = x0 + cache.main_w, y1 = y0 + cache.main_h;
                CHECK(cache.main_w * cache.main_h <= G3H_MAIN_CAP && x0 >= 0 && y0 >= 0 && x1 <= 1920 && y1 <= 1080);
                if (side != G3H_SIDE_CENTER && beside) CHECK(side == G3H_SIDE_LEFT ? x1 <= 240 : x0 >= 1680);
                if (side == G3H_SIDE_CENTER) CHECK(vpos == G3H_VPOS_BOTTOM ? y1 == 1062 : y0 == 18);
                else if (vpos == G3H_VPOS_TOP) CHECK(y0 < 100);
                else if (vpos == G3H_VPOS_MIDDLE) CHECK(beside && side == G3H_SIDE_RIGHT ? y0 == 455 : y0 == (1080 - cache.main_h) / 2);
                else CHECK(y1 == 1044);
                /* in the right bar clear of DJI's recording time, y 410 to 450 ... */
                const int bar = beside && side == G3H_SIDE_RIGHT;
                int top, bottom;
                ink(&top, &bottom);
                if (bar) CHECK(bottom < 410 || top > 450);
                in.video = 0; hud_params(&in, &d, &shown, &p); g3h_update_cache(&cache, &p);
                /* ... and of "No video signal", y 678 to 842 */
                ink(&top, &bottom);
                if (bar) CHECK((bottom < 410 || top > 450) && (bottom < 678 || top > 842));
                CHECK(cache.main_w * cache.main_h <= G3H_MAIN_CAP && cache.main_y >= 0 && cache.main_y + cache.main_h <= 1080);
            }
    d = from("");

    /* the gain a peak is reckoned at: the frame's, also on the first frame after the radio changed it itself (the
     * viewer's g_gain still has the old one then); a recording's and a stream's without one, the viewer's */
    CHECK(hud_peak_gain(0, 40, 40) == 40);
    CHECK(hud_peak_gain(0, 52, 40) == 52);                       /* the transition: the frame's new gain wins */
    CHECK(hud_peak_gain(1, 52, 40) == 40);                       /* a recording */
    CHECK(hud_peak_gain(0, RADIO_GAIN_NONE, 40) == 40);          /* no gain reached the samples yet */

    /* the frame file */
    char dir[] = "/tmp/tg-hud-out-XXXXXX";
    if (!mkdtemp(dir)) abort();
    hud_out_t out = { .map = NULL };
    snprintf(out.path, sizeof out.path, "%s/overlay", dir);
    in = (hud_in_t){ .ants = 15, .four = 1, .power = { 1, 1, 1, 1 }, .bars_beside = 1, .video = 1, .sync = 95, .signal_db = -40, .channel = "B3", .batt_pct = 95, .batt_charging = 0 };
    hud_params(&in, &d, &shown, &p);
    g3h_update_cache(&cache, &p);
    CHECK(hud_publish(&out, &cache) == 1);
    tg_popup_hdr *h = out.map;
    CHECK(h && h->magic == TG_POPUP_MAGIC && h->h == 56 && h->x == (1920 - h->w) / 2 && h->y == 18);
    CHECK(h->seq == 2 && h->dx0 == 0 && h->dy0 == 0 && h->dx1 == h->w && h->dy1 == h->h);
    const ino_t first = inode(out.path);
    CHECK(first != 0);
    unsigned opaque = 0;
    for (int i = 0; i < h->w * h->h; i++) opaque += tg_popup_pixels(h)[i] >> 24 != 0;
    CHECK(opaque > 1000);                                        /* something is drawn */

    g3h_update_cache(&cache, &p);
    CHECK(hud_publish(&out, &cache) == 0 && h->seq == 2);       /* the same: nothing published */

    in.channel = "B4"; hud_params(&in, &d, &shown, &p);
    g3h_update_cache(&cache, &p);
    CHECK(hud_publish(&out, &cache) == 1 && h->seq == 4);
    CHECK(h->dx1 > h->dx0 && (h->dx1 - h->dx0) * (h->dy1 - h->dy0) < h->w * h->h);   /* only the channel's part */
    CHECK(inode(out.path) == first);

    /* another antenna: the same place and size */
    in.headband = 1; hud_params(&in, &d, &shown, &p);
    g3h_update_cache(&cache, &p);
    CHECK(hud_publish(&out, &cache) == 1 && inode(out.path) == first);

    /* every level and the battery's value go into the same file, also from a narrower text to a wider one */
    for (int db = -35; db >= -99; db--) {
        in.signal_db = db; in.batt_pct = 135 + db > 100 ? 100 : 135 + db;
        hud_params(&in, &d, &shown, &p); g3h_update_cache(&cache, &p); hud_publish(&out, &cache);
        CHECK(inode(out.path) == first);
    }
    /* the battery is drawn: its value alone changes the card, at its right end */
    in.batt_pct = 20; hud_params(&in, &d, &shown, &p); g3h_update_cache(&cache, &p); hud_publish(&out, &cache);
    in.batt_pct = 80; hud_params(&in, &d, &shown, &p); g3h_update_cache(&cache, &p);
    CHECK(hud_publish(&out, &cache) == 1 && out.map->dx0 > out.map->w * 3 / 4);

    d.hud_size = G3H_SIZE_LARGE; hud_params(&in, &d, &shown, &p);
    g3h_update_cache(&cache, &p);
    CHECK(hud_publish(&out, &cache) == 1);
    CHECK(out.map->h == 63 && out.map->x == (1920 - out.map->w) / 2);
    CHECK(inode(out.path) != first);                             /* a new file renamed into place */
    char tmp[300];
    snprintf(tmp, sizeof tmp, "%s.new", out.path);
    CHECK(access(tmp, F_OK) != 0);

    d.hud_side = G3H_SIDE_OFF; hud_params(&in, &d, &shown, &p);
    g3h_update_cache(&cache, &p);
    CHECK(hud_publish(&out, &cache) == 1 && !out.map && access(out.path, F_OK) != 0);
    CHECK(hud_publish(&out, &cache) == 0);
    int stale = open(out.path, O_RDWR | O_CREAT | O_TRUNC, 0644);
    if (stale >= 0) close(stale);
    CHECK(stale >= 0 && hud_publish(&out, &cache) == 1 && access(out.path, F_OK) != 0);

    rmdir(dir);

    /* a stop does not wait for the HUD's next look, 200 ms away */
    char run_dir[] = "/tmp/tg-hud-run-XXXXXX";
    if (!mkdtemp(run_dir)) abort();
    char disp_dir[300], analog_dir[300];
    snprintf(disp_dir, sizeof disp_dir, "%s/display", run_dir);
    snprintf(analog_dir, sizeof analog_dir, "%s/analog", run_dir);
    if (mkdir(disp_dir, 0755) < 0 || mkdir(analog_dir, 0755) < 0 || setenv("TG_RUN_ROOT", run_dir, 1) < 0) abort();
    struct timespec a, b;
    R.lock = open("/dev/null", O_RDWR); R.sample = still; R.config = ""; R.quit = eventfd(0, 0);
    if (R.lock < 0 || R.quit < 0 || pthread_create(&R.th, NULL, run, NULL) != 0) {
        printf("FAIL %s:%d: setup failed\n", __FILE__, __LINE__);
        hud_stop();
        rmdir(disp_dir);
        rmdir(run_dir);
        return 1;
    }
    R.on = 1;
    usleep(50000);
    /* the adjuster's settings come through while the thread waits for its next look; what is not one changes nothing */
    {
        const int out = dgram_open();
        const uint32_t w = tone_pack((tone_set_t){ 2, -3, 4 }), other = 0x01020304u;
        CHECK(hud_tone() == 0);
        int sent = 0;
        for (int i = 0; i < 400 && !(sent = dgram_send(out, TONE_SOCKET, &w, sizeof w)); i++) usleep(5000);     /* it may not listen yet */
        CHECK(sent && tone_comes(w));
        /* a good one is not lost among others that come with it */
        const uint32_t w2 = tone_pack((tone_set_t){ -1, 0, 0 });
        const uint32_t longer[3] = { tone_pack((tone_set_t){ 9, 9, 9 }), 0, 0 };     /* begins as a good one: cut to its length it would be one */
        CHECK(dgram_send(out, TONE_SOCKET, &w2, sizeof w2));
        CHECK(dgram_send(out, TONE_SOCKET, &other, sizeof other) && dgram_send(out, TONE_SOCKET, "x", 1) && dgram_send(out, TONE_SOCKET, longer, sizeof longer));
        CHECK(tone_comes(w2));
        usleep(50000);
        CHECK(hud_tone() == w2);
        close(out);
    }
    clock_gettime(CLOCK_MONOTONIC, &a); hud_stop(); clock_gettime(CLOCK_MONOTONIC, &b);
    CHECK((b.tv_sec - a.tv_sec) * 1000 + (b.tv_nsec - a.tv_nsec) / 1000000 < 100);
    rmdir(disp_dir);
    CHECK(rmdir(analog_dir) == 0);               /* the socket went with the thread */
    rmdir(run_dir);

    if (fails) return 1;
    printf("hud: ok\n");
    return 0;
}
