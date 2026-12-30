// SPDX-License-Identifier: AGPL-3.0-or-later
#include "../view/settings.c"
#include "../view/picture.c"
#include "../view/fm_cvbs_demod.c"
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static analog_settings_t from(const char *text) {
    char path[] = "/tmp/tg-settings-XXXXXX";
    const int fd = mkstemp(path);
    if (write(fd, text, strlen(text)) != (ssize_t)strlen(text)) abort();
    close(fd);
    analog_settings_t s;
    settings_read(path, &s);
    unlink(path);
    return s;
}

/* A field of one grey, then the same a little brighter: the temporal filter pulls the second towards the first */
static int second_field(int temporal) {
    static calm_t m;
    static field_t f;
    analog_settings_t s = from(temporal ? "temporal_filter=1\n" : "temporal_filter=0\n");
    int despike = 1, steady = 0, lowpass = 0, follow = 0, fly = 1, grain = 0;
    settings_apply(&s, &despike, &steady, &g_calm, &lowpass, &follow, &fly, &g_hold_lost, &grain);
    memset(&m, 0, sizeof m);
    memset(&f, 0, sizeof f);
    f.h = 240;
    memset(f.y, 100, sizeof f.y);
    memset(f.c, 128, sizeof f.c);
    field_calm(&m, &f, 0, f.h);
    memset(f.y, 104, sizeof f.y);
    field_calm(&m, &f, 0, f.h);
    return f.y[100][300];
}

/* One sample far outside its neighbours: the click filter replaces it */
static int click(int on) {
    static fm_cvbs_demod_t d;
    analog_settings_t s = from(on ? "click_filter=Single samples\n" : "click_filter=Off\n");
    int calm = 1, lowpass = 0, follow = 0, hold = 1, grain = 0;
    memset(&d, 0, sizeof d);
    settings_apply(&s, &d.despike, &d.steady_black, &calm, &lowpass, &follow, &d.flywheel, &hold, &grain);
    int16_t x[9] = { 0, 100, 0, -100, 20000, -100, 0, 100, 0 };
    despike_q13(&d, x, 8, NULL);
    return x[4];
}

/* The picture's look (settings_look) */
static struct { int calm, lp, film; cvbs_tune_t tune; } L;
static void look(const analog_settings_t *s) { settings_look(s, &L.calm, &L.lp, &L.film, &L.tune); }
/* What reading a file writes to stdout and stderr */
static long said(const char *text, analog_settings_t *s) {
    char path[] = "/tmp/tg-settings-out-XXXXXX";
    const int out = mkstemp(path), keep1 = dup(1), keep2 = dup(2);
    fflush(stdout);
    fflush(stderr);
    dup2(out, 1);
    dup2(out, 2);
    *s = from(text);
    fflush(stdout);
    fflush(stderr);
    dup2(keep1, 1);
    dup2(keep2, 2);
    close(keep1);
    close(keep2);
    const long n = lseek(out, 0, SEEK_END);
    close(out);
    unlink(path);
    return n;
}
static void looks(void) {
    analog_settings_t s, now;
    settings_read("/nonexistent/analog.conf", &s);
    look(&s);
    CHECK(L.film == CVBS_FILM_OFF && L.calm == PICTURE_CALM_OFF && !L.lp);
    CHECK(L.tune.brightness == 0 && L.tune.contrast == 100 && L.tune.saturation == 100 && L.tune.hue == 0);
    static const char *const film[] = { "Off", "Soft", "Strong", "Skyzone", "something else" };
    static const int want[] = { CVBS_FILM_OFF, CVBS_FILM_SOFT, CVBS_FILM_STRONG, CVBS_FILM_SKY, CVBS_FILM_OFF };
    for (int i = 0; i < 5; i++) {
        char t[32];
        snprintf(t, sizeof t, "film=%s\n", film[i]);
        s = from(t);
        look(&s);
        CHECK(L.film == want[i]);
    }
    s = from("picture_calm=Colour\n"); look(&s);
    CHECK(L.calm == PICTURE_CALM_COLOUR && L.lp == 1);
    s = from("picture_calm=Colour + edges\n"); look(&s);
    CHECK(L.calm == PICTURE_CALM_EDGES && L.lp == 1);
    s = from("picture_calm=something else\n"); look(&s);
    CHECK(L.calm == PICTURE_CALM_OFF && L.lp == 0);
    /* a file with keys that are gone reads as one without, quietly */
    CHECK(said("picture_tuning=Off\ncontrast=90\ngamma=95\naudience_channels=Live\naudience_tiles=8\naudience_dwell=Smooth\n"
               "audience_colour=0\nfilm=Soft\n", &s) == 0);
    now = from("contrast=90\nfilm=Soft\n");
    CHECK(!memcmp(&s, &now, sizeof s) && s.film == CVBS_FILM_SOFT);
    /* the sliders: their range's ends count, anything outside or not a number is the default */
    s = from("brightness=-50\ncontrast=150\nsaturation=0\nhue=30\n"); look(&s);
    CHECK(L.tune.brightness == -50 && L.tune.contrast == 150 && L.tune.saturation == 0 && L.tune.hue == 30);
    s = from("brightness=51\ncontrast=49\nsaturation=\nhue=5x\n"); look(&s);
    CHECK(L.tune.brightness == 0 && L.tune.contrast == 100 && L.tune.saturation == 100 && L.tune.hue == 0);
}

int main(void) {
    looks();
    analog_settings_t s;
    settings_read("/nonexistent/analog.conf", &s);
    CHECK(s.wide == TG_TUNE_WIDE_DEFAULT && s.combine == TG_ANTS_DEFAULT && s.click_filter == CVBS_CLICK_IMPULSES && s.temporal == 1 && s.shape == PIC_SHAPE_43);
    CHECK(s.channel_filter == 1 && s.steady_black == 1 && s.flywheel == 1 && s.hold_lost == 1 && s.weak_picture == 1);
    CHECK(s.weak_recovery == 1);
    CHECK(s.grain == 1);
    CHECK(s.hud_side == 3 && s.hud_vpos == 2 && s.hud_size == 1);
    CHECK(s.cp_offload == TG_CAPS_CP);
    CHECK(s.cross_colour == 1);
    s = from("cross_colour=0\n");
    CHECK(s.cross_colour == 0 && s.weak_recovery == 1);
    s = from("cp_offload=0\n");
    CHECK(s.cp_offload == 0);
    s = from("record_fields=1\nbandwidth=20 MHz\nclick_filter=Off\ntemporal_filter=0\n");
    CHECK(s.wide == 1 && s.click_filter == 0 && s.temporal == 0 && s.combine == TG_ANTS_DEFAULT);
    CHECK(s.shape == PIC_SHAPE_43);
    s = from("picture_shape=16:9\n");
    CHECK(s.shape == PIC_SHAPE_169);
    s = from("picture_shape=Native 2x\n");
    CHECK(s.shape == PIC_SHAPE_2X);
    s = from("picture_shape=Small\n");
    CHECK(s.shape == PIC_SHAPE_SMALL);
    s = from("picture_shape=4:3\n");
    CHECK(s.shape == PIC_SHAPE_43);
    s = from("picture_shape=2:1\n");
    CHECK(s.shape == PIC_SHAPE_43);
    s = from("bandwidth=20 MHz\nantennas=Two combined\n");
    CHECK(s.wide == 1 && s.combine == 1);
    s = from("antennas=All four\n");
    CHECK(s.combine == TG_ANTS_ALL);
    s = from("antennas=Best one\n");
    CHECK(s.combine == 0);
    s = from("bandwidth=10 MHz\nclick_filter=Single samples\n");
    CHECK(s.wide == 0 && s.click_filter == 1 && s.temporal == 1);
    s = from("bandwidth=\nantennas=x\nclick_filter=x\n");
    CHECK(s.wide == TG_TUNE_WIDE_DEFAULT && s.combine == TG_ANTS_DEFAULT && s.click_filter == CVBS_CLICK_IMPULSES);

    /* the old 0/1 are not among click_filter's choices: the default, as Settings shows it */
    s = from("click_filter=0\n");
    CHECK(s.click_filter == CVBS_CLICK_IMPULSES);
    s = from("click_filter=1\n");
    CHECK(s.click_filter == CVBS_CLICK_IMPULSES);

    /* click_filter's third choice and the switches (on unless set off) */
    CHECK(s.channel_filter == 1 && s.steady_black == 1);
    s = from("channel_filter=0\nsteady_black=0\nsync_flywheel=0\nhold_lost_lines=0\nweak_picture=0\n");
    CHECK(s.channel_filter == 0 && s.steady_black == 0 && s.flywheel == 0 && s.hold_lost == 0 && s.weak_picture == 0);
    s = from("grain_filter=0\n");
    CHECK(s.grain == 0 && s.temporal == 1);
    s = from("click_filter=Phase impulses\nchannel_filter=1\nsteady_black=1\n");
    CHECK(s.click_filter == CVBS_CLICK_IMPULSES && s.channel_filter == 1 && s.steady_black == 1);
    s = from("click_filter=Off\n");
    CHECK(s.click_filter == CVBS_CLICK_OFF);
    s = from("click_filter=Single samples\n");
    CHECK(s.click_filter == CVBS_CLICK_SPIKES);
    {
        int despike = 0, steady = 0, calm = 1, lowpass = 0, follow = 0, fly = 0, hold = 0, grain = 0;
        s = from("click_filter=Phase impulses\nchannel_filter=1\nsteady_black=1\n");
        settings_apply(&s, &despike, &steady, &calm, &lowpass, &follow, &fly, &hold, &grain);
        CHECK(despike == CVBS_CLICK_IMPULSES && steady == 1 && lowpass == 1 && fly == 1 && hold == 1 && grain == 1);
        s = from("sync_flywheel=0\nhold_lost_lines=0\n");
        settings_apply(&s, &despike, &steady, &calm, &lowpass, &follow, &fly, &hold, &grain);
        CHECK(fly == 0 && hold == 0 && follow == 1);
        s = from("weak_recovery=0\n");
        settings_apply(&s, &despike, &steady, &calm, &lowpass, &follow, &fly, &hold, &grain);
        CHECK(follow == 0 && grain == 1);
        s = from("grain_filter=0\n");
        settings_apply(&s, &despike, &steady, &calm, &lowpass, &follow, &fly, &hold, &grain);
        CHECK(grain == 0 && calm == 1);
    }

    const int mixed = second_field(1), plain = second_field(0);
    CHECK(mixed < 104 && mixed >= 100);
    CHECK(plain == 104);

    CHECK(click(1) != 20000);
    CHECK(click(0) == 20000);

    s = from("hud_side=Center\nhud_vpos=Middle\n");
    CHECK(s.hud_side == 3 && s.hud_vpos == 1);
    s = from("hud_side=Left\nhud_vpos=Top\n");
    CHECK(s.hud_side == 1 && s.hud_vpos == 2);

    if (fails) return 1;
    puts("settings: ok");
    return 0;
}
