// SPDX-License-Identifier: AGPL-3.0-or-later
#include "../view/settings.c"
#include "../view/picture.c"
#include "../view/fm_cvbs_demod.c"
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

static int fails;
static int picture, chroma_lp, film;     /* picture_calm and film, as settings_apply sets them */
static cvbs_tune_t tune;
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
    int despike = 1, steady = 0, lowpass = 0, follow = 0, fly = 1;
    settings_apply(&s, &despike, &steady, &g_calm, &lowpass, &follow, &fly, &g_hold_lost, &picture, &chroma_lp, &film, &tune);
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
    int calm = 1, lowpass = 0, follow = 0, hold = 1;
    memset(&d, 0, sizeof d);
    settings_apply(&s, &d.despike, &d.steady_black, &calm, &lowpass, &follow, &d.flywheel, &hold, &picture, &d.chroma_lp, &d.film, &d.tune);
    int16_t x[9] = { 0, 100, 0, -100, 20000, -100, 0, 100, 0 };
    despike_q13(&d, x, 8, NULL);
    return x[4];
}

/* What reading and applying a file writes to stdout and stderr */
static long said(const char *text, analog_settings_t *s) {
    char path[] = "/tmp/tg-settings-out-XXXXXX";
    const int out = mkstemp(path), keep1 = dup(1), keep2 = dup(2);
    fflush(stdout);
    fflush(stderr);
    dup2(out, 1);
    dup2(out, 2);
    *s = from(text);
    int despike, steady, calm, lowpass, follow, fly, hold;
    settings_apply(s, &despike, &steady, &calm, &lowpass, &follow, &fly, &hold, &picture, &chroma_lp, &film, &tune);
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

int main(void) {
    analog_settings_t s;
    settings_read("/nonexistent/analog.conf", &s);
    CHECK(s.film == FILM_OFF);
    CHECK(s.wide == TG_TUNE_WIDE_DEFAULT && s.combine == TG_ANTS_DEFAULT && s.click_filter == CVBS_CLICK_IMPULSES && s.temporal == 1 && s.shape == PIC_SHAPE_43);
    CHECK(s.channel_filter == 1 && s.steady_black == 1 && s.flywheel == 1 && s.hold_lost == 1 && s.weak_picture == 1);
    CHECK(s.weak_recovery == 0);        /* not tried on the goggles yet */
    CHECK(s.hud_side == 3 && s.hud_vpos == 2 && s.hud_size == 1);
    CHECK(s.cp_offload == TG_CAPS_CP);
    CHECK(s.picture_calm == 0);
    s = from("film=Soft\n");
    CHECK(s.film == FILM_SOFT);
    s = from("film=Strong\n");
    CHECK(s.film == FILM_STRONG);
    s = from("film=Off\n");
    CHECK(s.film == FILM_OFF);
    s = from("film=something else\n");
    CHECK(s.film == FILM_OFF);
    s = from("picture_calm=Colour\n");
    CHECK(s.picture_calm == PICTURE_CALM_COLOUR);
    s = from("picture_calm=Colour + edges\n");
    CHECK(s.picture_calm == PICTURE_CALM_EDGES);
    {
        int despike, steady, calm, lowpass, follow, fly, hold;
        settings_apply(&s, &despike, &steady, &calm, &lowpass, &follow, &fly, &hold, &picture, &chroma_lp, &film, &tune);
        CHECK(picture == PICTURE_CALM_EDGES && chroma_lp == 1);
        s = from("picture_calm=something else\n");
        CHECK(s.picture_calm == 0);
        settings_apply(&s, &despike, &steady, &calm, &lowpass, &follow, &fly, &hold, &picture, &chroma_lp, &film, &tune);
        CHECK(picture == PICTURE_CALM_OFF && chroma_lp == 0);
    }

    /* picture_tuning and gamma are gone: a file that still has them reads as one without, quietly, and film, the sliders
     * and picture_calm apply by their own values */
    {
        analog_settings_t old, now;
        const long n = said("picture_tuning=On\ncontrast=90\ngamma=95\nfilm=Soft\n"
                            "picture_calm=Colour + edges\n", &old);
        CHECK(n == 0);
        CHECK(old.film == FILM_SOFT && old.picture_calm == PICTURE_CALM_EDGES);
        CHECK(film == CVBS_FILM_SOFT && picture == PICTURE_CALM_EDGES && chroma_lp == 1);
        now = from("contrast=90\nfilm=Soft\npicture_calm=Colour + edges\n");
        CHECK(!memcmp(&old, &now, sizeof old));
        /* picture_tuning=Off no longer switches them off */
        CHECK(said("picture_tuning=Off\nsaturation=55\ngamma=175\nfilm=Strong\npicture_calm=Colour\n", &old) == 0);
        CHECK(old.film == FILM_STRONG && old.picture_calm == PICTURE_CALM_COLOUR);
        CHECK(film == CVBS_FILM_STRONG && picture == PICTURE_CALM_COLOUR && chroma_lp == 1);
    }

    /* the sliders: their range's ends count, anything outside or not a number is the default */
    s = from("film=Skyzone\nbrightness=-50\ncontrast=150\nsaturation=0\nhue=30\n");
    CHECK(s.brightness == -50 && s.contrast == 150 && s.saturation == 0 && s.hue == 30);
    s = from("brightness=51\ncontrast=49\nsaturation=\nhue=5x\n");
    CHECK(s.brightness == 0 && s.contrast == 100 && s.saturation == 100 && s.hue == 0);
    {
        int despike, steady, calm, lowpass, follow, fly, hold;
        s = from("brightness=5\ncontrast=85\nsaturation=110\nhue=-10\n");
        settings_apply(&s, &despike, &steady, &calm, &lowpass, &follow, &fly, &hold, &picture, &chroma_lp, &film, &tune);
        CHECK(tune.brightness == 5 && tune.contrast == 85 && tune.saturation == 110 && tune.hue == -10);
    }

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
    s = from("click_filter=Phase impulses\nchannel_filter=1\nsteady_black=1\n");
    CHECK(s.click_filter == CVBS_CLICK_IMPULSES && s.channel_filter == 1 && s.steady_black == 1);
    s = from("click_filter=Off\n");
    CHECK(s.click_filter == CVBS_CLICK_OFF);
    s = from("click_filter=Single samples\n");
    CHECK(s.click_filter == CVBS_CLICK_SPIKES);
    {
        int despike = 0, steady = 0, calm = 1, lowpass = 0, follow = 0, fly = 0, hold = 0;
        s = from("click_filter=Phase impulses\nchannel_filter=1\nsteady_black=1\n");
        settings_apply(&s, &despike, &steady, &calm, &lowpass, &follow, &fly, &hold, &picture, &chroma_lp, &film, &tune);
        CHECK(despike == CVBS_CLICK_IMPULSES && steady == 1 && lowpass == 1 && fly == 1 && hold == 1);
        s = from("sync_flywheel=0\nhold_lost_lines=0\n");
        settings_apply(&s, &despike, &steady, &calm, &lowpass, &follow, &fly, &hold, &picture, &chroma_lp, &film, &tune);
        CHECK(fly == 0 && hold == 0 && follow == 0);
        s = from("weak_recovery=1\n");
        settings_apply(&s, &despike, &steady, &calm, &lowpass, &follow, &fly, &hold, &picture, &chroma_lp, &film, &tune);
        CHECK(follow == 1);
    }

    /* film: each re-read reaches the decoder, as view.c applies it every second */
    {
        static fm_cvbs_demod_t d;
        int calm = 1, lowpass = 0, follow = 0, hold = 1;
        fm_cvbs_init(&d, 15360000, 1);
        CHECK(d.film == CVBS_FILM_OFF);
        s = from("film=Strong\n");
        settings_apply(&s, &d.despike, &d.steady_black, &calm, &lowpass, &follow, &d.flywheel, &hold, &picture, &d.chroma_lp, &d.film, &d.tune);
        CHECK(d.film == CVBS_FILM_STRONG);
        s = from("film=Soft\n");
        settings_apply(&s, &d.despike, &d.steady_black, &calm, &lowpass, &follow, &d.flywheel, &hold, &picture, &d.chroma_lp, &d.film, &d.tune);
        CHECK(d.film == CVBS_FILM_SOFT);
        s = from("film=Skyzone\n");
        settings_apply(&s, &d.despike, &d.steady_black, &calm, &lowpass, &follow, &d.flywheel, &hold, &picture, &d.chroma_lp, &d.film, &d.tune);
        CHECK(d.film == CVBS_FILM_SKY && picture == PICTURE_CALM_OFF);
        s = from("hud_side=Left\n");
        settings_apply(&s, &d.despike, &d.steady_black, &calm, &lowpass, &follow, &d.flywheel, &hold, &picture, &d.chroma_lp, &d.film, &d.tune);
        CHECK(d.film == CVBS_FILM_OFF);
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
