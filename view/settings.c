// SPDX-License-Identifier: AGPL-3.0-or-later
#include "settings.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int on(const char *v, int dflt) {
    return v[0] == '1' ? 1 : v[0] == '0' ? 0 : dflt;
}

static int setting_int(const char *v, int dflt, int lo, int hi) {
    char *end;
    long n = strtol(v, &end, 10);
    if (end == v || *end) return dflt;
    if (n < lo) return lo;
    if (n > hi) return hi;
    return (int)n;
}

/* click_filter's 0 and 1 from before it got a third choice: the default, as Settings shows them (tgc_cfg_get) */
static int click_choice(const char *v, int dflt) {
    if (!strncmp(v, "Off", 3)) return 0;
    if (!strncmp(v, "Single", 6)) return 1;
    if (!strncmp(v, "Phase", 5)) return 2;
    return dflt;
}
/* an enum's label (mod.json's options, in G3H_* order) as its index; anything else keeps the default */
static int choice(const char *v, const char *const *labels, int dflt) {
    for (int i = 0; labels[i]; i++) if (!strcmp(v, labels[i])) return i;
    return dflt;
}
static const char *const OFF_ON[] = { "Off", "On", NULL };
static const char *const PICTURE_CALM[] = { "Off", "Colour", "Colour + edges", NULL };   /* picture.h's PICTURE_CALM_* */
static const char *const FILM[] = { "Off", "Soft", "Strong", NULL };                     /* fm_cvbs_demod.h's CVBS_FILM_* */
static const char *const HUD_SIDE[] = { "Off", "Left", "Right", "Center", NULL };
static const char *const HUD_VPOS[] = { "Bottom", "Middle", "Top", NULL };
static const char *const HUD_SIZE[] = { "Small", "Medium", "Large", "Extra large", NULL };

void settings_read(const char *path, analog_settings_t *s) {
    s->wide = 1;
    s->combine = 2;
    s->shape = PIC_SHAPE_43;
    s->tuning = 0;
    s->saturation = 100;
    s->contrast = 100;
    s->brightness = 0;
    s->gamma = 100;
    s->film = FILM_OFF;
    s->click_filter = 2;
    s->temporal = 1;
    s->picture_calm = 0;
    s->channel_filter = 1;
    s->steady_black = 1;
    s->weak_picture = 1;
    s->flywheel = 1;
    s->hold_lost = 1;
    s->cp_offload = 1;
    s->hud_side = 3;                    /* Center */
    s->hud_vpos = 2;                    /* Top */
    s->hud_size = 1;                    /* Medium */
    FILE *f = fopen(path, "r");
    if (!f) return;
    char line[128];
    while (fgets(line, sizeof line, f)) {
        line[strcspn(line, "\r\n")] = 0;
        char *v = strchr(line, '=');
        if (!v) continue;
        *v++ = 0;
        if (!strcmp(line, "bandwidth")) s->wide = !strncmp(v, "20", 2) ? 1 : !strncmp(v, "10", 2) ? 0 : s->wide;
        if (!strcmp(line, "antennas"))
            s->combine = !strncmp(v, "All", 3) ? 2 : !strncmp(v, "Two", 3) ? 1 : !strncmp(v, "Best", 4) ? 0 : s->combine;
        if (!strcmp(line, "picture_shape")) s->shape = !strcmp(v, "16:9") ? PIC_SHAPE_169 : !strcmp(v, "Native 2x") ? PIC_SHAPE_2X : !strcmp(v, "4:3") ? PIC_SHAPE_43 : s->shape;
        if (!strcmp(line, "picture_tuning")) s->tuning = choice(v, OFF_ON, 0);
        if (!strcmp(line, "saturation")) s->saturation = setting_int(v, 100, 0, 200);
        if (!strcmp(line, "contrast")) s->contrast = setting_int(v, 100, 0, 200);
        if (!strcmp(line, "brightness")) s->brightness = setting_int(v, 0, -100, 100);
        if (!strcmp(line, "gamma")) s->gamma = setting_int(v, 100, 50, 200);
        if (!strcmp(line, "film")) s->film = choice(v, FILM, 0);
        if (!strcmp(line, "click_filter")) s->click_filter = click_choice(v, 2);
        if (!strcmp(line, "channel_filter")) s->channel_filter = on(v, 1);
        if (!strcmp(line, "steady_black")) s->steady_black = on(v, 1);
        if (!strcmp(line, "weak_picture")) s->weak_picture = on(v, 1);
        if (!strcmp(line, "sync_flywheel")) s->flywheel = on(v, 1);
        if (!strcmp(line, "hold_lost_lines")) s->hold_lost = on(v, 1);
        if (!strcmp(line, "temporal_filter")) s->temporal = on(v, 1);
        if (!strcmp(line, "picture_calm")) s->picture_calm = choice(v, PICTURE_CALM, 0);
        if (!strcmp(line, "cp_offload")) s->cp_offload = on(v, 1);
        if (!strcmp(line, "hud_side")) s->hud_side = choice(v, HUD_SIDE, 3);
        if (!strcmp(line, "hud_vpos")) s->hud_vpos = choice(v, HUD_VPOS, 2);
        if (!strcmp(line, "hud_size")) s->hud_size = choice(v, HUD_SIZE, 1);
    }
    fclose(f);
    if (!s->tuning) {
        s->saturation = 100;
        s->contrast = 100;
        s->brightness = 0;
        s->gamma = 100;
        s->film = FILM_OFF;
        s->picture_calm = 0;
    }
}

void settings_apply(const analog_settings_t *s, int *despike, int *steady, int *calm, int *lowpass, int *flywheel, int *hold,
                    int *picture, int *chroma_lp) {
    *despike = s->click_filter;
    *steady = s->steady_black;
    *flywheel = s->flywheel;
    __atomic_store_n(hold, s->hold_lost, __ATOMIC_RELAXED);
    __atomic_store_n(lowpass, s->channel_filter, __ATOMIC_RELAXED);
    __atomic_store_n(calm, s->temporal, __ATOMIC_RELAXED);
    __atomic_store_n(picture, s->picture_calm, __ATOMIC_RELAXED);
    *chroma_lp = s->picture_calm != 0;
}
