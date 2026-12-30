// SPDX-License-Identifier: AGPL-3.0-or-later
#include "settings.h"
#include "../gen/tg_analog_contract.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int on(const char *v, int dflt) {
    return v[0] == '1' ? 1 : v[0] == '0' ? 0 : dflt;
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
/* a number of mod.json's range; anything else keeps the default */
static int slider(const char *v, int min, int max, int dflt) {
    char *end;
    const long n = strtol(v, &end, 10);
    return end == v || *end || n < min || n > max ? dflt : (int)n;
}
static const char *const PICTURE_CALM[] = { "Off", "Colour", "Colour + edges", NULL };   /* picture.h's PICTURE_CALM_* */
static const char *const FILM[] = { "Off", "Soft", "Strong", "Skyzone", NULL };         /* fm_cvbs_demod.h's CVBS_FILM_* */
static const char *const HUD_SIDE[] = { "Off", "Left", "Right", "Center", NULL };
static const char *const HUD_VPOS[] = { "Bottom", "Middle", "Top", NULL };
static const char *const HUD_SIZE[] = { "Small", "Medium", "Large", "Extra large", NULL };

void settings_read(const char *path, analog_settings_t *s) {
    s->wide = TG_TUNE_WIDE_DEFAULT;
    s->combine = TG_ANTS_DEFAULT;
    s->shape = PIC_SHAPE_43;
    s->cross_colour = 1;
    s->click_filter = 2;
    s->temporal = 1;
    s->grain = 1;
    s->channel_filter = 1;
    s->weak_recovery = 1;
    s->steady_black = 1;
    s->weak_picture = 1;
    s->flywheel = 1;
    s->hold_lost = 1;
    s->cp_offload = TG_CAPS_CP;
    s->hud_side = 3;                    /* Center */
    s->hud_vpos = 2;                    /* Top */
    s->hud_size = 1;                    /* Medium */
    s->film = CVBS_FILM_OFF;
    s->brightness = s->hue = 0;
    s->contrast = s->saturation = 100;
    s->picture_calm = 0;
    FILE *f = fopen(path, "r");
    if (!f) return;
    char line[128];
    while (fgets(line, sizeof line, f)) {
        line[strcspn(line, "\r\n")] = 0;
        char *v = strchr(line, '=');
        if (!v) continue;
        *v++ = 0;
        if (!strcmp(line, "bandwidth"))
            s->wide = !strncmp(v, "20", 2) ? 1 : !strncmp(v, "10", 2) ? 0 : s->wide;
        if (!strcmp(line, "antennas"))
            s->combine = !strncmp(v, "All", 3) ? TG_ANTS_ALL : !strncmp(v, "Two", 3) ? 1 : !strncmp(v, "Best", 4) ? 0 : s->combine;
        if (!strcmp(line, "picture_shape")) s->shape = !strcmp(v, "16:9") ? PIC_SHAPE_169 : !strcmp(v, "Native 2x") ? PIC_SHAPE_2X : !strcmp(v, "Small") ? PIC_SHAPE_SMALL : !strcmp(v, "4:3") ? PIC_SHAPE_43 : s->shape;
        if (!strcmp(line, "click_filter")) s->click_filter = click_choice(v, 2);
        if (!strcmp(line, "channel_filter")) s->channel_filter = on(v, 1);
        if (!strcmp(line, "weak_recovery")) s->weak_recovery = on(v, 1);
        if (!strcmp(line, "steady_black")) s->steady_black = on(v, 1);
        if (!strcmp(line, "weak_picture")) s->weak_picture = on(v, 1);
        if (!strcmp(line, "sync_flywheel")) s->flywheel = on(v, 1);
        if (!strcmp(line, "hold_lost_lines")) s->hold_lost = on(v, 1);
        if (!strcmp(line, "temporal_filter")) s->temporal = on(v, 1);
        if (!strcmp(line, "grain_filter")) s->grain = on(v, 1);
        if (!strcmp(line, "cp_offload")) s->cp_offload = TG_CAPS_CP ? on(v, 1) : 0;
        if (!strcmp(line, "cross_colour")) s->cross_colour = on(v, 1);
        if (!strcmp(line, "hud_side")) s->hud_side = choice(v, HUD_SIDE, 3);
        if (!strcmp(line, "hud_vpos")) s->hud_vpos = choice(v, HUD_VPOS, 2);
        if (!strcmp(line, "hud_size")) s->hud_size = choice(v, HUD_SIZE, 1);
        if (!strcmp(line, "film")) s->film = choice(v, FILM, CVBS_FILM_OFF);
        if (!strcmp(line, "brightness")) s->brightness = slider(v, -50, 50, 0);
        if (!strcmp(line, "contrast")) s->contrast = slider(v, 50, 150, 100);
        if (!strcmp(line, "saturation")) s->saturation = slider(v, 0, 200, 100);
        if (!strcmp(line, "hue")) s->hue = slider(v, -30, 30, 0);
        if (!strcmp(line, "picture_calm")) s->picture_calm = choice(v, PICTURE_CALM, 0);
    }
    fclose(f);
}

void settings_apply(const analog_settings_t *s, int *despike, int *steady, int *calm, int *lowpass, int *follow, int *flywheel, int *hold, int *grain) {
    *despike = s->click_filter;
    *steady = s->steady_black;
    *flywheel = s->flywheel;
    __atomic_store_n(hold, s->hold_lost, __ATOMIC_RELAXED);
    __atomic_store_n(lowpass, s->channel_filter, __ATOMIC_RELAXED);
    __atomic_store_n(follow, s->weak_recovery, __ATOMIC_RELAXED);
    __atomic_store_n(calm, s->temporal, __ATOMIC_RELAXED);
    __atomic_store_n(grain, s->grain, __ATOMIC_RELAXED);
}

void settings_look(const analog_settings_t *s, int *picture, int *chroma_lp, int *film, cvbs_tune_t *tune) {
    __atomic_store_n(picture, s->picture_calm, __ATOMIC_RELAXED);
    *chroma_lp = s->picture_calm != 0;
    *film = s->film;
    *tune = (cvbs_tune_t){ .brightness = (int16_t)s->brightness, .contrast = (int16_t)s->contrast,
                           .saturation = (int16_t)s->saturation, .hue = (int16_t)s->hue };
}
