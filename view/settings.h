// SPDX-License-Identifier: AGPL-3.0-or-later
/* The picture's settings from mod.json's config: the file the console and `tg config analog` write
 * (key=value, only the keys someone set). The viewer reads it at start and again every second. */
#ifndef ANALOG_SETTINGS_H
#define ANALOG_SETTINGS_H

#define SETTINGS_FILE "analog.conf"     /* in TG_PATH_CONFIG, as for every mod's config */

#include "fm_cvbs_demod.h"

enum { PIC_SHAPE_43 = 0, PIC_SHAPE_169 = 1, PIC_SHAPE_2X = 2, PIC_SHAPE_SMALL = 3 };

typedef struct {
    int wide;           /* bandwidth: 20 MHz instead of 10 */
    int shape;          /* picture_shape: PIC_SHAPE_43 (1440x1080), PIC_SHAPE_169 (1920x1080), PIC_SHAPE_2X (1280x960), PIC_SHAPE_SMALL (1024x768) */
    int combine;        /* antennas: 0 the best one, 1 the best two combined, 2 all four combined */
    int click_filter;   /* fm_cvbs_demod's CVBS_CLICK_*: off, single samples (despike), phase impulses */
    int channel_filter; /* four antennas: a low-pass on the combined I/Q before its phase (iqlp.h) */
    int weak_recovery;  /* four antennas at 20 MHz: follow the carrier at a weak signal (follow.h) */
    int steady_black;   /* each line takes the smoothed blanking level (fm_cvbs_demod's steady_black) */
    int weak_picture;   /* the decoder's bandwidth follows the noise (fm_cvbs_demod's weak_field; no_weak when off) */
    int temporal;       /* mix still parts of the picture with the frame before (field_calm) */
    int grain;          /* grain out of the level parts of a noisy picture (field_grain) */
    int flywheel;       /* line and field flywheel (fm_cvbs_demod's flywheel) */
    int hold_lost;      /* lines with nothing of the picture left show the frame before's (field_calm) */
    int cross_colour;   /* NTSC: soften and halve the colour where a line's luma differs from the line before's (cross_colour()) */
    int cp_offload;     /* four antennas: run MRC on Sparrow2 CP core (IQP_F_CP_OFFLOAD) */
    /* the reception HUD (hud.c), g3_analog_hud.h's G3H_* values */
    int hud_side, hud_vpos, hud_size;
    /* the picture's look (settings_look) */
    int film;           /* CVBS_FILM_* */
    int brightness, contrast, saturation, hue;  /* cvbs_tune_t's units */
    int picture_calm;   /* PICTURE_CALM_* */
} analog_settings_t;

/* Defaults for what the file does not say, or when there is no file */
void settings_read(const char *path, analog_settings_t *s);
void settings_apply(const analog_settings_t *s, int *despike, int *steady, int *calm, int *lowpass, int *follow, int *flywheel, int *hold, int *grain);
void settings_look(const analog_settings_t *s, int *picture, int *chroma_lp, int *film, cvbs_tune_t *tune);
#endif
