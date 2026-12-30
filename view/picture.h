// SPDX-License-Identifier: AGPL-3.0-or-later
/* picture.c: a decoded field to the NV12 picture the video plane shows. The display has no
 * plane scaler (/proc/display/feature), so this is the scaler. */
#ifndef ANALOG_PICTURE_H
#define ANALOG_PICTURE_H
#include <stdint.h>
#include "../tone.h"

#define FIELD_W  640
#define FIELD_H  288            /* PAL; NTSC has 240 lines */
#define PIC_W    1440           /* 4:3 on the 1920x1080 panel */
#define PIC_WIDE 1920           /* 16:9, from a camera that squeezes it into the same signal */
#define PIC_2X_W 1280           /* Native 2x: exact 2x width (640 -> 1280), 4:3 */
#define PIC_H    1080
#define PIC_2X_H 960            /* Native 2x: exact 2x NTSC height (480 -> 960), centred */
#define PIC_SMALL_W 1024        /* Small: 4:3 at 71 % of the full size, centred; whole groups of 16 in the colours too */
#define PIC_SMALL_H 768

/* One field as the decoder drew it, before scaling. */
typedef struct {
    int h;                      /* lines */
    int lower;                  /* its lines lie between (below) those of the other field */
    uint64_t t_us;              /* when its last samples arrived */
    uint8_t noise[FIELD_H];     /* per line, the decoder's line_noise */
    uint8_t tip[FIELD_H];       /* per line, the decoder's tip_noise: the picture's noise in luma codes, x4; field_calm smooths it for field_grain */
    uint8_t click[FIELD_H][FIELD_W / 8];    /* per line, the decoder's click marks, a bit a pixel */
    uint8_t y[FIELD_H][FIELD_W];
    uint8_t c[2][FIELD_H][FIELD_W / 2];     /* Cb, Cr */
    uint8_t colour[FIELD_H], core[FIELD_H]; /* per line, the decoder's line_colour and line_core */
} field_t;

/* Which field is it? The decoder measures where in a line the vertical sync began: at the start
 * of one or in its middle. One noisy measurement must not make the picture jump by a line, so
 * the pattern over the last fields decides (alternating, or always the same from cameras that
 * send no interlace). */
typedef struct { int alternating, constant; unsigned n; } parity_t;
int parity_next(parity_t *p, float vsync_line_fraction);

/* The picture's size for this run, e.g. PIC_W x PIC_H, PIC_WIDE x PIC_H, PIC_2X_W x PIC_2X_H or PIC_SMALL_W x PIC_SMALL_H; before anything else here */
void picture_init(int width, int height);
/* Lines [line0, line1) of the decoder's picture (f->h is set) */
void field_lines_from_argb(field_t *f, const uint32_t *argb, int line0, int line1);

/* Less grain where the picture stands still: a line is mixed with what was shown of it one frame ago,
 * the more the more alike the two are over a few pixels. Where something moves nothing is mixed, and
 * it needs no later field, so it adds no delay.
 * Lines torn by a short burst (Wi-Fi: 5 to 15 lines) are replaced by those of one frame ago, as long as the
 * picture around them is clean and not more than HOLD_MAX times in a row: what comes in from a weak
 * transmitter is shown as it is, never held. With g_hold_lost, lines with nothing of the picture left (the signal gone) are
 * held too, however many, up to HOLD_MAX times.
 * A weak signal's colour (field->colour) is averaged further, and only then is the faint part taken out that is noise. */
#define BURST_BEGIN 5           /* line_noise; bright spots and text stay below */
#define BURST_GOES_ON 3
#define BURST_LINES 32          /* torn lines, of the last few hundred, that are still bursts */
#define HOLD_MAX 2
#define LOST_NOISE 15           /* line_noise of a line that is noise from end to end */
typedef struct {
    int h;
    int mode, shaped;                   /* this field's picture_calm; with edges: its lines that are final */
    uint8_t was[2][FIELD_W];            /* edges: the two lines above the next one, as they were */
    uint8_t text[FIELD_H][FIELD_W / 8]; /* edges: OSD text blocks of each line (255) */
    uint8_t text_any[FIELD_H];          /*   ... and whether the line has any */
    int burst, torn;                    /* the line before was torn; leaky count of them, in 1/256 */
    int seen[2];                        /* fields of each parity mixed so far, to 2 */
    unsigned hist[64], hist_n;          /* this field's tip noise, in codes, of the lines away from the edges */
    int est, run;                       /* the last field's median and this line's running noise, x4 */
    uint8_t above[FIELD_W];             /* the line before as the decoder drew it, before any repair */
    uint8_t click[2][FIELD_H][FIELD_W / 8];         /* the last field's click marks, by field->lower */
    uint8_t held[2][FIELD_H];           /* times in a row; HOLD_MAX also while there is nothing to hold */
    uint8_t y[2][FIELD_H][FIELD_W], c[2][2][FIELD_H][FIELD_W / 2];      /* by field->lower */
    uint8_t attenuation[2][FIELD_H][FIELD_W / 2];   /* shared by both chroma planes */
    uint8_t cored[2][FIELD_H];
} calm_t;
/* With g_picture_calm, also less colour noise (chroma mixed where luma stands still, colour faded in the dark) and,
 * with edges, the camera's single-line overshoot taken off horizontal edges: a line is final once the two below it
 * are in. Returns the lines from the field's top that are final, the scaler's limit: line1 but with edges. */
int field_calm(calm_t *m, field_t *f, int line0, int line1);     /* lines in order; line0 == 0 begins a field */
extern int g_calm;                      /* 0: no mixing with the frame before (the setting temporal_filter) */
enum { PICTURE_CALM_OFF, PICTURE_CALM_COLOUR, PICTURE_CALM_EDGES };
extern int g_picture_calm;              /* the setting picture_calm; taken at each field's start */
extern int g_hold_lost;                 /* the setting hold_lost_lines */

/* The flight controller's OSD chip draws its text one line higher in every lower field, although the
 * field lies only half a line lower: scaled like the camera's picture, the text shakes by half a
 * line. So blocks with text in them (hard white next to black) are placed by the chip's rule.
 * Whether it applies is seen from the white pixels per line of successive fields. */
#define OSD_BLOCK 16
typedef struct { int16_t line; uint8_t w[4]; } row_tap_t;    /* the filter's top line but one, weights */
/* The lines across are kept for the last RING field lines only: written for all of a field they went through the
 * cache to memory and back. A row's four lines and a chunk of eight fit; one that is gone is made again. */
#define RING 16
typedef struct {
    _Alignas(64) uint8_t across[RING][PIC_WIDE];        /* Y, by field line % RING */
    _Alignas(64) uint8_t across_c[2][RING][PIC_WIDE / 2];   /* Cb, Cr */
    int16_t ring[RING];                     /* the field line in each, -1: none */
    uint8_t text[FIELD_H][PIC_WIDE / OSD_BLOCK];
    uint16_t white[2][FIELD_H];             /* per line: this field's and the one before */
    int h, lower, osd;                      /* osd > 0: the rule applies */
    uint8_t osd_white, osd_black;           /* OSD_WHITE and OSD_BLACK, as field_tone leaves them */
    int taps_h, taps_out_h;                 /* field and picture heights the tables below are for */
    row_tap_t luma[2][PIC_H], text_taps[2][PIC_H], chroma[2][PIC_H / 2];  /* by lower */
    int16_t need[2][2][PIC_H / 2];          /* [lower][osd > 0][row / 2]: picture_ready's lowest line */
} scaler_t;                                 /* one per thread of use */
/* Brightness, contrast and colour (../tone.h) of the field's lines, after field_calm, which goes by the
 * noise in the decoder's own codes and keeps its lines as they were, and before picture_across. After picture_begin, once
 * for each line. */
void field_tone(scaler_t *s, const tone_t *t, field_t *f, int line0, int line1);
/* Before the field's first line */
void picture_begin(scaler_t *s, const field_t *f);
/* First across for the field's lines, then down for the picture's rows [row0, row1) (even numbers)
 * whose source lines (two above, two below) are done. Both can follow a field that is still
 * coming in. */
void picture_across(scaler_t *s, const field_t *f, int line0, int line1);
/* With the field's first `lines` lines there: the picture's rows before this one can be made (from: some are known to be) */
int picture_ready(const scaler_t *s, const field_t *f, int from, int lines);
void picture_down(scaler_t *s, const field_t *f, uint8_t *y, uint8_t *uv, int stride, int row0, int row1);
#endif
