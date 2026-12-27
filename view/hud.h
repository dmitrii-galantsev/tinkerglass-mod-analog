// SPDX-License-Identifier: AGPL-3.0-or-later
/* The reception HUD over the picture: the antennas, bars, channel and level, drawn by AnalG3N's renderer
 * (g3_analog_hud.h) and shown by core.display as its overlay card (tg_popup.h frames in run/display/overlay, never a key
 * taken). A thread of its own at normal priority reads what the viewer knows five times a second, redraws only when
 * something shown changed and publishes only the pixels that did: nothing of it is on the decoder's or the scaler's way. */
#ifndef ANALOG_HUD_H
#define ANALOG_HUD_H

#include "g3_analog_hud.h"
#include "radio.h"
#include "settings.h"
#include "tg_popup.h"
#include "../tone.h"

/* what the viewer knows, every 200 ms */
typedef struct {
    unsigned ants;          /* the antennas in the picture now: the dump engine's mask bits R0 R1 A2 A3 */
    unsigned headband;      /* bit 0, 1: the antenna in the headband is in use in A2's, A3's place */
    int four;               /* the running stream carries all four, whatever the settings say now */
    float power[4];         /* with four: each one's, any unit */
    int bars_beside;        /* the picture is 4:3, with black bars beside it */
    int video;              /* analog.status's: 0 when the goggles say "No video signal" */
    int sync;               /* % of the last second's lines on time */
    int signal_db;          /* as analog.status's signal_db: the strongest antenna's */
    const char *channel;    /* "B3" */
    int batt_pct;           /* 0..100 goggles battery from dji_sys log, or -1 if unavailable */
    int batt_charging;      /* 1 while charging */
} hud_in_t;

/* The goggles' battery, from the last whole report in dji_sys' log (as tgd.c). 1 = found, `at` is its
 * place in the file; else nothing is changed. */
int hud_battery_read(const char *path, int *soc, int *charging, long *at);
/* Looked at every 2 s. A look without a new report (a log just begun anew, or none written any more)
 * keeps the value, for about 14 s. */
#define HUD_BATTERY_MISSED 7
typedef struct { int pct, charging, missed; long at; } hud_battery_t;
#define HUD_BATTERY_NONE ((hud_battery_t){ -1, 0, 0, -1 })
void hud_battery_look(hud_battery_t *b, const char *path);
/* Any thread: the HUD has a value to show. Without one DJI's own icon stays (stock_ui.c). */
int hud_battery_known(void);

/* The gain a frame's peak was taken at, for its dB: the frame's own (radio.c moves it to the first samples at a new
 * gain, the radio's own fast changes included, so the first frame after one already has it), else the viewer's: a
 * recording carries none, nor a stream before its first gain. */
static inline int hud_peak_gain(int recording, int frame_gain, int viewer_gain) {
    return recording || frame_gain == RADIO_GAIN_NONE ? viewer_gain : frame_gain;
}

/* The share of lines whose sync came on time, in %, over the last five looks (a second). `now`: the decoder's counters
 * as one word, its lines in the low half and those on time from bit 32; both may wrap. 0 when no field ended for two
 * looks: the stream stands still, and the second before it says nothing about the picture. */
typedef struct { uint64_t was[5]; unsigned at; } hud_lines_t;
static inline int hud_lines(hud_lines_t *w, uint64_t now) {
    const uint64_t then = w->was[w->at], last = w->was[(w->at + 3) % 5];
    w->was[w->at] = now; w->at = (w->at + 1) % 5;
    const uint32_t n = (uint32_t)now - (uint32_t)then, kept = (uint32_t)(now >> 32) - (uint32_t)(then >> 32);
    return n && now != last ? (int)(100ull * (kept < n ? kept : n) / n) : 0;
}

/* The renderer's parameters. `shown`: what is on the screen, the signal's level and each antenna's in dB, kept within 1
 * and 2 dB, and the lines on time, within 5 % (no redraw for every wobble, no colour that flickers).
 * `low`: the looks at one bar or none, up and down; `weak`: that has lasted. */
typedef struct { int db, ant[4], sync, low, weak; } hud_shown_t;
void hud_params(const hud_in_t *in, const analog_settings_t *set, hud_shown_t *shown, g3h_params_t *out);
/* Any thread: the picture's brightness, contrast and colour (../tone.h, tone_pack). The HUD's thread takes the adjuster's
 * changes from its socket as they come */
uint32_t hud_tone(void);
void hud_tone_set(uint32_t packed);

/* The frame file: a new file renamed over the old one when the HUD moves or changes its size, else only what changed.
 * Returns 1 published, 0 nothing changed, -1 the file could not be made; with the HUD off the file goes. */
typedef struct { char path[256]; tg_popup_hdr *map; size_t len; } hud_out_t;
int hud_publish(hud_out_t *o, const g3h_cache_t *c);

typedef void (*hud_sample_fn)(hud_in_t *in);
/* The thread takes the overlay's lock, waiting while another writer holds it. A frame a previous writer left (a
 * crash) goes then: only this one's can show. */
void hud_start(hud_sample_fn sample, const char *config);
void hud_stop(void);
#endif
