// SPDX-License-Identifier: AGPL-3.0-or-later
#include "scan.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "fm_cvbs_demod.h"
#include "radio.h"
#include "../files_lock.h"
#include "../spectrum.h"

#define SCAN_GAIN        10
#define GAIN_STRONG      (-20)
#define TRIES            8          /* strong channels decoded at most in one-shot scan */
#define LIVE_VIDEO_TRIES 4          /* strongest RF clusters verified for video per live sweep */
#define VIDEO_MS         60         /* of each */
#define LEVEL_FRAMES     24         /* 13 ms */
#define LEVEL_SKIP       8
#define GAIN_WAIT_MAX    256        /* max frames (~135 ms) waiting for a gapless gain change */
#define VIDEO_LINES      600        /* of about 940 in that time */
#define SAME_MHZ         20         /* a transmitter is heard this far on either side */
#define MIDDLE_MHZ       (-0.35)    /* middle of sync tip and white against the channel's frequency, measured */

typedef struct { int mhz, gain, tried; double level; } spot_t;

static int cmp_level(const void *a, const void *b) {
    const double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

/* Normalize a peak reading taken at `gain` onto SCAN_GAIN's scale. */
static double level_norm(double lvl, int gain) {
    if (lvl < 1.0) lvl = 1.0;
    return lvl * pow(10.0, (SCAN_GAIN - gain) / 20.0);
}

/* Estimated level in dBm from a SCAN_GAIN-normalized peak (full scale 2047).
 * Shared by one-shot scan() and scan_live(). */
static int level_to_dbm(double norm_lvl) {
    if (norm_lvl < 1.0) norm_lvl = 1.0;
    int dbm = (int)lrint(20.0 * log10(norm_lvl / 2047.0)) - SCAN_GAIN - 30;
    if (dbm < -120) dbm = -120;
    if (dbm > 0) dbm = 0;
    return dbm;
}

/* The next frame; a stream's first one may take longer */
static int g_begun;
static int start(void) { g_begun = 1; return radio_start(RADIO_ALL, RADIO_FLAGS); }
static radio_frame_t *next(void) {
    const int ms = g_begun ? RADIO_FIRST_MS : 300;
    g_begun = 0;
    return radio_next(ms);
}

/* Collect LEVEL_FRAMES frames whose actual gain matches `want_gain` (or unknown-firmware
 * RADIO_GAIN_NONE), skipping any frames still taken at an older gain. */
static double level_collect(int want_gain, int require_epoch, uint32_t prev_epoch, int *got_gain, uint32_t *last_epoch) {
    double v[LEVEL_FRAMES];
    int n = 0, skip = LEVEL_SKIP, waited = 0;
    int actual = RADIO_GAIN_NONE;
    uint32_t ep = prev_epoch;
    while (n < LEVEL_FRAMES) {
        radio_frame_t *f = next();
        if (!f) break;
        const int fg = f->gain;
        const uint32_t fe = f->gain_epoch;
        const int match = (fg == RADIO_GAIN_NONE) ||
                          (fg == want_gain && (!require_epoch || fe != prev_epoch));
        if (!match) {
            radio_done();
            if (++waited >= GAIN_WAIT_MAX) break;
            continue;
        }
        actual = fg;
        ep = fe;
        if (skip) skip--;
        else if (f->u.h.n) v[n++] = f->u.h.peak;
        radio_done();
    }
    if (got_gain) *got_gain = actual;
    if (last_epoch) *last_epoch = ep;
    if (!n) return -1;
    qsort(v, (size_t)n, sizeof *v, cmp_level);
    return v[n / 2];
}

/* Measure median peak at SCAN_GAIN; if strong (> 1200), switch in-stream to GAIN_STRONG
 * so gain_set_gapless opens a fresh receive window at the lower gain and frames still at
 * SCAN_GAIN are skipped instead of misread as clipped GAIN_STRONG readings. */
static double level_measure(int mhz, int *gain_out, int *last_mhz, int *last_gain) {
    int gain = SCAN_GAIN;
    const int need_reopen = (*last_mhz == mhz) && (*last_gain != SCAN_GAIN);
    radio_gain(SCAN_GAIN);
    if (radio_tune(mhz) < 0 || start() < 0) return -1;
    *last_mhz = mhz;
    *last_gain = SCAN_GAIN;

    uint32_t epoch = 0;
    int wait_epoch = 0;
    if (need_reopen) {
        radio_frame_t *f0 = next();
        if (f0) {
            epoch = f0->gain_epoch;
            if (f0->gain != RADIO_GAIN_NONE) {
                wait_epoch = 1;
                radio_gain_again(SCAN_GAIN);
            }
            radio_done();
        }
    }
    int got = RADIO_GAIN_NONE;
    double lvl = level_collect(SCAN_GAIN, wait_epoch, epoch, &got, &epoch);
    if (lvl > 1200 && got == SCAN_GAIN) {
        radio_gain(GAIN_STRONG);
        int got2 = RADIO_GAIN_NONE;
        const double lvl2 = level_collect(GAIN_STRONG, 0, epoch, &got2, &epoch);
        if (lvl2 >= 0) {
            gain = GAIN_STRONG;
            lvl = lvl2;
            *last_gain = GAIN_STRONG;
        }
    }
    radio_stop();
    if (gain_out) *gain_out = gain;
    return lvl;
}

/* Video lines seen in VIDEO_MS, and the transmitter's offset from mhz */
static int video(int mhz, int gain, double *offset, int *last_mhz, int *last_gain) {
    static fm_cvbs_demod_t d;
    uint32_t samples = 0;
    memset(&d, 0, sizeof d);
    fm_cvbs_init(&d, RADIO_RATE, 1);
    const int clamped = gain < RADIO_GAIN_MIN ? RADIO_GAIN_MIN : gain > RADIO_GAIN_MAX ? RADIO_GAIN_MAX : gain;
    const int need_reopen = (*last_mhz == mhz) && (*last_gain != clamped);
    radio_gain(clamped);
    if (radio_tune(mhz) < 0 || start() < 0) return 0;
    *last_mhz = mhz;
    *last_gain = clamped;

    uint32_t prev_epoch = 0;
    int wait_epoch = 0, waited = 0;
    if (need_reopen) {
        radio_frame_t *f0 = next();
        if (f0) {
            prev_epoch = f0->gain_epoch;
            if (f0->gain != RADIO_GAIN_NONE) {
                wait_epoch = 1;
                radio_gain_again(clamped);
            }
            radio_done();
        }
    }
    while (samples < RADIO_RATE / 1000 * VIDEO_MS) {
        radio_frame_t *f = next();
        if (!f) break;
        const int fg = f->gain;
        const int match = (fg == RADIO_GAIN_NONE) ||
                          (fg == clamped && (!wait_epoch || f->gain_epoch != prev_epoch));
        if (!match) {
            radio_done();
            if (++waited >= GAIN_WAIT_MAX) break;
            continue;
        }
        wait_epoch = 0;
        if (f->u.h.lost) fm_cvbs_skip(&d, f->u.h.lost);
        const uint8_t *ph = f->u.bytes + sizeof f->u.h;
        for (uint32_t o = 0; o < f->u.h.n; o += 4096)
            fm_cvbs_process_phase8(&d, ph + o, f->u.h.n - o < 4096 ? f->u.h.n - o : 4096);
        samples += f->u.h.n;
        radio_done();
    }
    radio_stop();
    /* radians per sample: the sync tip, and white 2.5 sync heights above blanking */
    const double mhz_per = RADIO_RATE / 1e6 / (2 * M_PI);
    *offset = (d.sy_sync / 2097152.0 + d.sync_h_ema * 1.75) * mhz_per - MIDDLE_MHZ;
    return (int)d.hsync_count;
}

int scan(const char *path, int common, const volatile int *stop) {
    static spot_t s[ANALOG_BANDS * 8];
    int n = 0, hits[TRIES], nhits = 0;
    int last_mhz = 0, last_gain = RADIO_GAIN_NONE;
    if (radio_open() < 0) return -1;
    for (int b = 0; b < ANALOG_BANDS; b++)
        for (int c = 0; c < 8; c++) {
            const int mhz = ANALOG_MHZ[b][c];
            int i = 0;
            if ((common && b >= ANALOG_COMMON) || mhz < ANALOG_SCAN_MIN || mhz > ANALOG_SCAN_MAX) continue;
            while (i < n && s[i].mhz != mhz) i++;
            if (i == n) s[n++] = (spot_t){ .mhz = mhz };
        }
    double sorted[ANALOG_BANDS * 8];
    int measured = 0;
    /* a radio that gives nothing on the first two channels gives nothing on the rest: it needs a new load */
    for (int i = 0; i < n && !*stop && (i < 2 || measured); i++) {
        /* the receiver takes in 10 MHz: 2 MHz further on is the same */
        int near = -1;
        for (int k = 0; k < i && near < 0; k++) if (abs(s[k].mhz - s[i].mhz) <= 2) near = k;
        if (near >= 0) { s[i].level = s[near].level; s[i].gain = s[near].gain; continue; }
        s[i].gain = SCAN_GAIN;
        s[i].level = level_measure(s[i].mhz, &s[i].gain, &last_mhz, &last_gain);
        measured += s[i].level >= 0;
        if (s[i].level < 1) s[i].level = 1;
    }
    for (int i = 0; i < n; i++) sorted[i] = s[i].level = level_norm(s[i].level, s[i].gain);
    qsort(sorted, (size_t)n, sizeof *sorted, cmp_level);
    const double noise = n ? sorted[n / 4] : 1;
    for (int t = 0; t < TRIES && measured && !*stop; t++) {
        int best = -1;
        double off = 0;
        for (int i = 0; i < n; i++) if (!s[i].tried && (best < 0 || s[i].level > s[best].level)) best = i;
        if (best < 0 || s[best].level < noise * 2.5) break;
        const int gain = SCAN_GAIN + (int)lrint(20 * log10(450 / s[best].level));
        const int lines = video(s[best].mhz, gain, &off, &last_mhz, &last_gain);
        const int is = lines > VIDEO_LINES && fabs(off) < 8;
        const int at = s[best].mhz + (is ? (int)lrint(off) : 0);
        fprintf(stderr, "scan: %d MHz level %.0f: %d lines, offset %+.1f%s\n", s[best].mhz, s[best].level, lines, off, is ? ", video" : "");
        if (is) hits[nhits++] = at;
        for (int i = 0; i < n; i++) if (i == best || (is && abs(s[i].mhz - at) <= SAME_MHZ)) s[i].tried = 1;
    }
    radio_close();
    if (*stop) return -1;
    if (!measured) { fprintf(stderr, "scan: the radio measured nothing\n"); return -2; }      /* the old results stay */

    char tmp[300];
    snprintf(tmp, sizeof tmp, "%s.tmp", path);
    FILE *f = fopen(tmp, "w");
    if (!f) return -1;
    fprintf(f, "# band ch freq_mhz nf_hex rms est_dbm hit\n");
    for (int b = 0; b < ANALOG_BANDS; b++)
        for (int c = 0; c < 8; c++) {
            int i = 0, hit = 0;
            while (i < n && s[i].mhz != ANALOG_MHZ[b][c]) i++;
            if (i == n || (common && b >= ANALOG_COMMON)) continue;
            for (int h = 0; h < nhits; h++) {           /* the channels nearest to the transmitter */
                int d = 1000;
                for (int k = 0; k < n; k++) if (abs(s[k].mhz - hits[h]) < d) d = abs(s[k].mhz - hits[h]);
                hit |= abs(s[i].mhz - hits[h]) == d;
            }
            fprintf(f, "%c %d %d 0x%04x %.2f %d %d\n", ANALOG_BAND_LETTER[b], c + 1, s[i].mhz, 2284 + s[i].mhz - 5470, s[i].level,
                    level_to_dbm(s[i].level), hit);
        }
    const int ok = !ferror(f);
    return fclose(f) == 0 && ok && rename(tmp, path) == 0 ? 0 : -1;
}

static int64_t scan_mono_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

/* Verify analog video on the strongest RF clusters of a completed live sweep
 * so a single VTX seen across neighboring 10 MHz channels is pinned to its true channel. */
static void live_check_video(analog_spec_t *st, const double lin[SPEC_MAX], int *last_mhz, int *last_gain, const volatile int *stop) {
    double sorted[SPEC_MAX];
    int nvalid = 0;
    for (int i = 0; i < st->count && i < SPEC_MAX; i++)
        if (st->valid[i]) sorted[nvalid++] = lin[i];
    if (!nvalid) return;
    qsort(sorted, (size_t)nvalid, sizeof *sorted, cmp_level);
    const double noise = sorted[nvalid / 4];

    uint8_t next_hit[SPEC_MAX] = { 0 };
    uint8_t tried[SPEC_MAX] = { 0 };
    for (int t = 0; t < LIVE_VIDEO_TRIES && !*stop; t++) {
        int best = -1;
        for (int i = 0; i < st->count && i < SPEC_MAX; i++)
            if (st->valid[i] && !tried[i] && (best < 0 || lin[i] > lin[best])) best = i;
        if (best < 0 || lin[best] < noise * 2.5) break;
        const int vgain = SCAN_GAIN + (int)lrint(20.0 * log10(450.0 / (lin[best] < 1.0 ? 1.0 : lin[best])));
        double off = 0;
        const int lines = video(st->freq[best], vgain, &off, last_mhz, last_gain);
        const int is = lines > VIDEO_LINES && fabs(off) < 8.0;
        const int at = (int)st->freq[best] + (is ? (int)lrint(off) : 0);
        if (is) {
            int d = 10000;
            for (int k = 0; k < st->count && k < SPEC_MAX; k++)
                if (abs((int)st->freq[k] - at) < d) d = abs((int)st->freq[k] - at);
            for (int k = 0; k < st->count && k < SPEC_MAX; k++)
                if (abs((int)st->freq[k] - at) == d) next_hit[k] = 1;
        }
        for (int i = 0; i < st->count && i < SPEC_MAX; i++)
            if (abs((int)st->freq[i] - (int)st->freq[best]) <= 4 ||
                (is && abs((int)st->freq[i] - at) <= SAME_MHZ))
                tried[i] = 1;
    }
    if (!*stop) memcpy(st->hit, next_hit, sizeof st->hit);
}

int scan_live(const char *status_path, int common, uint64_t req_id, const volatile int *stop) {
    char scope[300];
    analog_spec_scope_from_file(status_path, scope, sizeof scope);
    analog_spec_tx_t tx;
    if (analog_spec_tx_open(&tx, scope[0] ? scope : NULL, req_id) < 0) return -3;
    if (radio_open() < 0) {
        analog_spec_tx_close(&tx);
        return -1;
    }
    analog_spec_t st;
    spec_build_table(&st, common);
    st.req_id = req_id;
    double lin[SPEC_MAX];
    for (int i = 0; i < SPEC_MAX; i++) lin[i] = 1.0;

    int deaf = 0, announced = 0, peer_gone = 0;
    int last_mhz = 0, last_gain = RADIO_GAIN_NONE;
    while (!*stop && !peer_gone) {
        int measured = 0, tried = 0;
        int prev_mhz = 0, prev_dbm = SPEC_DBM_NONE;
        double prev_lin = 1.0;
        for (int i = 0; i < st.count && !*stop && !peer_gone; i++) {
            const int mhz = st.freq[i];
            int dbm;
            double nlvl;
            if (prev_mhz > 0 && mhz - prev_mhz <= 2) {
                dbm = prev_dbm;
                nlvl = prev_lin;
            } else {
                int gain = SCAN_GAIN;
                const double lvl = level_measure(mhz, &gain, &last_mhz, &last_gain);
                tried++;
                if (lvl >= 0) {
                    measured++;
                } else {
                    prev_mhz = 0;
                    spec_invalidate_slot(&st, i);
                    lin[i] = 1.0;
                    if (tried >= 2 && !measured) { deaf = 1; break; }
                    st.cursor = i;
                    st.ts_ms = scan_mono_ms();
                    if (analog_spec_tx_send(&tx, &st) < 0) { peer_gone = 1; break; }
                    continue;
                }
                nlvl = level_norm(lvl, gain);
                dbm = level_to_dbm(nlvl);
                prev_mhz = mhz;
                prev_dbm = dbm;
                prev_lin = nlvl;
            }
            lin[i] = nlvl;
            spec_update_slot(&st, i, dbm);
            st.cursor = i;
            st.ts_ms = scan_mono_ms();
            if (analog_spec_tx_send(&tx, &st) < 0) { peer_gone = 1; break; }
            if (!announced && status_path && *status_path &&
                files_replace(status_path, "state=live\nlink=0\n", 18) == 0) {
                announced = 1;
            }
        }
        if (!*stop && !peer_gone && !measured) deaf = 1;
        if (deaf || peer_gone) break;
        if (!*stop) {
            live_check_video(&st, lin, &last_mhz, &last_gain, stop);
            if (*stop) break;
            st.sweeps++;
            st.cursor = -1;
            st.ts_ms = scan_mono_ms();
            if (analog_spec_tx_send(&tx, &st) < 0) { peer_gone = 1; break; }
        }
    }
    analog_spec_tx_close(&tx);
    radio_close();
    if (deaf) { fprintf(stderr, "scan_live: the radio measured nothing\n"); return -2; }
    return 0;
}
