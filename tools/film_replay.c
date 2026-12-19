// SPDX-License-Identifier: AGPL-3.0-or-later
/* Host replay of an IQ8_MRC4 capture (view/iqcap.c) through the picture's own code, for iq.py film-render:
 * the cleaner as view.c's clean() does it (channel filter, offset, antenna join), the decoder in view.c's pieces,
 * then field_calm, picture_across and picture_down as its scaler thread calls them, 4:3 1440x1080 NV12, one picture
 * per field. Settings come from a file in analog.conf's format, through the viewer's own settings_read, settings_apply
 * and fm_cvbs_grade_set. Not what the goggles run in two ways: x86 C, not NEON (rounding may differ in the last
 * code), and no gain-epoch re-learning of the offset.
 *
 *   film_replay -i capture.iqp [-c analog.conf] [-o pictures.nv12] [-s fields_to_skip]
 * prints key=value lines (fields, fps, picture numbers of the fields after the skipped ones). */
#define _GNU_SOURCE
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "antenna.h"
#include "fm_cvbs_demod.h"
#include "iq_pack.h"
#include "iqlp.h"
#include "offset.h"
#include "picture.h"
#include "settings.h"

static fm_cvbs_demod_t D;
static field_t F;
static scaler_t S;
static calm_t M;
static uint8_t pic_y[PIC_H * PIC_W], pic_uv[PIC_H / 2 * PIC_W];
static struct { parity_t parity; int lines, have; } V;
static FILE *g_out;
static unsigned g_field, g_skip, g_kept, g_pal;
static int g_lowpass;

static struct {
    uint64_t hist[256], y_sum, uv_n;
    double y_sq, uv_sum, uv_sq;
} N;

static void field_begin(void) {
    static int v_locked;
    if (D.v_locked && !v_locked) memset(&V.parity, 0, sizeof V.parity);
    v_locked = D.v_locked;
    F.lower = parity_next(&V.parity, D.vs_frac);
    F.h = D.out_h == 288 ? 288 : 240;
    V.lines = 0;
    V.have = 1;
}

static void field_grow(int lines) {
    if (!V.have || lines <= V.lines) return;
    if (lines > F.h) lines = F.h;
    const size_t n = (size_t)(lines - V.lines);
    memcpy(F.y[V.lines], D.out_y[V.lines], n * FIELD_W);
    for (int p = 0; p < 2; p++) memcpy(F.c[p][V.lines], D.out_c[p][V.lines], n * FIELD_W / 2);
    memcpy(F.noise + V.lines, D.line_noise + V.lines, n);
    memcpy(F.tip + V.lines, D.tip_noise + V.lines, n);
    memcpy(F.click[V.lines], D.click[V.lines], n * (FIELD_W / 8));
    V.lines = lines;
}

static void count(void) {
    for (size_t i = 0; i < sizeof pic_y; i++) {
        N.hist[pic_y[i]]++;
        N.y_sum += pic_y[i];
        N.y_sq += (double)pic_y[i] * pic_y[i];
    }
    for (size_t i = 0; i < sizeof pic_uv; i += 2) {
        const double u = pic_uv[i] - 128.0, v = pic_uv[i + 1] - 128.0, m = sqrt(u * u + v * v);
        N.uv_sum += m;
        N.uv_sq += m * m;
        N.uv_n++;
    }
}

static void field_end(void) {
    if (!V.have) return;
    field_grow(F.h);
    picture_begin(&S, &F);
    for (int l = 0, done = 0, rows = 0; l < F.h || rows < PIC_H;) {
        const int e = l + 8 < F.h ? l + 8 : F.h;
        const int fin = field_calm(&M, &F, l, e);
        picture_across(&S, &F, done, fin);
        done = fin;
        l = e;
        const int r = l >= F.h ? PIC_H : picture_ready(&S, &F, rows, done);
        if (r > rows) { picture_down(&S, &F, pic_y, pic_uv, PIC_W, rows, r); rows = r; }
    }
    if (g_field++ >= g_skip) {
        g_kept++;
        g_pal = F.h == 288;
        count();
        if (g_out) { fwrite(pic_y, 1, sizeof pic_y, g_out); fwrite(pic_uv, 1, sizeof pic_uv, g_out); }
    }
    V.have = 0;
}

#define PIECE 2048u
static void decode(const uint8_t *ph, unsigned n, uint32_t lost) {
    const int gone = lost ? fm_cvbs_skip(&D, lost) : 0;
    if (gone > 1) V.parity.n += (unsigned)(gone - 1);
    if (gone > 0) { field_end(); field_begin(); }
    for (unsigned k; n; n -= k, ph += k) {
        k = n < PIECE ? n : PIECE;
        if (fm_cvbs_process_phase8(&D, ph, k) > 0) { field_end(); field_begin(); }
        else field_grow(D.cur_line - (D.out_h == 288 ? 23 : 20));
    }
}

static double percentile(double q) {
    const uint64_t total = (uint64_t)g_kept * sizeof pic_y, want = (uint64_t)(q * total);
    uint64_t acc = 0;
    for (int i = 0; i < 256; i++) if ((acc += N.hist[i]) > want) return i;
    return 255;
}

int main(int argc, char **argv) {
    const char *in = NULL, *out = NULL, *conf = "/nonexistent";
    for (int c; (c = getopt(argc, argv, "i:o:c:s:")) != -1;) {
        if (c == 'i') in = optarg;
        else if (c == 'o') out = optarg;
        else if (c == 'c') conf = optarg;
        else if (c == 's') g_skip = (unsigned)atoi(optarg);
        else in = NULL;
    }
    if (!in) { fprintf(stderr, "usage: %s -i capture.iqp [-c analog.conf] [-o pictures.nv12] [-s skipped_fields]\n", argv[0]); return 2; }
    FILE *fp = fopen(in, "rb");
    if (!fp) { perror(in); return 1; }
    if (out && !(g_out = fopen(out, "wb"))) { perror(out); return 1; }

    picture_init(PIC_W, PIC_H);
    fm_cvbs_init(&D, 15360000u, 1);
    static analog_settings_t set;
    settings_read(conf, &set);
    settings_apply(&set, &D.despike, &D.steady_black, &g_calm, &g_lowpass, &D.flywheel, &g_hold_lost, &g_picture_calm, &D.chroma_lp);
    D.no_weak = !set.weak_picture;
    fm_cvbs_grade_set(set.saturation, set.contrast, set.brightness, set.gamma, set.film);

    static uint8_t lut[IQP_LUT_SIZE];
    iqp_build_phase_lut(lut);
    static iqlp_t lp;
    static uint8_t buf[32768], raw[OFFSET_BLOCK], ph[OFFSET_BLOCK];
    static antenna_join_t join;
    uint32_t lost_acc = 0;
    unsigned frames = 0;
    uint64_t samples = 0;
    int lp_on = 0;
    field_begin();
    for (;;) {
        struct iqp_frame_hdr h;
        if (fread(&h, sizeof h, 1, fp) != 1) break;
        if (h.magic != IQP_MAGIC || (h.fmt & IQP_FMT_MASK) != IQP_FMT_IQ8_MRC4) {
            fprintf(stderr, "frame %u: not IQ8_MRC4 (all four antennas combined); only that is supported\n", frames);
            return 1;
        }
        const size_t pl = h.n ? (size_t)h.n * 2 + IQP_IQ8_MRC4_PRELUDE : 0;
        if (pl > sizeof buf || fread(buf, 1, pl, fp) != pl) { fprintf(stderr, "frame %u: short\n", frames); return 1; }
        frames++;
        lost_acc += h.lost;
        if (!h.n) continue;
        int n = h.n > IQLP_MAX ? IQLP_MAX : h.n;
        const uint32_t lost = lost_acc;
        lost_acc = 0;
        if (g_lowpass != lp_on || lost) { iqlp_reset(&lp); lp_on = g_lowpass; }
        uint32_t p[4];
        memcpy(p, buf, sizeof p);
        iqlp_load8(&lp, (const int8_t *)buf + IQP_IQ8_MRC4_PRELUDE, n, (int)(IQP_IQ8_MRC4_UP(p[0]) & 3u));
        const int ant = (int)IQP_FMT_ANT(h.fmt), learn = !offset_known(ant);
        float d[2];
        if (lp_on) iqlp_phase_part(&lp, 0, n, lut, raw); else iqlp_bare_part(&lp, 0, n, lut, raw);
        if (learn) offset_measure(raw, n, ant, 1, d);
        offset_map(raw, ph, n, ant);
        if (!learn) offset_measure(raw, n, ant, 1, d);
        if (lp_on) iqlp_kept(&lp, n);
        antenna_join(&join, ph, n, ant, !lost);
        samples += (uint64_t)n;
        decode(ph, (unsigned)n, lost);
    }
    if (g_out) fclose(g_out);
    if (!g_kept) { fprintf(stderr, "no fields after skipping %u (%u in all)\n", g_skip, g_field); return 1; }
    const double px = (double)g_kept * sizeof pic_y, mean = N.y_sum / px;
    uint64_t lo = 0, hi = 0;
    for (int i = 0; i <= 2; i++) lo += N.hist[i];
    for (int i = 253; i <= 255; i++) hi += N.hist[i];
    printf("frames=%u\nsamples=%llu\nsignal_s=%.3f\nfields=%u\nfields_kept=%u\nstandard=%s\nfps=%s\n", frames,
           (unsigned long long)samples, samples / 15360000.0, g_field, g_kept, g_pal ? "PAL" : "NTSC",
           g_pal ? "50" : "60000/1001");
    printf("mean_y=%.2f\nsd_y=%.2f\np1_y=%.0f\np99_y=%.0f\nclipped_black_pct=%.3f\nclipped_white_pct=%.3f\n", mean,
           sqrt(fmax(0, N.y_sq / px - mean * mean)), percentile(0.01), percentile(0.99), 100.0 * lo / px, 100.0 * hi / px);
    printf("chroma_mean=%.2f\nchroma_rms=%.2f\n", N.uv_sum / N.uv_n, sqrt(N.uv_sq / N.uv_n));
    return 0;
}
