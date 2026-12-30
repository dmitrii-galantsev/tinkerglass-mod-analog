// SPDX-License-Identifier: AGPL-3.0-or-later
#include "picture.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

/* Cubic interpolation (Catmull-Rom) with weights in 1/128. The two outer taps are never positive:
 * stored as magnitudes and subtracted with saturation, everything stays in 16 bits. */
typedef struct { uint8_t w[4]; } taps_t;

static taps_t cubic(double t) {
    double w[4] = { 0.5 * t * (1 - t) * (1 - t), 1 - 2.5 * t * t + 1.5 * t * t * t,
                    0.5 * t * (1 + 4 * t - 3 * t * t), 0.5 * t * t * (1 - t) };
    taps_t k;
    for (int i = 0; i < 4; i++) k.w[i] = (uint8_t)lround(w[i] * 128);
    int sum = k.w[1] + k.w[2] - k.w[0] - k.w[3];        /* flat areas must stay exact */
    k.w[t < 0.5 ? 1 : 2] = (uint8_t)(k.w[t < 0.5 ? 1 : 2] + 128 - sum);
    return k;
}

static inline __attribute__((unused)) uint8_t tap4(int a, int b, int c, int d, const uint8_t *w) {
    int v = (b * w[1] + c * w[2] - a * w[0] - d * w[3] + 64) >> 7;
    return (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
}

/* Across: 16 output pixels at a time come from 16 neighbouring input pixels (11 at 4/9). */
#define GROUP 16
/* Each table is an array of its own: LD1 of four registers, and the LDP the compiler makes of neighbouring Q loads,
 * are slow on in-order cores (llvm-mca's A55 model: 8 and 6 cycles against 4 for single loads) */
#define GROUPS_MAX (PIC_W / GROUP)
typedef struct { int16_t base[GROUPS_MAX]; uint8_t idx[4][GROUPS_MAX][GROUP], w[4][GROUPS_MAX][GROUP]; } group_t;
static group_t g_luma, g_chroma;

#define PAD 16          /* edge pixels repeated on both sides of a line */

static void build_groups(group_t *g, int out, int in) {
    for (int i = 0; i < out / GROUP; i++)
        for (int k = 0; k < GROUP; k++) {
            double x = (i * GROUP + k + 0.5) * in / out - 0.5;
            int x0 = (int)floor(x);
            if (!k) g->base[i] = (int16_t)(x0 - 1);
            taps_t t = cubic(x - x0);
            for (int j = 0; j < 4; j++) {
                g->idx[j][i][k] = (uint8_t)(x0 - 1 + j - g->base[i]);
                g->w[j][i][k] = t.w[j];
            }
        }
}

/* The loops over a row are built once for each width, as a constant */
static int g_width = PIC_W, g_height = PIC_H;
#define PER_WIDTH static inline __attribute__((always_inline))
#define ONE_WIDTH static __attribute__((noinline))

/* 16:9 is three pixels for one: the one itself, and one a third of the way to each neighbour */
_Static_assert(PIC_WIDE == 3 * FIELD_W && FIELD_W / 2 % 16 == 0, "across3");
/* Native 2x is two pixels for one: exact horizontal pixel doubling */
_Static_assert(PIC_2X_W == 2 * FIELD_W && FIELD_W / 2 % 16 == 0, "across2");
_Static_assert(PIC_SMALL_W / 2 % GROUP == 0 && PIC_SMALL_W <= PIC_W, "the tables hold Small");
static taps_t g_third[2];               /* a third before the pixel, a third after it */

void picture_init(int width, int height) {
    g_width = width;
    g_height = height;
    g_third[0] = cubic(2 / 3.0);
    g_third[1] = cubic(1 / 3.0);
    const int by_table = width == PIC_SMALL_W ? PIC_SMALL_W : PIC_W;     /* the other widths do without the tables */
    build_groups(&g_luma, by_table, FIELD_W);
    build_groups(&g_chroma, by_table / 2, FIELD_W / 2);
}

static void pad(uint8_t *line, const uint8_t *src, int in) {
    memset(line, src[0], PAD);
    memcpy(line + PAD, src, (size_t)in);
    memset(line + PAD + in, src[in - 1], PAD);
}

#ifdef __ARM_NEON
/* The compiler pairs loads of neighbouring 16 bytes into an LDP of two Q registers, which costs 6 cycles on these cores
 * against 1 each for two single loads (llvm-mca's A55 model); a pointer it cannot see through keeps them apart */
static inline const uint8_t *hide(const uint8_t *p) { __asm__("" : "+r"(p)); return p; }
static inline uint8x16_t filter16w(uint8x16_t a, uint8x16_t b, uint8x16_t c, uint8x16_t d, uint8x16_t w0, uint8x16_t w1, uint8x16_t w2, uint8x16_t w3) {
    uint16x8_t lo = vmlal_u8(vmull_u8(vget_low_u8(b), vget_low_u8(w1)), vget_low_u8(c), vget_low_u8(w2));
    uint16x8_t hi = vmlal_high_u8(vmull_high_u8(b, w1), c, w2);
    lo = vqsubq_u16(lo, vmlal_u8(vmull_u8(vget_low_u8(a), vget_low_u8(w0)), vget_low_u8(d), vget_low_u8(w3)));
    hi = vqsubq_u16(hi, vmlal_high_u8(vmull_high_u8(a, w0), d, w3));
    return vqrshrn_high_n_u16(vqrshrn_n_u16(lo, 7), hi, 7);
}
#endif

/* Two lines through the same tables (luma two lines, or a line's Cb and Cr): their eight table loads are shared, and the
 * second line's filter fills the first one's multiply latency, on which these in-order cores otherwise wait
 * (llvm-mca's A55 model: 41 cycles a group for one line alone, 27 a line for two) */
static void across2(const uint8_t *src0, const uint8_t *src1, int in, uint8_t *dst0, uint8_t *dst1, const group_t *g, int groups) {
    uint8_t line0[FIELD_W + 2 * PAD], line1[FIELD_W + 2 * PAD];
    pad(line0, src0, in);
    pad(line1, src1, in);
    for (int i = 0; i < groups; i++) {
        const uint8_t *s0 = line0 + PAD + g->base[i], *s1 = line1 + PAD + g->base[i];
#ifdef __ARM_NEON
        const uint8x16_t v0 = vld1q_u8(s0), v1 = vld1q_u8(s1);
        const uint8x16_t i0 = vld1q_u8(g->idx[0][i]), i1 = vld1q_u8(g->idx[1][i]), i2 = vld1q_u8(g->idx[2][i]), i3 = vld1q_u8(g->idx[3][i]);
        const uint8x16_t w0 = vld1q_u8(g->w[0][i]), w1 = vld1q_u8(g->w[1][i]), w2 = vld1q_u8(g->w[2][i]), w3 = vld1q_u8(g->w[3][i]);
        vst1q_u8(dst0 + i * GROUP, filter16w(vqtbl1q_u8(v0, i0), vqtbl1q_u8(v0, i1), vqtbl1q_u8(v0, i2), vqtbl1q_u8(v0, i3), w0, w1, w2, w3));
        vst1q_u8(dst1 + i * GROUP, filter16w(vqtbl1q_u8(v1, i0), vqtbl1q_u8(v1, i1), vqtbl1q_u8(v1, i2), vqtbl1q_u8(v1, i3), w0, w1, w2, w3));
#else
        for (int k = 0; k < GROUP; k++) {
            const uint8_t w[4] = { g->w[0][i][k], g->w[1][i][k], g->w[2][i][k], g->w[3][i][k] };
            dst0[i * GROUP + k] = tap4(s0[g->idx[0][i][k]], s0[g->idx[1][i][k]], s0[g->idx[2][i][k]], s0[g->idx[3][i][k]], w);
            dst1[i * GROUP + k] = tap4(s1[g->idx[0][i][k]], s1[g->idx[1][i][k]], s1[g->idx[2][i][k]], s1[g->idx[3][i][k]], w);
        }
#endif
    }
}

/* One line: two groups at a time, for the same reason (36 cycles a group) */
static void across(const uint8_t *src, int in, uint8_t *dst, const group_t *g, int groups) {
    uint8_t line[FIELD_W + 2 * PAD];
    pad(line, src, in);
    int i = 0;
#ifdef __ARM_NEON
    for (; i + 2 <= groups; i += 2) {
        const uint8x16_t v0 = vld1q_u8(line + PAD + g->base[i]), v1 = vld1q_u8(line + PAD + g->base[i + 1]);
        const uint8x16_t a0 = vqtbl1q_u8(v0, vld1q_u8(g->idx[0][i])), b0 = vqtbl1q_u8(v0, vld1q_u8(g->idx[1][i]));
        const uint8x16_t c0 = vqtbl1q_u8(v0, vld1q_u8(g->idx[2][i])), d0 = vqtbl1q_u8(v0, vld1q_u8(g->idx[3][i]));
        const uint8x16_t a1 = vqtbl1q_u8(v1, vld1q_u8(g->idx[0][i + 1])), b1 = vqtbl1q_u8(v1, vld1q_u8(g->idx[1][i + 1]));
        const uint8x16_t c1 = vqtbl1q_u8(v1, vld1q_u8(g->idx[2][i + 1])), d1 = vqtbl1q_u8(v1, vld1q_u8(g->idx[3][i + 1]));
        vst1q_u8(dst + i * GROUP, filter16w(a0, b0, c0, d0, vld1q_u8(g->w[0][i]), vld1q_u8(g->w[1][i]), vld1q_u8(g->w[2][i]), vld1q_u8(g->w[3][i])));
        vst1q_u8(dst + (i + 1) * GROUP, filter16w(a1, b1, c1, d1, vld1q_u8(g->w[0][i + 1]), vld1q_u8(g->w[1][i + 1]), vld1q_u8(g->w[2][i + 1]), vld1q_u8(g->w[3][i + 1])));
    }
#endif
    for (; i < groups; i++) {
        const uint8_t *s = line + PAD + g->base[i];
#ifdef __ARM_NEON
        const uint8x16_t v = vld1q_u8(s);
        vst1q_u8(dst + i * GROUP, filter16w(vqtbl1q_u8(v, vld1q_u8(g->idx[0][i])), vqtbl1q_u8(v, vld1q_u8(g->idx[1][i])), vqtbl1q_u8(v, vld1q_u8(g->idx[2][i])),
                                            vqtbl1q_u8(v, vld1q_u8(g->idx[3][i])), vld1q_u8(g->w[0][i]), vld1q_u8(g->w[1][i]), vld1q_u8(g->w[2][i]), vld1q_u8(g->w[3][i])));
#else
        for (int k = 0; k < GROUP; k++) {
            const uint8_t w[4] = { g->w[0][i][k], g->w[1][i][k], g->w[2][i][k], g->w[3][i][k] };
            dst[i * GROUP + k] = tap4(s[g->idx[0][i][k]], s[g->idx[1][i][k]], s[g->idx[2][i][k]], s[g->idx[3][i][k]], w);
        }
#endif
    }
}

#ifdef __ARM_NEON
typedef struct { uint8x16_t w[4]; } vtaps_t;
static inline vtaps_t vtaps(taps_t t) {
    return (vtaps_t){ { vdupq_n_u8(t.w[0]), vdupq_n_u8(t.w[1]), vdupq_n_u8(t.w[2]), vdupq_n_u8(t.w[3]) } };
}
static inline uint8x8_t filter8(uint8x8_t a, uint8x8_t b, uint8x8_t c, uint8x8_t d, const vtaps_t *t) {
    uint16x8_t lo = vmlal_u8(vmull_u8(b, vget_low_u8(t->w[1])), c, vget_low_u8(t->w[2]));
    lo = vqsubq_u16(lo, vmlal_u8(vmull_u8(a, vget_low_u8(t->w[0])), d, vget_low_u8(t->w[3])));
    return vqrshrn_n_u16(lo, 7);
}
static inline uint8x16_t filter16(uint8x16_t a, uint8x16_t b, uint8x16_t c, uint8x16_t d, const vtaps_t *t) {
    uint16x8_t lo = vmlal_u8(vmull_u8(vget_low_u8(b), vget_low_u8(t->w[1])), vget_low_u8(c), vget_low_u8(t->w[2]));
    uint16x8_t hi = vmlal_high_u8(vmull_high_u8(b, t->w[1]), c, t->w[2]);
    lo = vqsubq_u16(lo, vmlal_u8(vmull_u8(vget_low_u8(a), vget_low_u8(t->w[0])), vget_low_u8(d), vget_low_u8(t->w[3])));
    hi = vqsubq_u16(hi, vmlal_high_u8(vmull_high_u8(a, t->w[0]), d, t->w[3]));
    return vqrshrn_high_n_u16(vqrshrn_n_u16(lo, 7), hi, 7);
}
#endif

/* The same filter as across() to three times the width, without its tables */
static void across3(const uint8_t *src, int in, uint8_t *dst) {
    uint8_t line[FIELD_W + 2 * PAD];
    const uint8_t *p = line + PAD;
    pad(line, src, in);
#ifdef __ARM_NEON
    const vtaps_t before = vtaps(g_third[0]), after = vtaps(g_third[1]);
    uint8x16_t last = vld1q_u8(p - 16), now = vld1q_u8(p);
    for (int x = 0; x < in; x += 16) {
        const uint8x16_t next = vld1q_u8(p + x + 16);
        const uint8x16_t a = vextq_u8(last, now, 14), b = vextq_u8(last, now, 15), d = vextq_u8(now, next, 1), e = vextq_u8(now, next, 2);
        const uint8x16x3_t o = { { filter16(a, b, now, d, &before), now, filter16(b, now, d, e, &after) } };
        vst3q_u8(dst + 3 * x, o);
        last = now; now = next;
    }
#else
    for (int x = 0; x < in; x++) {
        const uint8_t *q = p + x;
        dst[3 * x] = tap4(q[-2], q[-1], q[0], q[1], g_third[0].w);
        dst[3 * x + 1] = q[0];
        dst[3 * x + 2] = tap4(q[-1], q[0], q[1], q[2], g_third[1].w);
    }
#endif
}

#define OSD_WHITE 225                   /* the text is brighter than nearly all of a camera's picture, */
#define OSD_BLACK 80                    /* and has a black edge in the same line */
#define OSD_SURE  16

PER_WIDTH void find_text(scaler_t *s, int l, int width) {
    const uint8_t white = s->osd_white, black = s->osd_black;
    const uint8_t *p = s->across[l % RING];
    uint8_t *text = s->text[l];
    unsigned n = 0;
    int b = 0;
#ifdef __ARM_NEON
    /* pairwise max/min/sum trees keep the blocks apart and the results in vectors: per-block reductions and
     * moves to general registers cost ~40 cycles a block on an A55 */
    for (; b + 8 <= width / OSD_BLOCK; b += 8, p += 8 * OSD_BLOCK) {
        uint8x16_t x[8];
        const uint8_t *odd = hide(p + OSD_BLOCK);       /* no LDP (hide()) */
        for (int i = 0; i < 8; i++) x[i] = vld1q_u8((i & 1 ? odd : p) + (i & ~1) * OSD_BLOCK);
        const uint8x16_t h4 = vpmaxq_u8(vpmaxq_u8(vpmaxq_u8(x[0], x[1]), vpmaxq_u8(x[2], x[3])), vpmaxq_u8(vpmaxq_u8(x[4], x[5]), vpmaxq_u8(x[6], x[7])));
        const uint8x16_t l4 = vpminq_u8(vpminq_u8(vpminq_u8(x[0], x[1]), vpminq_u8(x[2], x[3])), vpminq_u8(vpminq_u8(x[4], x[5]), vpminq_u8(x[6], x[7])));
        const uint8x8_t hi = vpmax_u8(vget_low_u8(h4), vget_high_u8(h4)), lo = vpmin_u8(vget_low_u8(l4), vget_high_u8(l4));
        const uint8x8_t t = vand_u8(vcge_u8(hi, vdup_n_u8(white)), vcle_u8(lo, vdup_n_u8(black)));
        vst1_u8(text + b, vand_u8(t, vdup_n_u8(1)));
        if (vget_lane_u64(vreinterpret_u64_u8(t), 0)) {
            const uint8x16_t w = vdupq_n_u8(white);
            uint8x16_t c[8];
            for (int i = 0; i < 8; i++) c[i] = vcgeq_u8(x[i], w);       /* -1 each, summed mod 256 */
            const uint8x16_t c4 = vpaddq_u8(vpaddq_u8(vpaddq_u8(c[0], c[1]), vpaddq_u8(c[2], c[3])), vpaddq_u8(vpaddq_u8(c[4], c[5]), vpaddq_u8(c[6], c[7])));
            const uint8x8_t cnt = vreinterpret_u8_s8(vneg_s8(vreinterpret_s8_u8(vpadd_u8(vget_low_u8(c4), vget_high_u8(c4)))));
            n += vaddlv_u8(vand_u8(cnt, t));
        }
    }
#endif
    for (; b < width / OSD_BLOCK; b++, p += OSD_BLOCK) {
        uint8_t hi = 0, lo = 255, c = 0;
        for (int x = 0; x < OSD_BLOCK; x++) {
            hi = p[x] > hi ? p[x] : hi;
            lo = p[x] < lo ? p[x] : lo;
            c = (uint8_t)(c + (p[x] >= white));
        }
        text[b] = hi >= white && lo <= black;
        n += text[b] ? c : 0;
    }
    s->white[0][l] = (uint16_t)n;
}

/* Native 2x: scan source pixels directly in 8-px blocks (= 16 doubled output px) without writing s->across */
static void find_text_2x(scaler_t *s, const field_t *f, int l) {
    const uint8_t white = s->osd_white, black = s->osd_black;
    const uint8_t *p = f->y[l];
    uint8_t *text = s->text[l];
    unsigned n = 0;
    int b = 0;
#ifdef __ARM_NEON
    for (; b + 8 <= FIELD_W / (OSD_BLOCK / 2); b += 8, p += 8 * (OSD_BLOCK / 2)) {
        uint8x8_t x[8];
        for (int i = 0; i < 8; i++) x[i] = vld1_u8(p + i * (OSD_BLOCK / 2));
        const uint8x8_t h4 = vpmax_u8(vpmax_u8(vpmax_u8(x[0], x[1]), vpmax_u8(x[2], x[3])),
                                      vpmax_u8(vpmax_u8(x[4], x[5]), vpmax_u8(x[6], x[7])));
        const uint8x8_t l4 = vpmin_u8(vpmin_u8(vpmin_u8(x[0], x[1]), vpmin_u8(x[2], x[3])),
                                      vpmin_u8(vpmin_u8(x[4], x[5]), vpmin_u8(x[6], x[7])));
        const uint8x8_t t = vand_u8(vcge_u8(h4, vdup_n_u8(white)), vcle_u8(l4, vdup_n_u8(black)));
        vst1_u8(text + b, vand_u8(t, vdup_n_u8(1)));
        if (vget_lane_u64(vreinterpret_u64_u8(t), 0)) {
            const uint8x8_t w = vdup_n_u8(white);
            uint8x8_t c[8];
            for (int i = 0; i < 8; i++) c[i] = vcge_u8(x[i], w);
            const uint8x8_t c4 = vpadd_u8(vpadd_u8(vpadd_u8(c[0], c[1]), vpadd_u8(c[2], c[3])),
                                          vpadd_u8(vpadd_u8(c[4], c[5]), vpadd_u8(c[6], c[7])));
            const uint8x8_t cnt = vreinterpret_u8_s8(vneg_s8(vreinterpret_s8_u8(c4)));
            n += 2u * (unsigned)vaddlv_u8(vand_u8(cnt, t));
        }
    }
#endif
    for (; b < FIELD_W / (OSD_BLOCK / 2); b++, p += OSD_BLOCK / 2) {
        uint8_t hi = 0, lo = 255, c = 0;
        for (int x = 0; x < OSD_BLOCK / 2; x++) {
            hi = p[x] > hi ? p[x] : hi;
            lo = p[x] < lo ? p[x] : lo;
            c = (uint8_t)(c + (p[x] >= white));
        }
        text[b] = hi >= white && lo <= black;
        n += text[b] ? 2u * c : 0;
    }
    s->white[0][l] = (uint16_t)n;
}

static void build_taps(scaler_t *s, int h, int out_h);

void picture_begin(scaler_t *s, const field_t *f) {
    if (s->h == f->h && s->lower != f->lower) {
        /* not filled in yet for this field: white[0] is the last field's, white[1] the one's before */
        const uint16_t *up = s->white[s->lower ? 1 : 0], *low = s->white[s->lower ? 0 : 1];
        unsigned same = 0, higher = 0;
        for (int l = 1; l < f->h; l++) {
            same += (unsigned)(low[l] > up[l] ? low[l] - up[l] : up[l] - low[l]);
            higher += (unsigned)(low[l - 1] > up[l] ? low[l - 1] - up[l] : up[l] - low[l - 1]);
        }
        if (higher * 5 < same * 4 && s->osd < OSD_SURE) s->osd++;
        else if (same * 5 < higher * 4 && s->osd > -OSD_SURE) s->osd--;
    }
    memcpy(s->white[1], s->white[0], sizeof s->white[0]);
    memset(s->ring, 0xff, sizeof s->ring);     /* another field */
    if (s->taps_h != f->h || s->taps_out_h != g_height) build_taps(s, f->h, g_height);
    s->h = f->h;
    s->lower = f->lower;
    s->osd_white = OSD_WHITE;
    s->osd_black = OSD_BLACK;
}

/* Field line l across into its place in the ring */
PER_WIDTH void line_across(scaler_t *s, const field_t *f, int l, int width) {
    const int i = l % RING;
    if (width == PIC_WIDE) {
        across3(f->y[l], FIELD_W, s->across[i]);
        for (int p = 0; p < 2; p++) across3(f->c[p][l], FIELD_W / 2, s->across_c[p][i]);
    } else {
        across(f->y[l], FIELD_W, s->across[i], &g_luma, width / GROUP);
        across2(f->c[0][l], f->c[1][l], FIELD_W / 2, s->across_c[0][i], s->across_c[1][i], &g_chroma, width / 2 / GROUP);
    }
    s->ring[i] = (int16_t)l;
}

PER_WIDTH void lines_across(scaler_t *s, const field_t *f, int line0, int line1, int width) {
    for (int l = line0; l < line1;) {
        if (width == PIC_WIDE || l + 1 == line1) {
            line_across(s, f, l, width);
            find_text(s, l, width);
            l++;
            continue;
        }
        across2(f->y[l], f->y[l + 1], FIELD_W, s->across[l % RING], s->across[(l + 1) % RING], &g_luma, width / GROUP);
        for (const int e = l + 2; l < e; l++) {
            const int i = l % RING;
            across2(f->c[0][l], f->c[1][l], FIELD_W / 2, s->across_c[0][i], s->across_c[1][i], &g_chroma, width / 2 / GROUP);
            s->ring[i] = (int16_t)l;
            find_text(s, l, width);
        }
    }
}
ONE_WIDTH void across_43(scaler_t *s, const field_t *f, int line0, int line1) { lines_across(s, f, line0, line1, PIC_W); }
ONE_WIDTH void across_169(scaler_t *s, const field_t *f, int line0, int line1) { lines_across(s, f, line0, line1, PIC_WIDE); }
ONE_WIDTH void across_small(scaler_t *s, const field_t *f, int line0, int line1) { lines_across(s, f, line0, line1, PIC_SMALL_W); }
ONE_WIDTH void across_2x(scaler_t *s, const field_t *f, int line0, int line1) {
    for (int l = line0; l < line1; l++) find_text_2x(s, f, l);
}
void picture_across(scaler_t *s, const field_t *f, int line0, int line1) {
    (g_width == PIC_WIDE ? across_169 : g_width == PIC_2X_W ? across_2x : g_width == PIC_SMALL_W ? across_small : across_43)(s, f, line0, line1);
}

/* Where an output row lies among the field's lines: the two fields sit half a field line apart. */
static double row_pos(int h, int lower, int row, int rows) { return ((row + 0.5) * 2 * h / rows - 0.5 - (lower ? 1 : 0)) / 2; }
#define TEXT_MOVE(lower) ((lower) ? -0.25 : 0.25)       /* text_row */

static row_tap_t row_tap(int h, int lower, int row, int rows, double move) {
    const double pos = row_pos(h, lower, row, rows) + move;
    const int l0 = (int)floor(pos);
    const taps_t t = cubic(pos - l0);
    row_tap_t r = { (int16_t)l0, { t.w[0], t.w[1], t.w[2], t.w[3] } };
    return r;
}

/* The rows' filters depend only on the field's height, the picture's height and which field it is */
static void build_taps(scaler_t *s, int h, int out_h) {
    for (int lower = 0; lower < 2; lower++) {
        for (int row = 0; row < out_h; row++) {
            s->luma[lower][row] = row_tap(h, lower, row, out_h, 0);
            s->text_taps[lower][row] = row_tap(h, lower, row, out_h, TEXT_MOVE(lower));
        }
        for (int row = 0; row < out_h / 2; row++) s->chroma[lower][row] = row_tap(h, lower, row, out_h / 2, 0);
        for (int from = 0; from < out_h; from += 2)     /* two rows share one of the colours; the second needs the later line */
            for (int osd = 0; osd < 2; osd++) {
                const double y = row_pos(h, lower, from + 1, out_h), c = row_pos(h, lower, from / 2, out_h / 2);
                const double p = fmax(osd ? fmax(y, y + TEXT_MOVE(lower)) : y, c);
                s->need[lower][osd][from / 2] = (int16_t)((int)floor(p) + 2);  /* the lowest of the filter's four lines */
            }
    }
    s->taps_h = h;
    s->taps_out_h = out_h;
}

int picture_ready(const scaler_t *s, const field_t *f, int from, int lines) {
    const int out_h = s->taps_out_h;
    if (lines >= f->h) return out_h;
    const int16_t *need = s->need[f->lower != 0][s->osd > 0];
    for (; from < out_h; from += 2)
        if (need[from / 2] >= lines) break;
    return from;
}

PER_WIDTH taps_t row_taps(const field_t *f, const row_tap_t *t, const uint8_t *plane, const uint8_t *r[4], int *line, int width) {
    const int l0 = t->line;
    if (line) *line = l0;
    for (int j = 0; j < 4; j++) {
        int l = l0 - 1 + j;
        r[j] = plane + (size_t)(l < 0 ? 0 : l >= f->h ? f->h - 1 : l) * width;
    }
    taps_t k = { { t->w[0], t->w[1], t->w[2], t->w[3] } };
    return k;
}

/* The same from the ring: plane 0 Y, 1 Cb, 2 Cr. ring_lines() has made sure the lines are there. */
PER_WIDTH taps_t ring_taps(const scaler_t *s, const field_t *f, const row_tap_t *t, int plane, const uint8_t *r[4], int *line) {
    const int l0 = t->line;
    if (line) *line = l0;
    for (int j = 0; j < 4; j++) {
        const int l = l0 - 1 + j < 0 ? 0 : l0 - 1 + j >= f->h ? f->h - 1 : l0 - 1 + j;
        r[j] = plane ? s->across_c[plane - 1][l % RING] : s->across[l % RING];
    }
    taps_t k = { { t->w[0], t->w[1], t->w[2], t->w[3] } };
    return k;
}

/* The lines rows [row0, row1) need, made again if they are not in the ring any more (a chunk of more than RING - 3 lines
 * across, or rows that wait for many lines). Before the loops over the rows: a call there would cost them registers. */
#define PIECE_ROWS 32                   /* at most 13 lines (PAL: 8.5 lines, the filter's 3 more, the text's 1) */
#define PIECE_ROWS_SMALL 24             /* its rows are further apart in the field */
_Static_assert(PIECE_ROWS * FIELD_H / PIC_H + 5 <= RING, "the ring holds a piece's lines");
_Static_assert(PIECE_ROWS_SMALL * FIELD_H / PIC_SMALL_H + 5 <= RING, "the ring holds a piece's lines in Small");
static __attribute__((noinline)) void ring_lines(scaler_t *s, const field_t *f, int row0, int row1, int width) {
    const int lower = f->lower != 0, text = s->osd > 0;
    int lo = s->luma[lower][row0].line, hi = s->luma[lower][row1 - 1].line;
    if (s->chroma[lower][row0 / 2].line < lo) lo = s->chroma[lower][row0 / 2].line;
    if (s->chroma[lower][(row1 - 1) / 2].line > hi) hi = s->chroma[lower][(row1 - 1) / 2].line;
    if (text && s->text_taps[lower][row0].line < lo) lo = s->text_taps[lower][row0].line;
    if (text && s->text_taps[lower][row1 - 1].line > hi) hi = s->text_taps[lower][row1 - 1].line;
    lo = lo - 1 < 0 ? 0 : lo - 1;
    hi = hi + 2 >= f->h ? f->h - 1 : hi + 2;
    for (int l = lo; l <= hi; l++)
        if (s->ring[l % RING] != l) {
            if (width == PIC_WIDE) line_across(s, f, l, PIC_WIDE);
            else if (width == PIC_SMALL_W) line_across(s, f, l, PIC_SMALL_W);
            else line_across(s, f, l, PIC_W);
        }
}

#ifdef __ARM_NEON
static inline uint8x16_t down16(const uint8_t *const r[4], int x, const vtaps_t *t) {
    return filter16(vld1q_u8(r[0] + x), vld1q_u8(r[1] + x), vld1q_u8(r[2] + x), vld1q_u8(r[3] + x), t);
}
/* k rows from the same four lines (3.75 or 4.5 rows a line): the lines are loaded once for all of them */
static inline __attribute__((always_inline)) void down_rows(const uint8_t *const r[4], const vtaps_t *v, uint8_t *const *o, int k, int width) {
    for (int x = 0; x < width; x += 16) {
        const uint8x16_t a = vld1q_u8(r[0] + x), b = vld1q_u8(r[1] + x), c = vld1q_u8(r[2] + x), d = vld1q_u8(r[3] + x);
#ifdef __clang__
#pragma clang loop unroll(full)
#endif
        for (int j = 0; j < k; j++) vst1q_u8(o[j] + x, filter16(a, b, c, d, &v[j]));
    }
}
static inline __attribute__((always_inline)) void down_rows_uv(const uint8_t *const r[4], const uint8_t *const q[4], const vtaps_t *v,
                                                                uint8_t *const *o, int k, int width) {
    for (int x = 0; x < width / 2; x += 16) {
        const uint8x16_t a = vld1q_u8(r[0] + x), b = vld1q_u8(r[1] + x), c = vld1q_u8(r[2] + x), d = vld1q_u8(r[3] + x);
        const uint8x16_t e = vld1q_u8(q[0] + x), g = vld1q_u8(q[1] + x), h = vld1q_u8(q[2] + x), i = vld1q_u8(q[3] + x);
#ifdef __clang__
#pragma clang loop unroll(full)
#endif
        for (int j = 0; j < k; j++) {
            const uint8x16x2_t z = { { filter16(a, b, c, d, &v[j]), filter16(e, g, h, i, &v[j]) } };
            vst2q_u8(o[j] + 2 * x, z);
        }
    }
}
static inline __attribute__((always_inline)) void down_rows_2x(const uint8_t *const r[4], const vtaps_t *v, uint8_t *const *o, int k) {
    for (int x = 0; x < FIELD_W; x += 16) {
        const uint8x16_t a = vld1q_u8(r[0] + x), b = vld1q_u8(r[1] + x), c = vld1q_u8(r[2] + x), d = vld1q_u8(r[3] + x);
#ifdef __clang__
#pragma clang loop unroll(full)
#endif
        for (int j = 0; j < k; j++) {
            const uint8x16_t y = filter16(a, b, c, d, &v[j]);
            const uint8x16x2_t z = { { y, y } };
            vst2q_u8(o[j] + 2 * x, z);
        }
    }
}
static inline __attribute__((always_inline)) void down_rows_uv_2x(const uint8_t *const r[4], const uint8_t *const q[4], const vtaps_t *v,
                                                                   uint8_t *const *o, int k) {
    for (int x = 0; x < FIELD_W / 2; x += 16) {
        const uint8x16_t a = vld1q_u8(r[0] + x), b = vld1q_u8(r[1] + x), c = vld1q_u8(r[2] + x), d = vld1q_u8(r[3] + x);
        const uint8x16_t e = vld1q_u8(q[0] + x), g = vld1q_u8(q[1] + x), h = vld1q_u8(q[2] + x), i = vld1q_u8(q[3] + x);
#ifdef __clang__
#pragma clang loop unroll(full)
#endif
        for (int j = 0; j < k; j++) {
            const uint8x16_t cb = filter16(a, b, c, d, &v[j]), cr = filter16(e, g, h, i, &v[j]);
            const uint16x8_t p0 = vreinterpretq_u16_u8(vzip1q_u8(cb, cr));
            const uint16x8_t p1 = vreinterpretq_u16_u8(vzip2q_u8(cb, cr));
            const uint16x8x2_t z0 = { { p0, p0 } }, z1 = { { p1, p1 } };
            vst2q_u16((uint16_t *)(void *)(o[j] + 4 * x), z0);
            vst2q_u16((uint16_t *)(void *)(o[j] + 4 * x + 32), z1);
        }
    }
}
#endif

/* The blocks with text near a field line, and the row's blocks among them once more, with a whole line between the
 * fields instead of half a one: a quarter up in one and down in the other, so that the text stays where it is on
 * average. */
typedef struct { int line, n; uint16_t x[PIC_WIDE / OSD_BLOCK]; } text_blocks_t;

PER_WIDTH void text_blocks(const scaler_t *s, const field_t *f, int line, text_blocks_t *t, int width) {
    const int N = width / OSD_BLOCK;
    uint8_t near[PIC_WIDE / OSD_BLOCK + 4] = { 0 };     /* with a margin, for the black edge: two blocks in 16:9, they are narrower */
    for (int l = line - 1 < 0 ? 0 : line - 1; l <= line + 2 && l < f->h; l++)
        for (int b = 0; b < N; b++) near[b + 2] |= s->text[l][b];
    t->line = line;
    t->n = 0;
    for (int b = 0; b < N; b++)
        if (near[b + 1] | near[b + 2] | near[b + 3] | (width == PIC_WIDE ? near[b] | near[b + 4] : 0)) t->x[t->n++] = (uint16_t)(b * OSD_BLOCK);
}

static inline void text_row(const scaler_t *s, const field_t *f, int row, const text_blocks_t *t, uint8_t *o) {
    const uint8_t *q[4];
    const taps_t k = ring_taps(s, f, &s->text_taps[f->lower != 0][row], 0, q, NULL);
#ifdef __ARM_NEON
    const vtaps_t v = vtaps(k);
#endif
    for (int i = 0; i < t->n; i++) {
        const int x = t->x[i];
#ifdef __ARM_NEON
        vst1q_u8(o + x, down16(q, x, &v));
#else
        for (int j = x; j < x + OSD_BLOCK; j++) o[j] = tap4(q[0][j], q[1][j], q[2][j], q[3][j], k.w);
#endif
    }
}

static void text_row_2x(const scaler_t *s, const field_t *f, int row, const text_blocks_t *t, uint8_t *o) {
    const uint8_t *q[4];
    const taps_t k = row_taps(f, &s->text_taps[f->lower != 0][row], f->y[0], q, NULL, FIELD_W);
#ifdef __ARM_NEON
    const vtaps_t v = vtaps(k);
#endif
    for (int i = 0; i < t->n; i++) {
        const int x = t->x[i], sx = x / 2;
#ifdef __ARM_NEON
        const uint8x8_t y = filter8(vld1_u8(q[0] + sx), vld1_u8(q[1] + sx), vld1_u8(q[2] + sx), vld1_u8(q[3] + sx), &v);
        const uint8x8x2_t z = { { y, y } };
        vst2_u8(o + x, z);
#else
        for (int j = 0; j < OSD_BLOCK / 2; j++) o[x + 2 * j] = o[x + 2 * j + 1] = tap4(q[0][sx + j], q[1][sx + j], q[2][sx + j], q[3][sx + j], k.w);
#endif
    }
}

#define ROWS_MAX 3                      /* that share their lines, at a time: 16 taps and 4 lines would not fit in the registers */
PER_WIDTH void rows_down(const scaler_t *s, const field_t *f, uint8_t *y, uint8_t *uv, int stride, int row0, int row1, int width) {
    const uint8_t *r[4], *q[4];
    text_blocks_t text = { .line = -FIELD_H };
    const int lower = f->lower != 0;
    for (int row = row0, k; row < row1; row += k) {
        const row_tap_t *rt = &s->luma[lower][row];
        for (k = 1; k < ROWS_MAX && row + k < row1 && rt[k].line == rt[0].line; k++) {}
        int line;
        taps_t t[ROWS_MAX];
        uint8_t *o[ROWS_MAX];
        for (int j = 0; j < k; j++) {
            t[j] = ring_taps(s, f, &rt[j], 0, r, &line);
            o[j] = y + (size_t)(row + j) * stride;
        }
#ifdef __ARM_NEON
        vtaps_t v[ROWS_MAX];
        for (int j = 0; j < k; j++) v[j] = vtaps(t[j]);
        switch (k) {
        case 1: down_rows(r, v, o, 1, width); break;
        case 2: down_rows(r, v, o, 2, width); break;
        default: down_rows(r, v, o, 3, width); break;
        }
#else
        for (int j = 0; j < k; j++)
            for (int x = 0; x < width; x++) o[j][x] = tap4(r[0][x], r[1][x], r[2][x], r[3][x], t[j].w);
#endif
        if (s->osd <= 0) continue;
        if (text.line != line) text_blocks(s, f, line, &text, width);
        if (text.n)
            for (int j = 0; j < k; j++) text_row(s, f, row + j, &text, o[j]);
    }
    for (int row = row0 / 2, k; row < row1 / 2; row += k) {
        const row_tap_t *rt = &s->chroma[lower][row];
        for (k = 1; k < 2 && row + k < row1 / 2 && rt[k].line == rt[0].line; k++) {}
        taps_t t[2];
        uint8_t *o[2];
        for (int j = 0; j < k; j++) {
            t[j] = ring_taps(s, f, &rt[j], 1, r, NULL);
            ring_taps(s, f, &rt[j], 2, q, NULL);
            o[j] = uv + (size_t)(row + j) * stride;
        }
#ifdef __ARM_NEON
        vtaps_t v[2];
        for (int j = 0; j < k; j++) v[j] = vtaps(t[j]);
        switch (k) {
        case 1: down_rows_uv(r, q, v, o, 1, width); break;
        default: down_rows_uv(r, q, v, o, 2, width); break;
        }
#else
        for (int j = 0; j < k; j++)
            for (int x = 0; x < width / 2; x++) {
                o[j][2 * x]     = tap4(r[0][x], r[1][x], r[2][x], r[3][x], t[j].w);
                o[j][2 * x + 1] = tap4(q[0][x], q[1][x], q[2][x], q[3][x], t[j].w);
            }
#endif
    }
}

PER_WIDTH void pieces_down(scaler_t *s, const field_t *f, uint8_t *y, uint8_t *uv, int stride, int row0, int row1, int width) {
    const int piece = width == PIC_SMALL_W ? PIECE_ROWS_SMALL : PIECE_ROWS;
    for (int a = row0, b; a < row1; a = b) {
        b = a + piece < row1 ? a + piece : row1;
        ring_lines(s, f, a, b, width);
        rows_down(s, f, y, uv, stride, a, b, width);
    }
}
ONE_WIDTH void down_43(scaler_t *s, const field_t *f, uint8_t *y, uint8_t *uv, int stride, int row0, int row1) {
    pieces_down(s, f, y, uv, stride, row0, row1, PIC_W);
}
ONE_WIDTH void down_169(scaler_t *s, const field_t *f, uint8_t *y, uint8_t *uv, int stride, int row0, int row1) {
    pieces_down(s, f, y, uv, stride, row0, row1, PIC_WIDE);
}
ONE_WIDTH void down_small(scaler_t *s, const field_t *f, uint8_t *y, uint8_t *uv, int stride, int row0, int row1) {
    pieces_down(s, f, y, uv, stride, row0, row1, PIC_SMALL_W);
}
ONE_WIDTH void down_2x(scaler_t *s, const field_t *f, uint8_t *y, uint8_t *uv, int stride, int row0, int row1) {
#define ROWS_MAX_2X 4
    const uint8_t *r[4], *q[4];
    text_blocks_t text = { .line = -FIELD_H };
    const int lower = f->lower != 0;
    for (int row = row0, k; row < row1; row += k) {
        const row_tap_t *rt = &s->luma[lower][row];
        for (k = 1; k < ROWS_MAX_2X && row + k < row1 && rt[k].line == rt[0].line; k++) {}
        int line;
        taps_t t[ROWS_MAX_2X];
        uint8_t *o[ROWS_MAX_2X];
        for (int j = 0; j < k; j++) {
            t[j] = row_taps(f, &rt[j], f->y[0], r, &line, FIELD_W);
            o[j] = y + (size_t)(row + j) * stride;
        }
#ifdef __ARM_NEON
        vtaps_t v[ROWS_MAX_2X];
        for (int j = 0; j < k; j++) v[j] = vtaps(t[j]);
        switch (k) {
        case 1: down_rows_2x(r, v, o, 1); break;
        case 2: down_rows_2x(r, v, o, 2); break;
        case 3: down_rows_2x(r, v, o, 3); break;
        default: down_rows_2x(r, v, o, 4); break;
        }
#else
        for (int j = 0; j < k; j++)
            for (int x = 0; x < FIELD_W; x++) o[j][2 * x] = o[j][2 * x + 1] = tap4(r[0][x], r[1][x], r[2][x], r[3][x], t[j].w);
#endif
        if (s->osd <= 0) continue;
        if (text.line != line) text_blocks(s, f, line, &text, PIC_2X_W);
        if (text.n)
            for (int j = 0; j < k; j++) text_row_2x(s, f, row + j, &text, o[j]);
    }
    for (int row = row0 / 2, k; row < row1 / 2; row += k) {
        const row_tap_t *rt = &s->chroma[lower][row];
        for (k = 1; k < 2 && row + k < row1 / 2 && rt[k].line == rt[0].line; k++) {}
        taps_t t[2];
        uint8_t *o[2];
        for (int j = 0; j < k; j++) {
            t[j] = row_taps(f, &rt[j], f->c[0][0], r, NULL, FIELD_W / 2);
            row_taps(f, &rt[j], f->c[1][0], q, NULL, FIELD_W / 2);
            o[j] = uv + (size_t)(row + j) * stride;
        }
#ifdef __ARM_NEON
        vtaps_t v[2];
        for (int j = 0; j < k; j++) v[j] = vtaps(t[j]);
        switch (k) {
        case 1: down_rows_uv_2x(r, q, v, o, 1); break;
        default: down_rows_uv_2x(r, q, v, o, 2); break;
        }
#else
        for (int j = 0; j < k; j++)
            for (int x = 0; x < FIELD_W / 2; x++) {
                const uint8_t cb = tap4(r[0][x], r[1][x], r[2][x], r[3][x], t[j].w);
                const uint8_t cr = tap4(q[0][x], q[1][x], q[2][x], q[3][x], t[j].w);
                o[j][4 * x] = o[j][4 * x + 2] = cb;
                o[j][4 * x + 1] = o[j][4 * x + 3] = cr;
            }
#endif
    }
#undef ROWS_MAX_2X
}
void picture_down(scaler_t *s, const field_t *f, uint8_t *y, uint8_t *uv, int stride, int row0, int row1) {
    (g_width == PIC_WIDE ? down_169 : g_width == PIC_2X_W ? down_2x : g_width == PIC_SMALL_W ? down_small : down_43)(s, f, y, uv, stride, row0, row1);
}

/* Full-range RGB to Rec.709 video range. */
void field_lines_from_argb(field_t *f, const uint32_t *argb, int line0, int line1) {
    for (int l = line0; l < line1; l++) {
        const uint8_t *p = (const uint8_t *)(argb + (size_t)l * FIELD_W);       /* B G R A */
        uint8_t *y = f->y[l], *cb = f->c[0][l], *cr = f->c[1][l];
        int x = 0;
#ifdef __ARM_NEON
        for (; x < FIELD_W; x += 16) {
            const uint8x16x4_t v = vld4q_u8(p + 4 * x);
            const uint8x16_t b = v.val[0], g = v.val[1], r = v.val[2];
            uint16x8_t lo = vmull_u8(vget_low_u8(r), vdup_n_u8(47)), hi = vmull_high_u8(r, vdupq_n_u8(47));
            lo = vmlal_u8(lo, vget_low_u8(g), vdup_n_u8(157)); hi = vmlal_high_u8(hi, g, vdupq_n_u8(157));
            lo = vmlal_u8(lo, vget_low_u8(b), vdup_n_u8(16));  hi = vmlal_high_u8(hi, b, vdupq_n_u8(16));
            vst1q_u8(y + x, vaddq_u8(vrshrn_high_n_u16(vrshrn_n_u16(lo, 8), hi, 8), vdupq_n_u8(16)));
            /* pairs averaged; 112 * 255 fits 16 bits signed */
            const int16x8_t b2 = vreinterpretq_s16_u16(vrshrq_n_u16(vpaddlq_u8(b), 1));
            const int16x8_t g2 = vreinterpretq_s16_u16(vrshrq_n_u16(vpaddlq_u8(g), 1));
            const int16x8_t r2 = vreinterpretq_s16_u16(vrshrq_n_u16(vpaddlq_u8(r), 1));
            const int16x8_t u = vmlaq_n_s16(vmlaq_n_s16(vmulq_n_s16(b2, 112), g2, -86), r2, -26);
            const int16x8_t w = vmlaq_n_s16(vmlaq_n_s16(vmulq_n_s16(r2, 112), g2, -102), b2, -10);
            vst1_u8(cb + x / 2, vreinterpret_u8_s8(veor_s8(vrshrn_n_s16(u, 8), vdup_n_s8(-128))));
            vst1_u8(cr + x / 2, vreinterpret_u8_s8(veor_s8(vrshrn_n_s16(w, 8), vdup_n_s8(-128))));
        }
#endif
        for (; x < FIELD_W; x += 2) {
            const uint8_t *a = p + 4 * x, *e = a + 4;
            y[x]     = (uint8_t)(16 + ((47 * a[2] + 157 * a[1] + 16 * a[0] + 128) >> 8));
            y[x + 1] = (uint8_t)(16 + ((47 * e[2] + 157 * e[1] + 16 * e[0] + 128) >> 8));
            int b = (a[0] + e[0] + 1) >> 1, g = (a[1] + e[1] + 1) >> 1, r = (a[2] + e[2] + 1) >> 1;
            cb[x / 2] = (uint8_t)(128 + ((112 * b - 86 * g - 26 * r + 128) >> 8));
            cr[x / 2] = (uint8_t)(128 + ((112 * r - 102 * g - 10 * b + 128) >> 8));
        }
    }
}

/* tone_luma and tone_chroma over a line, eight pixels at a time in 16 bits: y c and all of the luma's sum stay under
 * 65536. The compiler's own vectors, so that a PC runs the same code (test/tone_test.c: every set and level) */
typedef uint8_t u8x8 __attribute__((vector_size(8)));
typedef int8_t s8x8 __attribute__((vector_size(8)));
typedef uint16_t u16x8 __attribute__((vector_size(16)));
typedef int16_t s16x8 __attribute__((vector_size(16)));
_Static_assert(FIELD_W / 2 % 8 == 0, "tone");
static void tone_line(uint8_t *y, int n, int gain, int k) {
    const u16x8 c = (u16x8){ 0 } + (uint16_t)gain, add = (u16x8){ 0 } + (uint16_t)k, least = (u16x8){ 0 } + (uint16_t)(k < 0 ? -k : 0), top = (u16x8){ 0 } + 255;
    for (int x = 0; x < n; x += 8) {
        u8x8 p;
        memcpy(&p, y + x, 8);
        u16x8 v = __builtin_convertvector(p, u16x8) * c;
        const u16x8 over = (u16x8)(v > least);
        v = (((v & over) | (least & ~over)) + add) >> 7;
        const u16x8 high = (u16x8)(v > top);
        p = __builtin_convertvector((v & ~high) | (top & high), u8x8);
        memcpy(y + x, &p, 8);
    }
}
static void tone_colour(uint8_t *c, int n, int gain) {
    const s16x8 g = (s16x8){ 0 } + (int16_t)gain, low = (s16x8){ 0 } - 128, top = (s16x8){ 0 } + 127;
    const u8x8 mid = (u8x8){ 0 } + 128;
    for (int x = 0; x < n; x += 8) {
        u8x8 p;
        memcpy(&p, c + x, 8);
        s16x8 v = (__builtin_convertvector((s8x8)(p ^ mid), s16x8) * g + 32) >> 6;
        const s16x8 under = (s16x8)(v < low), over = (s16x8)(v > top);
        v = (v & ~(under | over)) | (low & under) | (top & over);
        p = (u8x8)__builtin_convertvector(v, s8x8) ^ mid;
        memcpy(c + x, &p, 8);
    }
}

void field_tone(scaler_t *s, const tone_t *t, field_t *f, int line0, int line1) {
    if (!t->on) return;
    s->osd_white = tone_luma(t, OSD_WHITE);
    s->osd_black = tone_luma(t, OSD_BLACK);
    for (int l = line0; l < line1; l++) {
        if (t->c != 128 || t->k != 64) tone_line(f->y[l], FIELD_W, t->c, t->k);
        if (t->s != 64) for (int p = 0; p < 2; p++) tone_colour(f->c[p][l], FIELD_W / 2, t->s);
    }
}

static int vote(int v, int up) { v += up ? 1 : -1; return v > 12 ? 12 : v < -12 ? -12 : v; }

int parity_next(parity_t *p, float frac) {
    /* The decoder reports the sync once it has lasted 13.5 of a line's 64 us: 0.21 of a line when
     * it began with the line, 0.71 when in its middle. The beam is then half a line further up. */
    const int lower = frac < 0.46f || frac > 0.96f;
    const int odd = p->n++ & 1;
    p->alternating = vote(p->alternating, lower ^ odd);
    p->constant = vote(p->constant, lower);
    const int a = p->alternating < 0 ? -p->alternating : p->alternating;
    const int c = p->constant < 0 ? -p->constant : p->constant;
    return a >= c ? (p->alternating > 0) ^ odd : p->constant > 0;
}

/* ---- grain ---- */
#define CALM_REACH 12           /* mean difference over 5 pixels from which on nothing is mixed, with a clean picture */
#define CALM_REACH_MAX 40       /* ... and at most, with a noisy one */
#define CALM_MAX   128          /* of 256: the most that comes from the frame before (main's 160 trailed on real motion) */
#define CALM_NOISE 95           /* reach = noise x 0.95 (the tip's 4-sample noise x 1.9, the picture's, x 0.5): what
                                 * still moves at a weak signal is not mixed away; more left trails (offline, 2026-12-15) */

/* Mixes the line with what was shown of it a frame ago, the more the more alike over 5 pixels. reach8: 8 x the
 * mean difference from which on nothing is mixed; the weight rises to CALM_MAX in the same share of it at every reach,
 * so a noisier picture mixes the same differences relative to its noise. */
static void calm(uint8_t *p, uint8_t *old, int n, int reach8) {
    int x = 0;
    const int slope = (CALM_REACH * 8 * 4 * 128) / reach8;     /* w << 7 per unit of reach8 - m; reach8 * slope <= 49152 */
#ifdef __ARM_NEON
    /* The differences stay in registers, a window over 32 pixels and a vector either side, the edge ones repeated
     * (n is a multiple of 32: two halves to overlap, and no register moves between steps). (e w + 128) >> 8 is SQRDMULH
     * by w << 7: exact, as w << 7 <= CALM_MAX << 7 fits. */
    const uint16x8_t reach = vdupq_n_u16((uint16_t)reach8), top = vdupq_n_u16(CALM_MAX << 7), sl = vdupq_n_u16((uint16_t)slope);
    const uint8_t *p16 = hide(p + 16), *o16 = hide(old + 16);
    uint8x16_t pv = vld1q_u8(p), ov = vld1q_u8(old);
    int16x8_t c0 = vreinterpretq_s16_u16(vsubl_u8(vget_low_u8(ov), vget_low_u8(pv)));
    int16x8_t c1 = vreinterpretq_s16_u16(vsubl_high_u8(ov, pv));
    int16x8_t l = vdupq_laneq_s16(c0, 0);
#define CALM8(l, c, r, pb, out) do { \
        const int16x8_t m_ = vabsq_s16(vaddq_s16(vshlq_n_s16(vaddq_s16(c, vaddq_s16(vextq_s16(l, c, 7), vextq_s16(c, r, 1))), 1), \
                                                 vaddq_s16(vextq_s16(l, c, 6), vextq_s16(c, r, 2)))); \
        const uint16x8_t w_ = vminq_u16(vmulq_u16(vqsubq_u16(reach, vreinterpretq_u16_s16(m_)), sl), top); \
        out = vaddw_u8(vreinterpretq_u16_s16(vqrdmulhq_s16(c, vreinterpretq_s16_u16(w_))), pb); } while (0)
    for (;; x += 32) {
        const uint8x16_t pb = vld1q_u8(p16 + x), ob = vld1q_u8(o16 + x);
        const int16x8_t d0 = vreinterpretq_s16_u16(vsubl_u8(vget_low_u8(ob), vget_low_u8(pb)));
        const int16x8_t d1 = vreinterpretq_s16_u16(vsubl_high_u8(ob, pb));
        int16x8_t r0, r1;
        uint8x16_t pn = pv;
        const int last = x + 32 >= n;
        if (!last) {
            const uint8x16_t on = vld1q_u8(old + x + 32);
            pn = vld1q_u8(p + x + 32);
            r0 = vreinterpretq_s16_u16(vsubl_u8(vget_low_u8(on), vget_low_u8(pn)));
            r1 = vreinterpretq_s16_u16(vsubl_high_u8(on, pn));
        } else r0 = r1 = vdupq_laneq_s16(d1, 7);
        uint16x8_t o0, o1, o2, o3;
        CALM8(l, c0, c1, vget_low_u8(pv), o0);
        CALM8(c0, c1, d0, vget_high_u8(pv), o1);
        CALM8(c1, d0, d1, vget_low_u8(pb), o2);
        CALM8(d0, d1, r0, vget_high_u8(pb), o3);
        const uint8x16_t oa = vqmovun_high_s16(vqmovun_s16(vreinterpretq_s16_u16(o0)), vreinterpretq_s16_u16(o1));
        const uint8x16_t oz = vqmovun_high_s16(vqmovun_s16(vreinterpretq_s16_u16(o2)), vreinterpretq_s16_u16(o3));
        vst1q_u8(p + x, oa); vst1q_u8(p + x + 16, oz);
        vst1q_u8(old + x, oa); vst1q_u8(old + x + 16, oz);
        if (last) break;
        l = d1; c0 = r0; c1 = r1; pv = pn;
    }
#undef CALM8
#else
    int16_t d[FIELD_W + 16];
    int16_t *e = d + 8;
    for (int i = 0; i < n; i++) e[i] = (int16_t)(old[i] - p[i]);
    for (int i = 1; i <= 8; i++) { e[-i] = e[0]; e[n - 1 + i] = e[n - 1]; }
    for (; x < n; x++) {
        int m = 2 * e[x] + 2 * (e[x - 1] + e[x + 1]) + e[x - 2] + e[x + 2];         /* 8 x the mean */
        m = m < 0 ? -m : m;
        int w = m < reach8 ? (reach8 - m) * slope : 0;
        w = w > CALM_MAX << 7 ? CALM_MAX << 7 : w;
        /* as SQRDMULH: (2 e w + 2^15) >> 16 */
        p[x] = old[x] = (uint8_t)(p[x] + ((2 * e[x] * w + 32768) >> 16));
    }
#endif
}

/* ---- sparks ----
 * A click (the phase turning a whole turn within a few samples) leaves a dot 2-3 pixels wide, mostly dark on bright
 * parts. Where the decoder marked a step over a quarter turn and the pixel lies more than SPARK_T outside all four
 * neighbours that need no later line (the line above as decoded, the last field's two lines around it, this line a
 * frame ago), it takes the middle of them. A mark the last field of this parity had at the same place is a white
 * stroke of a far-deviating VTX, not a click, and a line mostly marked is snow: both are left alone. */
#define SPARK_T 20
#define SPARK_LINE_MOST 25      /* % of a line's pixels marked */
static inline int mn(int a, int b) { return a < b ? a : b; }
static inline int mx(int a, int b) { return a > b ? a : b; }
static void spark_line(calm_t *m, field_t *f, int k, int l) {
    const uint8_t *mk = f->click[l], *was = m->click[k][l];
    int marked = 0;
    for (int b = 0; b < FIELD_W / 8; b++) marked += __builtin_popcount(mk[b]);
    if (!marked || marked * 100 > FIELD_W * SPARK_LINE_MOST || l == 0 || l + 1 >= f->h || m->seen[0] < 2 || m->seen[1] < 2) return;
    const uint8_t *a = m->above, *p = m->y[k][l], *u = m->y[!k][k ? l : l - 1], *dn = m->y[!k][k ? l + 1 : l];
    uint8_t *y = f->y[l];
    for (int b = 0; b < FIELD_W / 8; b++) {
        const unsigned bits = mk[b] & ~was[b];
        if (!bits) continue;
        for (int j = 0; j < 8; j++) if (bits >> j & 1) {
            const int x = 8 * b + j, A = a[x], P = p[x], U = u[x], D = dn[x], V = y[x];
            if (V <= mx(mx(A, P), mx(U, D)) + SPARK_T && V >= mn(mn(A, P), mn(U, D)) - SPARK_T) continue;
            y[x] = (uint8_t)((mx(mn(A, P), mn(U, D)) + mn(mx(A, P), mx(U, D)) + 1) >> 1);
            if (x & 1) continue;
            /* the colour the same way, if it stands out too. The line before's is the one kept of it: the field's own is the
             * same, but may have been through field_tone by now */
            for (int c = 0; c < 2; c++) {
                const int cx = x >> 1, cA = m->c[k][c][l - 1][cx], cP = m->c[k][c][l][cx], cU = m->c[!k][c][k ? l : l - 1][cx], cD = m->c[!k][c][k ? l + 1 : l][cx], cV = f->c[c][l][cx];
                if (cV > mx(mx(cA, cP), mx(cU, cD)) + SPARK_T / 2 || cV < mn(mn(cA, cP), mn(cU, cD)) - SPARK_T / 2)
                    f->c[c][l][cx] = (uint8_t)((mx(mn(cA, cP), mn(cU, cD)) + mn(mx(cA, cP), mx(cU, cD)) + 1) >> 1);
            }
        }
    }
}

/* ---- colour of a weak signal ----
 * Cored field by field, before it was averaged, faint colour went with the noise: under -85 dBm 1/8 of the colour was left.
 * So the decoder leaves it in, here it is mixed with the frame before, up to 3/4 of it, and what is then still as faint as
 * the noise is taken out: little where the mixing was full, as much as the decoder did where something moves. Both by how
 * far the mean difference over 17 pixels (Cb and Cr, the larger) is from the noise. (Averaging first is what fpvDROID's
 * colour does, by Auburn; this is another, simpler filter.) */
#define COLOUR_KEEP 24576       /* 3/4, Q15 */
enum { COLOUR_MIXED, COLOUR_ALONE };       /* with the frame before; the new line only */
static uint8_t g_recip[64];     /* by strength / 2: 1020 / strength */
static void calm_colour(uint8_t *u, uint8_t *v, uint8_t *ou, uint8_t *ov, uint8_t *attenuation, int spread, int core, int mode) {
    enum { N = FIELD_W / 2, E = 16 };
    /* 1.2 x 0.7 x the noise that mixing 3/4 leaves (0.38), in 1/16 codes; 1.05 x core */
    const int lo = spread * 81 >> 6, hi = core * 269 >> 4, far = 17 * spread, k = 32768 / far;
    int16_t d[2][E + N + E], s[2][E + N + E];
    if (!g_recip[63]) for (int i = 63; i >= 0; i--) g_recip[i] = (uint8_t)(i < 2 ? 255 : 1020 / (2 * i + 1));
    if (mode == COLOUR_ALONE) { memcpy(ou, u, N); memcpy(ov, v, N); }
    uint8_t *px[2] = { u, v }, *old[2] = { ou, ov };
    for (int p = 0; p < 2; p++) {
        int16_t *e = d[p] + E, *t = s[p];
        for (int x = 0; x < N; x++) e[x] = (int16_t)(old[p][x] - px[p][x]);
        for (int x = 0; x < E; x++) { d[p][x] = e[0]; e[N + x] = e[N - 1]; }
        /* sums of 2, 4, 8 and 16 to the right, each from the one before, and the 17th (the compiler makes vectors of it) */
        for (int x = 0; x < N + 2 * E - 1; x++) t[x] = (int16_t)(d[p][x] + d[p][x + 1]);
        for (int x = 0; x < N + 2 * E - 3; x++) t[x] = (int16_t)(t[x] + t[x + 2]);
        for (int x = 0; x < N + 2 * E - 7; x++) t[x] = (int16_t)(t[x] + t[x + 4]);
        for (int x = E - 8; x < N + E - 8; x++) t[x] = (int16_t)(t[x] + t[x + 8] + d[p][x + 16]);
    }
    int x = 0;
#ifdef __ARM_NEON
    const uint16x8_t lim = vdupq_n_u16((uint16_t)far);
    const uint8x16x4_t recip = vld1q_u8_x4(g_recip);
    const uint8x8_t half = vdup_n_u8(128);
    for (; x < N; x += 16) {
        uint8x8_t c_[2], su[2], sv[2];
        int16x8_t a[2][2];
        for (int j = 0; j < 2; j++) {
            const int i = x + 8 * j;
            const uint16x8_t m = vreinterpretq_u16_s16(vmaxq_s16(vabsq_s16(vld1q_s16(s[0] + E - 8 + i)), vabsq_s16(vld1q_s16(s[1] + E - 8 + i))));
            uint16x8_t w = vmulq_n_u16(vsubq_u16(lim, vminq_u16(m, lim)), (uint16_t)k);        /* 0 .. 32768 */
            if (mode == COLOUR_ALONE) w = vdupq_n_u16(0);
            const int16x8_t q = vreinterpretq_s16_u16(vminq_u16(w, vdupq_n_u16(32767))), by = vqrdmulhq_n_s16(q, COLOUR_KEEP);
            const uint8x8_t un = vqmovun_s16(vreinterpretq_s16_u16(vaddw_u8(vreinterpretq_u16_s16(vqrdmulhq_s16(vld1q_s16(d[0] + E + i), by)), vld1_u8(u + i))));
            const uint8x8_t vn = vqmovun_s16(vreinterpretq_s16_u16(vaddw_u8(vreinterpretq_u16_s16(vqrdmulhq_s16(vld1q_s16(d[1] + E + i), by)), vld1_u8(v + i))));
            su[j] = un; sv[j] = vn;
            a[0][j] = vreinterpretq_s16_u16(vsubl_u8(un, half)); a[1][j] = vreinterpretq_s16_u16(vsubl_u8(vn, half));
            c_[j] = vqmovun_s16(vaddq_s16(vdupq_n_s16((int16_t)hi), vqrdmulhq_n_s16(q, (int16_t)(lo - hi))));
        }
        vst1q_u8(ou + x, vcombine_u8(su[0], su[1])); vst1q_u8(ov + x, vcombine_u8(sv[0], sv[1]));
        const uint8x16_t au = vabdq_u8(vcombine_u8(su[0], su[1]), vdupq_n_u8(128)), av = vabdq_u8(vcombine_u8(sv[0], sv[1]), vdupq_n_u8(128)), n_ = vminq_u8(au, av);
        const uint8x16_t st = vaddq_u8(vmaxq_u8(au, av), vaddq_u8(vshrq_n_u8(n_, 2), vshrq_n_u8(n_, 3)));
        const uint8x16_t r = vqtbl4q_u8(recip, vminq_u8(vshrq_n_u8(st, 1), vdupq_n_u8(63)));
        for (int j = 0; j < 2; j++) {
            const uint16x8_t off = vshrq_n_u16(vmull_u8(j ? vget_high_u8(r) : vget_low_u8(r), c_[j]), 6);
            vst1_u8(attenuation + x + 8 * j, vqmovn_u16(off));
            const int16x8_t g = vreinterpretq_s16_u16(vqsubq_u16(vdupq_n_u16(256), off));
            vst1_u8(u + x + 8 * j, vqmovun_s16(vaddq_s16(vrshrq_n_s16(vmulq_s16(a[0][j], g), 8), vdupq_n_s16(128))));
            vst1_u8(v + x + 8 * j, vqmovun_s16(vaddq_s16(vrshrq_n_s16(vmulq_s16(a[1][j], g), 8), vdupq_n_s16(128))));
        }
    }
#endif
    for (; x < N; x++) {
        const int mu = s[0][E - 8 + x], mv = s[1][E - 8 + x], au = mu < 0 ? -mu : mu, av = mv < 0 ? -mv : mv, m = au > av ? au : av;
        int w = mode == COLOUR_ALONE ? 0 : (far - (m < far ? m : far)) * k;
        w = w > 32767 ? 32767 : w;
        const int by = (2 * w * COLOUR_KEEP + 32768) >> 16;
        const int un = u[x] + ((2 * d[0][E + x] * by + 32768) >> 16), vn = v[x] + ((2 * d[1][E + x] * by + 32768) >> 16);
        ou[x] = (uint8_t)un; ov[x] = (uint8_t)vn;
        const int a = un - 128, b = vn - 128, p = a < 0 ? -a : a, q = b < 0 ? -b : b, n = p < q ? p : q, st = (p < q ? q : p) + (n >> 2) + (n >> 3);
        const int c = hi + ((2 * w * (lo - hi) + 32768) >> 16), off = g_recip[st >> 1 > 63 ? 63 : st >> 1] * (c > 255 ? 255 : c) >> 6, g = off > 256 ? 0 : 256 - off;
        attenuation[x] = (uint8_t)(off > 255 ? 255 : off);
        u[x] = (uint8_t)(128 + ((a * g + 128) >> 8)); v[x] = (uint8_t)(128 + ((b * g + 128) >> 8));
    }
}

/* ---- picture calm (setting picture_calm): Off, Colour, Colour + edges ---- */
int g_picture_calm;

/* old - new luma, with 4 copies of the edge values either side */
static void luma_moved(int16_t *e, const uint8_t *y, const uint8_t *old) {
    for (int i = 0; i < FIELD_W; i++) e[i + 4] = (int16_t)(old[i] - y[i]);
    for (int i = 0; i < 4; i++) { e[i] = e[4]; e[FIELD_W + 4 + i] = e[FIELD_W + 3]; }
}

/* Chroma noise is several times luma's (5.8 against 5.2 codes in still areas of a clean link, recorded 2026-12-18): its
 * own difference says little about motion. Chroma takes the mix from luma's difference over the six luma pixels under
 * it and its neighbours. `e`: luma_moved's, from its first pixel. */
static void calm_chroma(uint8_t *c, uint8_t *old, const int16_t *e, int n, int reach8) {
    int x = 0;
    const int slope = (CALM_REACH * 8 * 4 * 128) / reach8;     /* as calm(): the same share of the reach at every noise */
#ifdef __ARM_NEON
    /* m = P[x-1] + 2 P[x] + P[x+1], P[j] the pair e[2j] + e[2j+1]; (d w + 2^14) >> 15 is calm()'s SQRDMULH */
    const uint16x8_t reach = vdupq_n_u16((uint16_t)reach8), top = vdupq_n_u16(CALM_MAX << 7), sl = vdupq_n_u16((uint16_t)slope);
    for (; x + 8 <= n; x += 8) {
        const int16x8x2_t a = vld2q_s16(e + 2 * x - 2), b = vld2q_s16(e + 2 * x), d = vld2q_s16(e + 2 * x + 2);
        const int16x8_t pa = vaddq_s16(a.val[0], a.val[1]), pb = vaddq_s16(b.val[0], b.val[1]), pd = vaddq_s16(d.val[0], d.val[1]);
        const int16x8_t m = vabsq_s16(vaddq_s16(vaddq_s16(pa, pd), vshlq_n_s16(pb, 1)));
        const int16x8_t w = vreinterpretq_s16_u16(vminq_u16(vmulq_u16(vqsubq_u16(reach, vreinterpretq_u16_s16(m)), sl), top));
        const uint8x8_t cv = vld1_u8(c + x);
        const int16x8_t df = vreinterpretq_s16_u16(vsubl_u8(vld1_u8(old + x), cv));
        const uint8x8_t o = vqmovun_s16(vaddq_s16(vreinterpretq_s16_u16(vmovl_u8(cv)), vqrdmulhq_s16(df, w)));
        vst1_u8(c + x, o);
        vst1_u8(old + x, o);
    }
#endif
    for (; x < n; x++) {
        const int16_t *q = e + 2 * x;
        int m = q[-2] + q[-1] + 2 * q[0] + 2 * q[1] + q[2] + q[3];      /* 8 x the mean */
        m = m < 0 ? -m : m;
        int w = m < reach8 ? (reach8 - m) * slope : 0;
        w = w > CALM_MAX << 7 ? CALM_MAX << 7 : w;
        c[x] = old[x] = (uint8_t)(c[x] + ((2 * (old[x] - c[x]) * w + 32768) >> 16));
    }
}

/* Under Y 64 colour is mostly noise: its gain falls to a quarter at Y 32 and below */
#define DARK_LO 32
#define DARK_HI 64
#define DARK_FLOOR 64
#define DARK_STEP ((256 - DARK_FLOOR) / (DARK_HI - DARK_LO))
static void dark_chroma(field_t *f, int l) {
    int x = 0;
#ifdef __ARM_NEON
    for (; x + 16 <= FIELD_W / 2; x += 16) {
        const uint8x16x2_t yy = vld2q_u8(f->y[l] + 2 * x);
        const uint8x16_t y = vrhaddq_u8(yy.val[0], yy.val[1]);
        const uint8x16_t keep = vcgeq_u8(y, vdupq_n_u8(DARK_HI));
        if (vminvq_u8(keep) == 255) continue;
        const uint8x16_t t = vqsubq_u8(y, vdupq_n_u8(DARK_LO));
        const int16x8_t g0 = vreinterpretq_s16_u16(vmlal_u8(vdupq_n_u16(DARK_FLOOR), vget_low_u8(t), vdup_n_u8(DARK_STEP)));
        const int16x8_t g1 = vreinterpretq_s16_u16(vmlal_high_u8(vdupq_n_u16(DARK_FLOOR), t, vdupq_n_u8(DARK_STEP)));
        for (int p = 0; p < 2; p++) {
            uint8_t *c = f->c[p][l] + x;
            const uint8x16_t cv = vld1q_u8(c);
            const int16x8_t d0 = vreinterpretq_s16_u16(vsubl_u8(vget_low_u8(cv), vdup_n_u8(128)));
            const int16x8_t d1 = vreinterpretq_s16_u16(vsubl_high_u8(cv, vdupq_n_u8(128)));
            const int16x8_t r0 = vaddq_s16(vrshrq_n_s16(vmulq_s16(d0, g0), 8), vdupq_n_s16(128));
            const int16x8_t r1 = vaddq_s16(vrshrq_n_s16(vmulq_s16(d1, g1), 8), vdupq_n_s16(128));
            vst1q_u8(c, vbslq_u8(keep, cv, vqmovun_high_s16(vqmovun_s16(r0), r1)));
        }
    }
#endif
    for (; x < FIELD_W / 2; x++) {
        const int y = (f->y[l][2 * x] + f->y[l][2 * x + 1] + 1) >> 1;
        if (y >= DARK_HI) continue;
        const int g = DARK_FLOOR + DARK_STEP * (y > DARK_LO ? y - DARK_LO : 0);
        for (int p = 0; p < 2; p++) f->c[p][l][x] = (uint8_t)(128 + (((f->c[p][l][x] - 128) * g + 128) >> 8));
    }
}

/* The OSD's text, by the scaler's rule for Native 2x (find_text_2x): blocks of OSD_BLOCK / 2 field pixels with white
 * and black in them */
#define TEXT_N (FIELD_W / (OSD_BLOCK / 2))
static void text_line(const uint8_t *p, uint8_t *text) {
    int b = 0;
#ifdef __ARM_NEON
    for (; b + 8 <= TEXT_N; b += 8, p += 8 * (OSD_BLOCK / 2)) {
        uint8x8_t x[8];
        for (int i = 0; i < 8; i++) x[i] = vld1_u8(p + i * (OSD_BLOCK / 2));
        const uint8x8_t h4 = vpmax_u8(vpmax_u8(vpmax_u8(x[0], x[1]), vpmax_u8(x[2], x[3])), vpmax_u8(vpmax_u8(x[4], x[5]), vpmax_u8(x[6], x[7])));
        const uint8x8_t l4 = vpmin_u8(vpmin_u8(vpmin_u8(x[0], x[1]), vpmin_u8(x[2], x[3])), vpmin_u8(vpmin_u8(x[4], x[5]), vpmin_u8(x[6], x[7])));
        vst1_u8(text + b, vand_u8(vcge_u8(h4, vdup_n_u8(OSD_WHITE)), vcle_u8(l4, vdup_n_u8(OSD_BLACK))));
    }
#endif
    for (; b < TEXT_N; b++, p += OSD_BLOCK / 2) {
        uint8_t hi = 0, lo = 255;
        for (int x = 0; x < OSD_BLOCK / 2; x++) { hi = p[x] > hi ? p[x] : hi; lo = p[x] < lo ? p[x] : lo; }
        text[b] = hi >= OSD_WHITE && lo <= OSD_BLACK ? 255 : 0;
    }
}

/* FPV cameras peak vertical edges: the line above a step is brighter than both its neighbours and the one below it
 * darker (+-27 codes on a 40-code step, recorded 2026-12-18), which the bob stretches into a bright and a dark band 4.5
 * rows each. Such a line goes back to the nearer of its neighbours, only if the line on the step's other side overshoots
 * the other way and the levels beyond the pair differ (a step): a thin line, on an even ground or next to an edge, and a
 * bright and a dark line together on an even ground, are no such pair and stay. So do the OSD's text blocks and white.
 * o2, o1: the two lines above as they were; d1, d2: the two below. skip: per text block, 255 for one with text in it or
 * next to it in the three lines. */
#define RING_GATE 20            /* levels beyond the pair this far apart and less: no step */
#define RING_RAMP 16            /* the correction's share grows by 16 / 256 a code beyond */
static void dering_line(uint8_t *out, const uint8_t *y, const uint8_t *o2, const uint8_t *o1, const uint8_t *d1, const uint8_t *d2,
                      const uint8_t *skip) {
    int x = 0;
#ifdef __ARM_NEON
    const uint8x16_t white = vdupq_n_u8(OSD_WHITE), gate = vdupq_n_u8(RING_GATE);
    for (; x + 16 <= FIELD_W; x += 16) {
        const uint8x16_t a = vld1q_u8(o1 + x), b = vld1q_u8(d1 + x), v = vld1q_u8(y + x);
        const uint8x16_t lo = vminq_u8(a, b), hi = vmaxq_u8(a, b);
        const uint8x16_t sk = vorrq_u8(vcombine_u8(vdup_n_u8(skip[x / 8]), vdup_n_u8(skip[x / 8 + 1])),
                                       vcgeq_u8(vmaxq_u8(hi, v), white));
        const uint8x16_t o2v = vld1q_u8(o2 + x), d2v = vld1q_u8(d2 + x);
        const uint8x16_t bright = vbslq_u8(vcltq_u8(a, b), vcltq_u8(a, o2v), vcltq_u8(b, d2v));
        const uint8x16_t dark = vbslq_u8(vcgtq_u8(a, b), vcgtq_u8(a, o2v), vcgtq_u8(b, d2v));
        const uint8x16_t up = vbicq_u8(vandq_u8(vqsubq_u8(v, hi), bright), sk);
        const uint8x16_t dn = vbicq_u8(vandq_u8(vqsubq_u8(lo, v), dark), sk);
        const uint8x16_t ex = vorrq_u8(up, dn);
        if (!vmaxvq_u8(ex)) { vst1q_u8(out + x, v); continue; }
        /* the step beyond the pair: partner above (o2 against d1) or below (o1 against d2) */
        const uint8x16_t above = vabdq_u8(o2v, b), below = vabdq_u8(a, d2v);
        const uint8x16_t step = vbslq_u8(vtstq_u8(up, up), vbslq_u8(vcltq_u8(a, b), above, below), vbslq_u8(vcgtq_u8(a, b), above, below));
        const uint8x16_t t = vqsubq_u8(step, gate);
        const uint16x8_t g0 = vminq_u16(vshll_n_u8(vget_low_u8(t), 4), vdupq_n_u16(256));
        const uint16x8_t g1 = vminq_u16(vshll_high_n_u8(t, 4), vdupq_n_u16(256));
        const uint16x8_t c0 = vrshrq_n_u16(vmulq_u16(vmovl_u8(vget_low_u8(ex)), g0), 8);
        const uint16x8_t c1 = vrshrq_n_u16(vmulq_u16(vmovl_high_u8(ex), g1), 8);
        const uint8x16_t corr = vmovn_high_u16(vmovn_u16(c0), c1);
        vst1q_u8(out + x, vqaddq_u8(vqsubq_u8(v, vandq_u8(corr, vtstq_u8(up, up))), vandq_u8(corr, vtstq_u8(dn, dn))));
    }
#endif
    for (; x < FIELD_W; x++) {
        const int a = o1[x], b = d1[x], v = y[x];
        const int lo = a < b ? a : b, hi = a < b ? b : a;
        int up = 0, dn = 0, step = 0;
        if (!skip[x / 8] && hi < OSD_WHITE && v < OSD_WHITE) {
            if (v > hi && (a < b ? a < o2[x] : b < d2[x])) { up = v - hi; step = a < b ? abs(o2[x] - b) : abs(a - d2[x]); }
            if (v < lo && (a > b ? a > o2[x] : b > d2[x])) { dn = lo - v; step = a > b ? abs(o2[x] - b) : abs(a - d2[x]); }
        }
        int g = (step - RING_GATE) * RING_RAMP;
        g = g < 0 ? 0 : g > 256 ? 256 : g;
        out[x] = (uint8_t)(v - ((up * g + 128) >> 8) + ((dn * g + 128) >> 8));
    }
}

/* Lines that have two calmed lines below them, [m->shaped, end), through dering_line */
static void dering_lines(calm_t *m, field_t *f, int end) {
    for (int l = m->shaped; l < end; l++) {
        uint8_t *was = m->was[l & 1];   /* holds line l - 2 as it was, then line l */
        if (l >= 2 && l + 2 < f->h) {
            uint8_t near[TEXT_N + 2] = { 0 }, skip[TEXT_N + 1] = { 0 }, out[FIELD_W];
            if (m->text_any[l - 1] | m->text_any[l] | m->text_any[l + 1]) {
                for (int b = 0; b < TEXT_N; b++) near[b + 1] = m->text[l - 1][b] | m->text[l][b] | m->text[l + 1][b];
                for (int b = 0; b < TEXT_N; b++) skip[b] = near[b] | near[b + 1] | near[b + 2];
            }
            dering_line(out, f->y[l], was, m->was[(l - 1) & 1], f->y[l + 1], f->y[l + 2], skip);
            memcpy(was, f->y[l], FIELD_W);
            memcpy(f->y[l], out, FIELD_W);
        } else memcpy(was, f->y[l], FIELD_W);
    }
    if (end > m->shaped) m->shaped = end;
}

int g_calm = 1;
int g_hold_lost = 1;

int field_calm(calm_t *m, field_t *f, int line0, int line1) {
    const int k = f->lower != 0;
    if (m->h != f->h) {                 /* first field, or another standard: nothing to mix with */
        memset(m, 0, sizeof *m);
        memset(m->held, HOLD_MAX, sizeof m->held);
        m->h = f->h;
        m->est = m->run = 0;
    }
    if (line0 == 0) {                   /* a new field: the last one's median noise is where this one's starts */
        if (m->hist_n) { unsigned c = 0; int b = 0; while (b < 63 && (c += m->hist[b]) <= m->hist_n / 2) b++; m->est = 4 * b + 2; }
        memset(m->hist, 0, sizeof m->hist); m->hist_n = 0;
        m->run = m->est;
        if (m->seen[k] < 2) m->seen[k]++;
        m->shaped = 0;                  /* a field is done one way */
        m->mode = __atomic_load_n(&g_picture_calm, __ATOMIC_RELAXED);
    }
    const int mode = m->mode;
    const int lost_ok = __atomic_load_n(&g_hold_lost, __ATOMIC_RELAXED), on = __atomic_load_n(&g_calm, __ATOMIC_RELAXED);
    for (int l = line0; l < line1; l++) {
        const int torn = f->noise[l] >= (m->burst ? BURST_GOES_ON : BURST_BEGIN);
        const int after = m->burst;     /* the line after a burst still has it: the comb filter uses two */
        m->burst = torn;
        m->torn += (torn ? 256 : 0) - (m->torn >> 8);
        /* the noise: one value per field from the last one, falling at once within this one where it is cleaner
         * (a clean band in a noisy field must not be mixed as noisy), rising slowly */
        if (l >= 10 && l + 10 < f->h) { m->hist[f->tip[l] >> 2 > 63 ? 63 : f->tip[l] >> 2]++; m->hist_n++; }
        m->run = f->tip[l] < m->run ? f->tip[l] : m->run + ((f->tip[l] - m->run) >> 3);
        uint8_t keep[FIELD_W];
        memcpy(keep, f->y[l], FIELD_W);
        const int held = (torn || after) && m->held[k][l] < HOLD_MAX && (m->torn < BURST_LINES * 256 || (lost_ok && f->noise[l] >= LOST_NOISE));
        /* for field_grain, the noise of the line that will be there. run follows the least of the lines before, some 0.7 of their
         * mean: the last field's median is the better figure, except where this field is another matter. (After the
         * mixing, it made clang's loop for that a third slower: llvm-mca, A55) */
        const int mean = m->run * 181 >> 7;
        f->tip[l] = (uint8_t)(held || (m->est > mean && m->est <= 3 * m->run) ? m->est : mean < 255 ? mean : 255);
        if (held) {
            m->held[k][l]++;
            memcpy(f->y[l], m->y[k][l], FIELD_W);
            if (m->cored[k][l]) {
                /* Gains 0 and 1 both round every signed chroma byte to neutral, so one byte
                 * of attenuation recovers both displayed planes without disturbing the blend. */
                for (int x = 0; x < FIELD_W / 2; x++) {
                    const int gain = 256 - m->attenuation[k][l][x];
                    for (int p = 0; p < 2; p++)
                        f->c[p][l][x] = (uint8_t)(128 + (((m->c[k][p][l][x] - 128) * gain + 128) >> 8));
                }
            } else for (int p = 0; p < 2; p++) memcpy(f->c[p][l], m->c[k][p][l], FIELD_W / 2);
        } else {
            m->cored[k][l] = f->colour[l] != 0;
            if (!torn) m->held[k][l] = 0;
            if (!on) {
                memcpy(m->y[k][l], f->y[l], FIELD_W);
                if (f->colour[l]) calm_colour(f->c[0][l], f->c[1][l], m->c[k][0][l], m->c[k][1][l], m->attenuation[k][l], f->colour[l], f->core[l], COLOUR_ALONE);
                else for (int p = 0; p < 2; p++) memcpy(m->c[k][p][l], f->c[p][l], FIELD_W / 2);
            } else {
                spark_line(m, f, k, l);
                int r = m->run * CALM_NOISE * 2 / 100;          /* run is x4 codes; reach8 = 8 x reach */
                r = r < CALM_REACH * 8 ? CALM_REACH * 8 : r > CALM_REACH_MAX * 8 ? CALM_REACH_MAX * 8 : r;
                int16_t moved[FIELD_W + 8];
                if (mode) luma_moved(moved, f->y[l], m->y[k][l]);
                calm(f->y[l], m->y[k][l], FIELD_W, r);
                /* colour: twice as far above the clean reach (colour noise is the worst of a weak picture, and colour
                 * lag the least seen), the same with a clean picture */
                if (f->colour[l]) calm_colour(f->c[0][l], f->c[1][l], m->c[k][0][l], m->c[k][1][l], m->attenuation[k][l], f->colour[l], f->core[l], COLOUR_MIXED);
                else if (mode) for (int p = 0; p < 2; p++) calm_chroma(f->c[p][l], m->c[k][p][l], moved + 4, FIELD_W / 2, r);
                else for (int p = 0; p < 2; p++) calm(f->c[p][l], m->c[k][p][l], FIELD_W / 2, 2 * r - CALM_REACH * 8);
            }
        }
        memcpy(m->above, keep, FIELD_W);
        memcpy(m->click[k][l], f->click[l], FIELD_W / 8);
    }
    if (mode == PICTURE_CALM_OFF) return line1;
    for (int l = line0; l < line1; l++) dark_chroma(f, l);
    if (mode != PICTURE_CALM_EDGES) return line1;
    for (int l = line0; l < line1; l++) {
        text_line(f->y[l], m->text[l]);
        uint8_t any = 0;
        for (int b = 0; b < TEXT_N; b++) any |= m->text[l][b];
        m->text_any[l] = any;
    }
    dering_lines(m, f, line1 >= f->h ? f->h : line1 - 2);
    return m->shaped;
}
