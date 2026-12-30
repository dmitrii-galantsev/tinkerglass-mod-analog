// SPDX-License-Identifier: MIT
// Copyright (c) 2026 LAP87 and contributors (https://github.com/LAP87/OpenDJI, sdr/)
/*
 * fm_cvbs_demod.h — Real-time Analog FPV (NTSC / PAL) FM-CVBS demodulator
 *
 * Designed for DJI Goggles N3 / G3 internal Sparrow2 SDR I/Q streams
 * (15.36 MSPS @ bw_code=4 or 7.68 MSPS @ bw_code=3, int16 or int8 I/Q)
 * running directly on the E3T ARM64 CPU with zero external dependencies.
 *
 * Pipeline (16-bit fixed point; NEON on AArch64, plain C elsewhere):
 *   1. Amplitude-independent FM discriminator: atan2(I[n-1]*Q[n] - Q[n-1]*I[n],
 *      I[n-1]*I[n] + Q[n-1]*Q[n]) — built-in hard limiter immune to multipath fading.
 *   2. Sync separator on the 4x decimated discriminator output: ~450 kHz low-pass,
 *      adaptive sync-tip / peak-white tracking (immune to +/-500 kHz LO offset and
 *      3-6 MHz deviation spread), sub-sample H-sync edge, flywheel, V-sync detector
 *      with NTSC/PAL auto-detection.
 *   3. Per line: luma FIR (video low-pass and subcarrier notch in one filter),
 *      decimating chroma band-pass + quadrature demodulation locked to the burst
 *      (automatic color control, color killer, PAL V switch and delay-line averaging),
 *      resampling to 640 pixels, YUV -> ARGB8888.
 */

#ifndef ODJI_FM_CVBS_DEMOD_H
#define ODJI_FM_CVBS_DEMOD_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CVBS_OUT_W      640
#define CVBS_OUT_H_MAX  288   /* 240 active lines NTSC, 288 active lines PAL (single field) */
#define CVBS_LINE_MAX   2048  /* max samples per scanline (30.72 MSPS) */
#define CVBS_VBUF_N     4608  /* video buffer: two lines at 30.72 MSPS plus one block */
#define CVBS_PX_GROUPS  (CVBS_OUT_W / 8)
#define CVBS_PX_PHASES  8
#define CVBS_BURST_MAX  80
#define CVBS_FIR_K_MAX  8
#define CVBS_CTAPS_MAX  8
#define CVBS_COMB_K     3
#define CVBS_CHROMA_MAX 304

typedef enum {
    CVBS_STD_AUTO = 0,
    CVBS_STD_NTSC = 1,   /* 525i / 59.94 Hz, 15734.26 Hz H-rate, 3.579545 MHz chroma */
    CVBS_STD_PAL  = 2    /* 625i / 50.00 Hz, 15625.00 Hz H-rate, 4.433619 MHz chroma */
} cvbs_std_t;

#define CVBS_CLICK_OFF      0
#define CVBS_CLICK_SPIKES   1   /* one sample of frequency far outside both neighbours: their mean */
#define CVBS_CLICK_IMPULSES 2   /* one sample of phase whose steps in and out disagree: midway */

#define CVBS_FILM_OFF       0
#define CVBS_FILM_SOFT      1
#define CVBS_FILM_STRONG    2
#define CVBS_FILM_SKY       3
#define CVBS_FILM_BINS      64  /* luma table bins: one four-register TBL per byte plane */

/* One strength of the film look, fitted by fm_cvbs_init() */
typedef struct {
    uint8_t base_lo[CVBS_FILM_BINS], base_hi[CVBS_FILM_BINS];  /* Q6 luma at the bins' starts, byte planes */
    uint8_t slope[CVBS_FILM_BINS];      /* a quarter of the Q6 rise over the bin, rounded down */
    uint8_t taper[CVBS_FILM_BINS];      /* Q8 chroma gain in the shadows */
    int16_t black, white;               /* Q6 luma the pixel's channels are held between */
    int16_t taper_mul;                  /* taper bin = Q6 luma * taper_mul >> 8 */
    int16_t a1, c2, c3;                 /* the colour gain's chord between two lumas: Q12, Q13, Q14 */
} cvbs_film_t;

/* The picture sliders */
typedef struct {
    int16_t brightness;                 /* -50..50: 100 would be a quarter of the way from black to white */
    int16_t contrast, saturation;       /* 50..150 and 0..200 %, 100 is unchanged */
    int16_t hue;                        /* -30..30 degrees, up turns red towards yellow */
} cvbs_tune_t;

/* Q6 luma = slope * Y + 4 * rest[Y] + offset + luma . (Cb, Cr); cb and cr are Q8 */
typedef struct {
    int film, on;                       /* the film it was fitted for; 0: the grade changes nothing */
    cvbs_tune_t tune;                   /* and the sliders */
    int16_t offset, luma[2], cb[2], cr[2];
    uint8_t slope, rest[256];
    uint8_t noise;                      /* Q6: how much the film and the contrast slider scale the picture's noise */
} cvbs_grade_t;

/* NTSC colour reference followed over lines. 0 (A/B tests only): on a weak signal as on a strong one, the mean of two
 * lines' bursts. */
#ifndef CVBS_BURST_REF
#define CVBS_BURST_REF 1
#endif

typedef struct {
    int      known;            /* 0 nothing, 1 the drift, 2 the phase too */
    uint32_t line;             /* line_ctr of the last burst */
    /* Kalman filter, in the frame of the free-running oscillator */
    float    c, s;             /* e^{j (phase + sway)}: where this line's burst was expected */
    float    step;             /* rad: what it said, still to be turned */
    float    drift, sway;      /* rad a line, rad */
    float    p00, p01, p02, p11, p12, p22;  /* covariance of phase, drift, sway */
    float    ia;               /* 1 / the burst's amplitude (in spans) */
    float    tip;              /* smoothed sync-tip noise */
    float    along;            /* the bursts' share along the reference, over some 16 lines */
    float    gain;             /* colour strength, 0..1 */
    int      on;               /* there is a burst, and the reference is on it */
    /* The sums over 8 lines, and what they say without the filter (burst_block()) */
    uint32_t s0;               /* first line of the present sum; its lines, and those that count */
    int      n, good;
    float    sr, si, sz;       /* sums: the burst, and its part along the reference */
    uint32_t b0;               /* the last sum's first line, mean and whether it followed the one before */
    float    br, bi;
    int      run;
    int      blocks, pairs;    /* sums taken into the means below (to 16, on a clean signal 4) */
    float    turn_r, turn_i;   /* mean of sum x conj(the sum before): 8 lines' drift, and the amplitude squared */
    float    turn;             /* ... as rad a line */
    float    power, mr, mi, mz;  /* means of |sum|^2, of the sums turned along with `turn`, of the part along the reference */
    int      lost, off;        /* sums in a row that contradict the filter's phase, its drift */
} cvbs_burst_ref_t;

typedef struct {
    /* Configuration */
    uint32_t sample_rate_hz;   /* e.g. 15360000 or 7680000 */
    int      enable_color;     /* 1 = quadrature chroma + color killer, 0 = luma only */
    int      invert_fm;        /* 0 = standard FPV (sync = lower freq), 1 = inverted */
    int      despike;          /* click filter of the phase8 path: CVBS_CLICK_* (default CVBS_CLICK_SPIKES) */
    int      steady_black;     /* 1 = each line takes the smoothed blanking level instead of its own back porch's */
    int      flywheel;         /* 1 = line and field flywheel (pulses only where predicted; default), 0 = any pulse */
    int      film;             /* CVBS_FILM_*: the film look of the YUV pixel pack (default off) */
    cvbs_tune_t tune;          /* the picture sliders, on top of any film (YUV output only) */
    int      chroma_lp;        /* 1 = a further [1 2 1] low-pass on each line's chroma samples (picture_calm) */
    cvbs_std_t force_std;      /* CVBS_STD_AUTO, NTSC, or PAL */

    /* Discriminator state */
    int32_t  prev_i;
    int32_t  prev_q;
    float    lpf_y;
    float    lpf_alpha;
    float    sync_lpf;         /* dedicated ~500 kHz sync-separator LPF (LM1881-style) */
    float    sync_lpf_alpha;
    float    sync_int;         /* leaky sync-pulse width integrator (noise/click immune) */

    /* Adaptive baseband level tracking (in discriminator radians/sample) */
    float    sync_level;       /* tracks 0 IRE sync tip */
    float    white_level;      /* tracks 100 IRE peak white */
    float    level_init;
    float    sync_thr_locked;  /* smoothed 20 IRE sync/blanking midpoint when locked */

    /* Sync detector & flywheel PLL state */
    float    nom_line_samples; /* nominal samples per line (976.21 NTSC / 983.04 PAL @ 15.36M) */
    float    line_pos;         /* sample offset inside current line [0 .. nom_line_samples) */
    int      in_sync;          /* currently below sync threshold */
    int      sync_run;         /* consecutive samples below sync threshold */
    int      hsync_locked;     /* 1 = flywheel PLL locked to H-sync phase, 0 = acquiring */
    int      missed_hsync;     /* consecutive free-run lines without H-sync */
    int      vsync_armed;      /* prevents re-triggering V-sync during same vertical interval */
    int      vsync_cooldown;   /* lines until next V-sync allowed */
    int      cur_line;         /* current line index within field */
    int      lines_last_field; /* detected lines in previous field (for NTSC/PAL auto) */
    cvbs_std_t detected_std;
    int        std_other;      /* fields in a row with as many lines as the other standard */

#ifdef CVBS_OUT_YUV
    /* Output picture: Rec.709 video range Y, and Cb/Cr of each pair of pixels (what an ARGB8888 picture would
     * give, exactly), 640 x active_h; lines not drawn keep the last field's */
    uint8_t  out_y[CVBS_OUT_H_MAX][CVBS_OUT_W];
    uint8_t  out_c[2][CVBS_OUT_H_MAX][CVBS_OUT_W / 2];
#else
    /* Output framebuffer (ARGB8888, 640 x active_h) */
    uint32_t fb[CVBS_OUT_W * CVBS_OUT_H_MAX];
#endif
    int      out_h;            /* 240 for NTSC, 288 for PAL */
    uint8_t  line_noise[288];  /* per line drawn: its longest stretch of noise, in 64 samples (4.2 us) */
    uint8_t  click[CVBS_OUT_H_MAX][CVBS_OUT_W / 8];  /* per line drawn: pixels within 2 of a step over a quarter turn, a bit each */
    int      lost_run;         /* lines in a row with under half a sync pulse */
    int      late_core;         /* set by the user: faint colour of a weak signal is left in, and line_colour says how noisy it is */
    uint8_t  line_colour[CVBS_OUT_H_MAX];        /* per line drawn: its colour's spread by noise, in 1/4 codes; 0: nothing to take out */
    uint8_t  line_core[CVBS_OUT_H_MAX];          /*   and the codes to take off where it is not averaged */
    uint8_t  wk_spread, wk_core;
    uint8_t  line_lost[CVBS_OUT_H_MAX];          /* 1: nothing of the transmitter in this line, its sync pulse is not there (a strong Wi-Fi frame) */
    uint8_t  tip_noise[CVBS_OUT_H_MAX];  /* per line drawn: the sync tip's noise in luma codes, x4 (the picture's noise, for field_calm) */

    /* Telemetry / lock diagnostics */
    uint32_t hsync_count;
    uint32_t hsync_on_time;    /* those that came one line after the last, within 1 us: line_ctr counts all lines */
    uint32_t vsync_count;
    uint32_t frames_completed;
    int      color_locked;
    float    last_burst_amp;
    float    est_snr_db;

    /* ================= Internal state (not part of the API) ================= */

    /* ---- Tables built by fm_cvbs_init() ([0] = NTSC, [1] = PAL) ---- */
    float    lo_cos[2][CVBS_LINE_MAX];  /* color subcarrier e^{j w n}: advances the free-running LO per line */
    float    lo_sin[2][CVBS_LINE_MAX];
    int      st_s0, st_s1;              /* sync-tip averaging window (samples from the line start) */
    int      bp_s0, bp_s1;              /* back-porch averaging window */
    int      chroma_ok;                 /* sample rate is high enough to carry the color subcarrier */
    int      burst_s0[2], burst_n[2];   /* color burst correlation window and its LO (Q14) */
    int16_t  burst_c[2][CVBS_BURST_MAX];
    int16_t  burst_s[2][CVBS_BURST_MAX];
    float    burst_sum_c[2], burst_sum_s[2];
    int      geo_i0[2];                 /* centre of output pixel 0, samples from the line start: integer part */
    float    geo_f0[2];                 /*   ... and fraction */
    int      line_need[2];              /* samples a line must hold for a full-width decode (0 = unsupported) */
    int      fir_k[2];                  /* luma FIR (video low-pass * subcarrier comb): half length */
    int16_t  fir_c[2][CVBS_FIR_K_MAX + 1];  /* Q15: centre tap, then 2x each side tap */
    int      yb_n[2];                   /* luma samples filtered per line (multiple of 8) */
    int      c_dec;                     /* chroma decimation (4 or 8) and band-pass length (2 * c_dec) */
    int      c_n[2];                    /* chroma samples per line (multiple of 8) */
    int16_t  c_hc[2][CVBS_CTAPS_MAX];   /* Q15: 2 h[j] cos(w tau_j), first half of the window */
    int16_t  c_hs[2][CVBS_CTAPS_MAX];   /* Q15: 2 h[j] sin(w tau_j) */
    int16_t  c_lo_c[2][CVBS_CHROMA_MAX];/* Q15 LO at the centre of each chroma window */
    int16_t  c_lo_s[2][CVBS_CHROMA_MAX];
    /* Output resampling, per 1/8-sample phase of the line start and group of 8 pixels:
     * first luma sample of the group, byte offsets of each pixel's left sample, blend weights */
    uint16_t px_base[2][CVBS_PX_PHASES][CVBS_PX_GROUPS];
    uint8_t  px_idx[2][CVBS_PX_PHASES][CVBS_PX_GROUPS][16];
    int16_t  px_w[2][CVBS_PX_PHASES][CVBS_PX_GROUPS][8];
    uint16_t pc_base[2][CVBS_PX_GROUPS];    /* nearest chroma sample per pixel, same layout */
    uint8_t  pc_idx[2][CVBS_PX_GROUPS][16];
    int      px_simd[2];                /* table offsets fit the vector kernel */
    cvbs_film_t film_fit[2];            /* CVBS_FILM_SOFT and CVBS_FILM_STRONG */
    cvbs_grade_t grade;                 /* of film and tune, refitted when either changes */

    /* ---- Line decoder running state ---- */
    float    sync_h_ema;       /* smoothed sync pulse height (sync tip -> blanking) */
    float    sync_h_long;      /* the same of some thousand clean lines, and of how many so far */
    int      sync_h_n;
    float    blank_ref;        /* smoothed blanking level; 0 lines: not known */
    int      blank_n;
    float    lv_sync, lv_blank;  /* steady_black: sync height and blanking learnt only from clean lines whose sync the flywheel found */
    int      lv_n;               /* lines learnt from, to 16 (then slowly); 0: not known, the levels above are used */
    int      lv_win, lv_pass;    /* lines of the current two fields, and how many of them could teach */
    float    lo_rot_c;         /* e^{-j w_sc T}: phase of the free-running LO at the start of this line */
    float    lo_rot_s;
    uint32_t line_ctr;         /* free-running line counter (never reset, keeps PAL parity across fields) */
    float    burst_prev_c;     /* previous line's burst vector in the free-running LO frame */
    float    burst_prev_s;
    uint32_t burst_prev_line;
    int      burst_prev_valid;
    float    burst_prev2_c;    /* ... and the one before it: PAL's burst has the same phase in every second line */
    float    burst_prev2_s;
    int      burst_prev2_valid;
    float    burst_amp_ema;    /* smoothed burst amplitude for automatic color control */
    int      burst_vote;       /* lines in a row whose burst agreed with the one before (PAL: the one before that; leaky) */
    int      pal_parity;       /* saturating vote: which line parity carries +V */
    int16_t  pal_prev[3][CVBS_CHROMA_MAX];  /* PAL delay line: previous line's R/G/B color offsets */
    uint32_t pal_prev_line;
    int16_t  comb_lo[2][2][CVBS_LINE_MAX];      /* line comb, per standard: lo_cos, lo_sin in Q15 */
    int16_t  comb_fir[CVBS_COMB_K + 1];         /* video low-pass after it, as fir_c */
    int16_t  comb_eq[CVBS_COMB_K + 1];          /* ... as it is at a strong signal */
    /* Weak signal: luma and colour bandwidth follow the noise (weak_field() in fm_cvbs_demod.c) */
    uint16_t wk_hist[64];      /* this field's tip_noise, in steps of 4 */
    uint16_t wk_n;
    int      wk;               /* the last field's median tip_noise while narrowing, 0: the strong-signal path */
    int      wk_across, wk_down, wk_tip, wk_lv;
    uint8_t  wk_gain[64];                       /* colour coring: gain, 255 = all, by the colour's strength in steps of 2 codes */
    float    hidden_noise;     /* noise that was taken out before the phase (follow.h), rms rad a sample: counts as the tips' own here */
    int      no_weak;          /* weak_picture off: the strong-signal path at any noise */
    int16_t  wk_acc[2][CVBS_CHROMA_MAX];        /* colour mean down the lines: R and B offsets */
    uint32_t wk_acc_line;
    int      wk_acc_ok;
#if CVBS_BURST_REF
    cvbs_burst_ref_t br;       /* NTSC: the burst's phase followed over lines (burst_ref()) */
#else
    float    kb_r, kb_i, kb_amp;                /* NTSC burst smoothed over lines, in the LO frame */
    float    kb_pr, kb_pi, kb_wr, kb_wi;        /* ... the last line's burst, and the mean turn from line to line */
    uint32_t kb_line;
    int      kb_on;
#endif
    int16_t  comb_prev[2][2][CVBS_LINE_MAX];    /* chroma of the last even and odd line, burst phase removed */
    uint32_t comb_line[2];
    int      comb_valid[2];
    int      pal_prev_valid;
    /* cross_colour(). fm_cvbs_init() switches it off: xc_on is set after it (view.c: the setting cross_colour) */
    int      xc_on;
    int      xc_valid;
    uint32_t xc_line;
    int16_t  xc_luma[CVBS_CHROMA_MAX + 16];     /* the line before's luma at the chroma samples, Q6 pixel units */

    /* ---- Block front end ---- */
    int16_t  vbuf[CVBS_VBUF_N]; /* discriminator output (Q13 rad/sample), contiguous from the current line start */
    int      vb_len;
    float    line_start;        /* position of the current line's H-sync edge in vbuf (fractional) */
    float    edge_t;            /* position of the pending H-sync falling edge in vbuf */
    int16_t  pend[32];          /* input samples (I/Q pairs) waiting for a full group of 16 */
    int      pend_n;
    uint8_t  ph_prev;           /* fm_cvbs_process_phase8(): previous phase sample */
    int16_t  spk_prev;          /* last discriminator sample of the previous block, as received */
    int      spk_have;
    int8_t   imp_e;             /* CVBS_CLICK_IMPULSES: the correction of the previous block's last phase */
    uint8_t  ph_pend[16];       /*   ... and samples waiting for a full group of 16 */
    int      ph_pend_n;
    int      dec;               /* sync path decimation factor (1, 2, 4 or 8) */
    int      dec_log2;
    int      min_hsync_d;       /* H-sync / V-sync minimum widths, in decimated samples */
    int      vsync_d;
    /* Sync separator, fixed point: samples in Q13, envelope levels in Q13 with 8 more bits */
    float    su_per_rad;        /* envelope level units per radian */
    int16_t  sy_hist[3];        /* last three decimated samples of the previous block */
    int32_t  sy_prev_vs;        /* last low-passed sample of the previous block */
    int32_t  sy_sync, sy_white; /* sync-tip and peak-white envelope */
    int32_t  sy_thr_lock;       /* slicer threshold while locked, Q13 (valid if sy_thr_valid) */
    int      sy_thr_valid;
    int      sy_init;
    int      sy_int;            /* leaky sync-pulse width integrator, in decimated samples */
    int32_t  sy_att_s, sy_att_w;    /* envelope attack per decimated sample, Q16 */
    int32_t  sy_rel_s, sy_rel_w;    /* envelope release per decimated sample, Q20 */
    int32_t  sy_clamp, sy_min_span;
    int      fly_at, fly_hard;  /* vbuf positions where the flywheel takes over */
    int      gap_line;          /* the current line began inside a gap (fm_cvbs_skip): not decoded */
    float    p_est;             /* line period the flywheel runs on, samples */
    float    h_q;               /* locked: share of recent lines whose sync came in the window */
    int      h_low;             /* locked: lines in a row with the share of syncs in the window under 0.4 */
    int      h_lines;           /* line syncs taken since the lock (to 1024) */
    int      std_hold;          /* lines left that a long lock on the detected standard's line period is trusted */
    int      h_conf;            /* acquiring: line syncs in a row one period apart */
    int      cand_hits;         /* locked: line syncs in a row at another phase ... */
    float    cand_err;          /*   ... that phase, from the predicted line start */
    uint32_t cand_line;         /*   ... and line_ctr of the last one */
    int      cand_pend;         /* a pulse outside the window is being timed: its error and line */
    float    cand_pend_err;
    uint32_t cand_pend_line;
    int      last_below;        /* vbuf position of the last sample below the slicer threshold */
    int      v_locked, v_have;  /* field flywheel locked; one field length measured */
    float    v_dev;             /* clean field syncs' mean distance from the prediction, lines */
    float    v_len;             /* lines from one field sync to the next */
    int      v_cand;            /* field syncs in a row outside the window, a field apart */
    double   v_cand_at;         /*   ... where the last one was (line_ctr + fraction) */
    /* the field sync of a weak signal, by its half lines (half_line_field) */
    float    vh[16];            /* how far under blanking the last half lines are, in sync heights, by half line & 15 */
    uint32_t vh_line;           /* the line they end with */
    int      vh_n;              /* so many of them, one after the other */
    float    vw_best;           /* the likeliest field sync of the last few half lines: how likely, */
    uint32_t vw_at;             /*   and its first half line (2 * line_ctr + half) */
    uint32_t vw_last;           /* the last one found */
    int      vw_hits;           /* found a field apart in a row, and not where the lock has them */
    int      phase_changed;     /* parity votes belong to the old field phase */
    int      fly_mode;          /* the flywheel setting the state above was built with */
    float    vs_frac;           /* where in its line the last V-sync was detected (0..1 of a line) */
} fm_cvbs_demod_t;

/* Initialize demodulator state for a given sample rate (e.g. 15360000 or 7680000). */
void fm_cvbs_init(fm_cvbs_demod_t *d, uint32_t sample_rate_hz, int enable_color);

/* Process interleaved signed 16-bit I/Q pairs (count = number of complex samples).
 * Returns number of complete video fields finished during this call. */
int fm_cvbs_process_i16(fm_cvbs_demod_t *d, const int16_t *iq, uint32_t count);

/* Same, for samples that are not tightly packed: one complex sample every `stride_i16`
 * int16 words (2 = interleaved I/Q; 4 = the 8-byte Sparrow2 SHARERAM pairs), with a DC
 * offset subtracted on the fly. Lets the caller skip its de-interleave / DC-removal copy.
 * (API shape proposed by FelipeCris in LAP87/OpenDJI PR #6.) */
int fm_cvbs_process_i16_strided(fm_cvbs_demod_t *d, const int16_t *iq, uint32_t count,
                                uint32_t stride_i16, int32_t dc_i, int32_t dc_q);

/* Process phase samples: one byte per complex sample holding its angle atan2(Q, I) in
 * units of 1/256 turn (iq_pack.h produces them). This is the cheapest input there is:
 * the discriminator reduces to a byte subtraction. Do not mix with the I/Q entry points
 * on one demodulator instance. */
int fm_cvbs_process_phase8(fm_cvbs_demod_t *d, const uint8_t *ph, uint32_t count);

/* `count` samples are missing from the stream at this point: the receiver paused, or the
 * reader fell behind and skipped ahead. The line and field timing runs on across the gap,
 * so the picture neither tears nor rolls when the samples resume; the lines that fell into
 * the gap keep what the previous field drew. For any of the entry points. Returns the
 * number of fields that ended inside the gap. */
int fm_cvbs_skip(fm_cvbs_demod_t *d, uint32_t count);

/* Where the present field is, with the flywheel locked: how many samples before the end of those given so far its line 0
 * began (the vertical blanking's, 20 lines before the first one drawn with NTSC, 23 with PAL), and from one field to the
 * next. Returns 0, and changes nothing, while that is not known. */
int fm_cvbs_field(const fm_cvbs_demod_t *d, int32_t *ago, float *period);

#ifdef __cplusplus
}
#endif

#endif /* ODJI_FM_CVBS_DEMOD_H */
