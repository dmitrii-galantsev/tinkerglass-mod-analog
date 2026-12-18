// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * iqcap — a short copy of the receive stream the picture is decoding, on request, for offline work.
 *
 * Idle unless a request file appears (polled once a second by a thread of normal priority). A request reserves a
 * bounded RAM file (tmpfs) first; the radio's reader thread then copies whole frames into it as they pass to the
 * decoder, without a lock, a wait or an allocation, until the duration is reached or the file is full. Files: IQP1
 * frames as the radio sent them (<id>.iqp, replayable with `analog_view -r`), a 24-byte record per frame (<id>.idx)
 * and key=value metadata (<id>.meta); optionally copied to the SD card afterwards. README.md "IQ capture" has the
 * contract. The frame-size helper and the non-blocking tee follow yi5's raw capture (tinkerglass-mod-analog PR #21).
 */
#ifndef ANALOG_IQCAP_H
#define ANALOG_IQCAP_H
#include <stdint.h>
#include "iq_pack.h"

/* One record per frame in <id>.idx, little-endian */
typedef struct {
    uint64_t t_us;          /* when the goggles received it, CLOCK_MONOTONIC */
    uint32_t pos;           /* its first sample's place in the stream, lost ones counted */
    uint32_t run;           /* a stream begun again is another run */
    int16_t gain;           /* dB on the radio's scale */
    uint8_t flags;          /* 1: the radio chose the gain itself (fast gain) */
    uint8_t fmt;            /* the header's fmt byte */
    uint32_t epoch;         /* gain changes that have reached the samples */
} iqcap_idx_t;
_Static_assert(sizeof(iqcap_idx_t) == 24, "idx record");

/* What the picture knows, for the metadata; filled by the viewer's callback from the capture thread */
typedef struct {
    uint32_t fields, synced;            /* counters, read at the start and the end */
    uint32_t overruns, restarts;        /* radio.c's */
} iqcap_counts_t;

typedef struct {
    const char *dir, *sd_mount, *sd_dir, *config;
    int mhz, bw_mhz;
    const char *channel;
    uint32_t flags;                     /* the stream's IQP_F_* */
    unsigned min_ms, max_ms, stale_ms;
    uint64_t max_bytes, mem_margin, sd_margin;
    void (*counts)(iqcap_counts_t *);
} iqcap_conf_t;

/* Bytes of payload after a frame header: 0 for a frame without samples (a pause or loss marker) */
static inline uint32_t iqp_payload_bytes(uint8_t fmt, uint16_t n) {
    if (!n) return 0;
    switch (fmt & IQP_FMT_MASK) {
    case IQP_FMT_PHASE8: case IQP_FMT_IQ44: return n;
    case IQP_FMT_PH8X2: return (uint32_t)n * 2u + IQP_PH8X2_PRELUDE;
    case IQP_FMT_IQ8X4: return (uint32_t)n * 8u;
    case IQP_FMT_IQ8_MRC4: return (uint32_t)n * 2u + IQP_IQ8_MRC4_PRELUDE;
    default: return UINT32_MAX;     /* unknown */
    }
}

int iqcap_start(const iqcap_conf_t *c);     /* the capture thread; -1: none (the picture runs without) */
/* The radio's reader, for every frame it hands on: copies it while a capture runs */
void iqcap_frame(const struct iqp_frame_hdr *h, const uint8_t *payload, uint64_t t_us, uint32_t pos, uint32_t run,
                 int gain, int led, uint32_t epoch);
void iqcap_stop(void);                      /* after the reader has stopped: a running capture ends as failed */

#ifdef IQCAP_TEST
int iqcap_parse_request(const char *text, char id[17], unsigned *ms, int *sd);
#endif
#endif
