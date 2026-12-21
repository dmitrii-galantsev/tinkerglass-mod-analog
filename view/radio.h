// SPDX-License-Identifier: AGPL-3.0-or-later
/* radio.c: samples from the Sparrow2 radio (its receive hook on USB bulk interface 10). A thread
 * of its own keeps reading, so a late decoder never holds up the radio, which can only buffer
 * a few milliseconds. */
#ifndef ANALOG_RADIO_H
#define ANALOG_RADIO_H
#include <stdint.h>
#include "iq_pack.h"
#include "../gen/tg_analog_contract.h"

#define RADIO_RATE      15360000u
#define RADIO_PRIO      40              /* its thread, real-time: above those its frames go to (view.c, first_in_line) */
#define RADIO_FRAME_2   16384u          /* two antennas (IQP_FMT_PH8X2), 8182 samples, or four combined on the radio (IQP_FMT_IQ8_MRC4), 8176, 0.53 ms like a phase frame */
#define RADIO_FRAME_MAX 32768u          /* four antennas (IQP_FMT_IQ8X4): 3966 samples (31 KiB: a frame of the radio pool's whole 32 KiB lost 78 %); half that took 7500 frames a second,
                                           and their overhead left the radio's core 22 % short at 20 MHz */
#define RADIO_FRAME     8192u           /* header + samples, 0.53 ms; with half of it the goggles' cores are too busy to be on time */
#define RADIO_FLAGS     (IQP_F_CACHED | IQP_F_HOLD | IQP_F_BW(4))
/* 20 MHz: the ring has twice the words, every fourth is a sample's (iq_pack.h, hook.c) */
#define RADIO_FLAGS_20  (IQP_F_CACHED | IQP_F_HOLD | IQP_F_BW(5) | IQP_F_STRIDE(4))

typedef struct {
    uint64_t t_us;                      /* when it had arrived */
    uint32_t gain_epoch;                /* changes of gain that have reached the samples: from the first frame with the next
                                           number on, the samples are at the new gain */
    int gain;                           /* theirs, in dB */
    uint32_t pos, run;                  /* the first sample's place in the stream, lost ones counted; a stream begun again is another run */
    int led;                            /* 1: the radio follows the level itself (IQP_F_FAST_GAIN) and `gain` is what it chose */
    const uint8_t *body;                /* what follows the header: in `u`, or where the radio's transfer put it (radio_direct) */
    union { struct iqp_frame_hdr h; uint8_t bytes[RADIO_FRAME_MAX]; } u;
} radio_frame_t;

typedef struct {
    uint32_t frames, overruns, restarts; int failed;
    /* from the radio's reports: samples lost to its ring and to its pauses, pauses, gain changes, the packer's
     * cycles, and how long the stream had been silent when it last broke */
    uint64_t ring_lost, paused, pack_cycles, packed, usb_cycles;
    double lat_us; uint32_t lat_n; float lat_least;    /* the radio's own delay, ring to USB (iqp_stats.lat): sum, frames, least */
    uint32_t cp_most, align, gain_again;        /* the Goggles N3's hook (struct iqp_stats) */
    uint32_t pauses, gains, silent_ms;
    uint32_t tune_ms;                   /* the hook's wait for the radio to reach the channel in the tune before this start (0: no tune ran) */
} radio_stats_t;

int  radio_open(void);                  /* 0, or -1: no radio, or no hook in it */
int  radio_hooked(void);                /* only looks */
int  radio_park(int wait_ms, const volatile int *stop);     /* just after its start: its search away from O4's channels */
int  radio_ready(void);                 /* the hook, and the firmware's tables are filled in */
int  radio_tune(int mhz);               /* only while not streaming */
#define RADIO_ALL       TG_ANTS_MASK    /* the platform's receivers; with meter support the hook sends the best one / pair */
int  radio_start(int antennas, uint32_t flags);     /* RADIO_ALL, or 1, 2, 4 or 8 for one of them */
/* radio_start with `frames` frames a request (1..256; the picture's radio_start uses CHUNK). radio_stop waits out the
 * request in flight and the one sent ahead, so short requests make a stop short. */
int  radio_start_chunks(int antennas, uint32_t flags, unsigned frames);
/* Receive gain in dB on the radio's own scale. While streaming a change costs no samples (a few lines); at 20 MHz about
 * one in 500-1000 stalls the radio, which then restarts (radio.c) */
#define RADIO_GAIN_MIN  (-40)
#define RADIO_GAIN_MAX  40
#define RADIO_GAIN_NONE 1000
void radio_gain(int db);
void radio_gain_again(int db);          /* with a new window even if it is the gain last asked for: the radio has changed it since */
/* The oldest frame not taken yet (NULL after timeout_ms); valid until radio_done(). */
radio_frame_t *radio_next(int timeout_ms);
#if TG_TUNE_LAYOUT == 2
#define RADIO_START_MS  8000            /* a stream's first answer: the hook may change the bandwidth and tune, 4 s at the most, and try again */
#define RADIO_FIRST_MS  RADIO_START_MS  /* so long the search waits for a stream's first frame */
#else
#define RADIO_START_MS  1000
#define RADIO_FIRST_MS  300
#endif
void radio_done(void);
/* From now on every frame goes to `take` in the radio's own thread, as soon as it is there and without a copy; it is valid until
 * `take` returns. NULL when the stream has ended. One thread less to wake, 7600 times a second with small pieces */
void radio_direct(void (*take)(radio_frame_t *));
int  radio_small(void);                 /* the stream comes in small pieces (IQP_F_CP_OFFLOAD); it can stop doing so, then whole frames go to
                                         * radio_next */
/* Where the picture's fields are, so that the radio can look at the headband's antennas in the blanking (headband.h):
 * line 0 of one at `at` in the stream `run`, one every `len16` * 16 samples, or HB_NONE, HB_FREE */
void radio_fields(uint32_t run, uint32_t at, uint32_t len16);
void radio_stats(radio_stats_t *s);
void radio_stop(void);                  /* stream off, the O4 search runs again */
void radio_close(void);                 /* stop, and the stock channels back */
void radio_close_tuned(void);           /* stop and let go as it is: tuned channel and gain stay for the next child */
uint64_t now_us(void);
#endif
