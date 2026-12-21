// SPDX-License-Identifier: AGPL-3.0-or-later
#include "standby.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "fm_cvbs_demod.h"
#include "radio.h"
#include "scan.h"
#include "settings.h"
#include "tg_contract.h"
#include "../files_lock.h"
#include "../gen/tg_analog_contract.h"

#define GAIN_START   20                 /* view.c GAIN_FAST_START: a window the radio can follow the level in */
#define CHUNK_FRAMES 4                  /* short requests make radio_stop short (audience.c) */
#define PIECE        4096
#define DEAF_MAX     3                  /* bursts in a row without a frame: the radio needs a new load */
#define STATUS_MS    3000               /* analog.status is on flash; the service ends a child silent for 6 s */
#define NAP_MS       50                 /* between bursts, the longest a stop waits */
#define LOG_BURSTS   30                 /* a log line for so many bursts */

static int64_t mono_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return ((int64_t)t.tv_sec * 1000) + (t.tv_nsec / 1000000);
}

static fm_cvbs_demod_t D;

/* Lines whose sync came on time in one burst; -1 the radio refused, -2 no frame came */
static int burst(int mhz, uint32_t flags, const volatile int *stop)
{
    const uint32_t settle = RADIO_RATE / 1000 * TG_POWER_SETTLE_MS;
    const uint32_t listen = RADIO_RATE / 1000 * TG_POWER_LISTEN_MS;
    uint32_t samples = 0;
    uint32_t on_time0 = 0;
    int frames = 0;
    memset(&D, 0, sizeof D);
    fm_cvbs_init(&D, RADIO_RATE, 0);
    if (radio_tune(mhz) < 0 || radio_start_chunks(RADIO_ALL, flags, CHUNK_FRAMES) < 0) {
        return -1;
    }
    while (samples < settle + listen && !*stop) {
        radio_frame_t *f = radio_next(frames ? 100 : RADIO_FIRST_MS);
        if (!f) {
            break;
        }
        frames++;
        if (f->u.h.lost) {
            fm_cvbs_skip(&D, f->u.h.lost);
        }
        const uint32_t n = f->u.h.n;
        for (uint32_t o = 0; o < n; o += PIECE) {
            fm_cvbs_process_phase8(&D, f->u.bytes + sizeof f->u.h + o, n - o < PIECE ? n - o : PIECE);
        }
        if (samples < settle && samples + n >= settle) {
            on_time0 = D.hsync_on_time;
        }
        samples += n;
        radio_done();
    }
    radio_stop();
    if (!frames) {
        return -2;
    }
    return (int)(D.hsync_on_time - on_time0);
}

static void say(const char *status, const char *name, int mhz, int lines)
{
    char t[160];
    const int n = snprintf(t, sizeof t, "state=standby\nlink=0\nvideo=0\nchannel=%s\nfreq_mhz=%d\nheard=%d\n", name, mhz, lines);
    files_replace(status, t, (size_t)n);
}

static void nap(int64_t until, const volatile int *stop)
{
    while (!*stop && mono_ms() < until) {
        usleep(NAP_MS * 1000);
    }
}

int standby_run(int mhz, const char *status, const char *name, const volatile int *stop)
{
    analog_settings_t set;
    settings_read(TG_PATH_CONFIG "/" SETTINGS_FILE, &set);
    const uint32_t flags = (set.wide ? RADIO_FLAGS_20 : RADIO_FLAGS) | IQP_F_FAST_GAIN;
    if (radio_open() < 0) {
        return 1;
    }
    radio_gain(GAIN_START);
    fprintf(stderr, "standby: t=%lld %s %d MHz, %s MHz wide, a burst every %d ms\n", (long long)mono_ms(), name, mhz,
            set.wide ? "20" : "10", TG_POWER_BURST_MS);
    say(status, name, mhz, 0);
    int hits = 0;
    int deaf = 0;
    int rc = 0;
    int bursts = 0;
    int most = 0;
    int64_t said = mono_ms();
    while (!*stop) {
        const int64_t begun = mono_ms();
        const int lines = burst(mhz, flags, stop);
        if (lines == -1) {
            fprintf(stderr, "standby: the radio refused the burst\n");
            rc = 1;
            break;
        }
        deaf = lines == -2 ? deaf + 1 : 0;
        if (deaf >= DEAF_MAX) {
            fprintf(stderr, "standby: no samples in %d bursts\n", DEAF_MAX);
            rc = SCAN_DEAF;
            break;
        }
        most = lines > most ? lines : most;
        if (++bursts % LOG_BURSTS == 0) {
            fprintf(stderr, "standby: t=%lld %d bursts, at most %d lines on time in the last %d\n", (long long)mono_ms(), bursts,
                    most, LOG_BURSTS);
            most = 0;
        }
        hits = standby_hits(hits, lines, TG_POWER_HEARD_LINES);
        if (hits >= STANDBY_HITS) {
            fprintf(stderr, "standby: t=%lld a signal, %d lines on time\n", (long long)mono_ms(), lines);
            rc = STANDBY_HEARD;
            break;
        }
        if (mono_ms() - said >= STATUS_MS) {
            say(status, name, mhz, lines);
            said = mono_ms();
        }
        if (hits) {
            continue;
        }
        nap(begun + TG_POWER_BURST_MS, stop);
    }
    radio_close_tuned();
    return rc;
}
