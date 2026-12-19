// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * audience.c: hops over up to eight analog channels and shows each as a small picture.
 *
 * One radio, one channel at a time (a capture spans 10 MHz): for each tile the hop loop does what the search's video
 * check does (scan.c): radio_gain, radio_tune, radio_start on the best antenna's phase bytes, the decoder until one
 * clear field is out or the dwell ends, radio_stop. The field is box-scaled to a 320x240 NV12 tile in a memfd ring
 * that other processes map. A tile that finds no sync keeps its last picture, marked stale.
 *
 *   main thread    hop, decode (real-time, as the picture's workers)
 *   service thread sockets, the mosaic for Screen Cast, the status file (normal priority: it may wait for flash)
 *
 * The decode thread never waits for a client: it writes the ring and nothing else is shared with the service thread.
 */
#define _GNU_SOURCE
#include "audience.h"
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>
#include "audtile.h"
#include "cast.h"
#include "fm_cvbs_demod.h"
#include "radio.h"
#include "scan.h"
#include "settings.h"
#include "tg_contract.h"
#include "video.h"
#include "../files_lock.h"
#include "../gen/tg_analog_contract.h"

#ifndef MFD_CLOEXEC
#define MFD_CLOEXEC 0x0001u
#endif

/* The values are contract.json's "audience" (gen/tg_analog_contract.h); audtile.h's copies of the shared ones are checked here. */
_Static_assert(AUD_MAGIC == TG_AUDIENCE_MAGIC && AUD_VERSION == TG_AUDIENCE_VERSION, "audtile.h: magic and version");
_Static_assert(AUD_TILES_MAX == TG_AUDIENCE_TILES_MAX && AUD_CLIENTS_MAX == TG_AUDIENCE_CLIENTS_MAX, "audtile.h: tiles and clients");
_Static_assert(AUD_W == TG_AUDIENCE_WIDTH && AUD_H == TG_AUDIENCE_HEIGHT, "audtile.h: tile size");

#ifndef AUD_MIN_HOP_MS                  /* the host test's pretended radio is a few ms away */
#define AUD_MIN_HOP_MS TG_AUDIENCE_MIN_HOP_MS
#endif
#ifndef AUD_IDLE_MS                     /* no grid app and no Screen Cast viewer for this long ends the audience */
#define AUD_IDLE_MS 5000
#endif
#ifndef AUD_SETTINGS                    /* the host test points this at its own settings file */
#define AUD_SETTINGS TG_PATH_CONFIG "/" SETTINGS_FILE
#endif

#define PRIO_WORK     36                /* view.c's decoder and scaler: under the radio's reader, over DJI's threads */
#define PIECE         4096              /* samples a call, as scan.c; under the vertical blanking, so a field's end is seen before the next one is drawn over it */
#define FIELD_LINES   200               /* line syncs a field needs to count as seen (view.c field_end) */
#define GAIN_WAIT_MAX 256               /* frames waiting for a gapless gain change, as scan.c */
#define PEAKS_MAX     256
#define CAP_MS        600               /* wall time a visit may take after its start, whatever the samples say */
#define STATUS_MAX_MS 3000              /* the status file is written once a round, and at least this often */
#define LOG_MS        10000
#define ALIVE_MS      1000              /* service.c ends a child whose analog.status is older than 6 s */
#define EARLY_MS      8                 /* no sync by here: no picture on the channel (aud_no_signal) */
/* L1C takes a tune on a ~169 ms step: a visit whose work after the settle passes ~135 ms waits a whole further step
 * (hop120: ~300 ms). The dwell stays inside; a visit past this is counted in the log. */
#define SLOW_VISIT_MS 250
#define CHUNK_FRAMES  4                 /* frames a stream request: radio_stop waits out two requests, so keep them short */

static struct {
    aud_tile_t tile[AUD_TILES_MAX];
    int tiles;
    uint8_t *map;
    int fd, listen_fd, wake[2];         /* teardown wakes the service thread out of its poll */
    char sock[300], status[300], cmd[300], conf[300], alive[300], pick[300];
    pthread_t th;
    _Atomic int quit;                   /* the service thread ends */
    _Atomic int end;                    /* a pick or a stop: the hop loop ends */
    _Atomic int round_hop_ms;
    _Atomic int sel_want;               /* a slot the ring just moved to: visit it after this one, not a round later */
    _Atomic int pick_want;              /* a picked slot + 1: tune there before leaving, for the picture */
    _Atomic int leave_tuned;            /* a pick or a stop: the picture child takes the radio tuned, not parked */
    _Atomic unsigned visits;            /* the hop loop's progress: the service's watchdog is told only while it moves */
} A;

static int64_t mono_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

/* ---- sockets: the ring handed to a client, and its control lines ---- */
static int listen_on(const char *path) {
    int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd < 0) return -1;
    struct sockaddr_un addr;
    memset(&addr, 0, sizeof addr);
    addr.sun_family = AF_UNIX;
    if (strlen(path) >= sizeof addr.sun_path) { close(fd); return -1; }
    memcpy(addr.sun_path, path, strlen(path) + 1);
    unlink(path);
    if (bind(fd, (struct sockaddr *)&addr, sizeof addr) < 0 || listen(fd, AUD_CLIENTS_MAX) < 0) {
        fprintf(stderr, "audience: %s: %s\n", path, strerror(errno));
        close(fd);
        return -1;
    }
    return fd;
}

static int send_ring(int fd) {
    char one = '1';
    struct iovec iov = { &one, 1 };
    union { char buf[CMSG_SPACE(sizeof(int))]; struct cmsghdr align; } cb;
    memset(&cb, 0, sizeof cb);
    struct msghdr m;
    memset(&m, 0, sizeof m);
    m.msg_iov = &iov;
    m.msg_iovlen = 1;
    m.msg_control = cb.buf;
    m.msg_controllen = sizeof cb.buf;
    struct cmsghdr *c = CMSG_FIRSTHDR(&m);
    c->cmsg_level = SOL_SOCKET;
    c->cmsg_type = SCM_RIGHTS;
    c->cmsg_len = CMSG_LEN(sizeof(int));
    memcpy(CMSG_DATA(c), &A.fd, sizeof(int));
    return sendmsg(fd, &m, MSG_NOSIGNAL) == 1 ? 0 : -1;
}

/* What channels.c's tune_channel writes next to its command: the channel that a reopen and a reboot come back to.
 * The picture's service reads it only when the audience stops, so it is written after the command, as there. */
static int remember(const aud_tile_t *t) {
    static char cur[16384], out[16384 + 256];
    char band[2] = { t->band, 0 }, ch[16], mhz[16];
    snprintf(ch, sizeof ch, "%d", t->ch - 1);               /* 0-based in the file, 1-based on the wire */
    snprintf(mhz, sizeof mhz, "%d", t->mhz);
    const char *const kv[][2] = { { "mode", "1" }, { "band", band }, { "channel", ch }, { "freq_mhz", mhz }, { "locked", "1" } };
    const int lock = files_lock(A.conf);
    if (lock < 0) return -1;
    int rc = -1;
    FILE *f = fopen(A.conf, "r");
    size_t n = f ? fread(cur, 1, sizeof cur, f) : 0;
    const int readable = f ? !ferror(f) && n < sizeof cur - 1 : files_missing(A.conf);
    if (f) fclose(f);
    cur[n] = 0;
    const int len = readable ? aud_conf_set(cur, kv, 5, out, sizeof out) : -1;   /* an unreadable conf stays as it is */
    if (len >= 0 && files_replace(A.conf, out, (size_t)len) == 0) rc = 0;
    close(lock);
    return rc;
}

static void control(const char *line) {
    int slot = 0;
    char cmd[128];
    switch (aud_ctl_parse(line, A.tiles, &slot)) {
    case AUD_CTL_SEL:
        atomic_store_explicit(&aud_hdr(A.map)->selected, (uint32_t)slot, memory_order_relaxed);
        atomic_store(&A.sel_want, slot);
        break;
    case AUD_CTL_PICK: {
        /* First what the picture child's warm start hangs on: the service takes the command up within 20 ms and may
         * end us before the flash writes below are done. Not undone but on a command that was not written. */
        atomic_store(&A.pick_want, slot + 1);
        atomic_store(&A.leave_tuned, 1);
        /* the tile as the grid last showed it, for the picture child to put on the panel until it locks */
        if (A.pick[0]) {
            static uint8_t hand[AUD_TILE_BYTES], file[sizeof(aud_pick_t)];
            aud_slot_t m;
            if (aud_ring_read(A.map, slot, &m, hand) == 0 && m.state != AUD_NONE) {
                aud_pick_format(file, A.tile[slot].mhz, A.tile[slot].band, A.tile[slot].ch, hand);
                if (files_replace(A.pick, (const char *)file, sizeof file) != 0) fprintf(stderr, "audience: the tile was not saved for the picture\n");
            }
        } else fprintf(stderr, "audience: the tile was not saved for the picture\n");
        aud_pick_line(&A.tile[slot], cmd, sizeof cmd);
        if (cmd_append(A.cmd, cmd) == 0) {
            fprintf(stderr, "audience: t=%lld picked %c%d %d MHz\n", (long long)mono_ms(), A.tile[slot].band, A.tile[slot].ch, A.tile[slot].mhz);
            if (remember(&A.tile[slot]) != 0) fprintf(stderr, "audience: %c%d was not saved\n", A.tile[slot].band, A.tile[slot].ch);
            atomic_store(&A.end, 1);
        } else {
            atomic_store(&A.pick_want, 0);
            atomic_store(&A.leave_tuned, 0);
            fprintf(stderr, "audience: pick: %s was not written\n", A.cmd);
        }
        break;
    }
    case AUD_CTL_STOP:
        if (cmd_append(A.cmd, "audience stop") == 0) {
            fprintf(stderr, "audience: t=%lld stop\n", (long long)mono_ms());
            atomic_store(&A.leave_tuned, 1);
            atomic_store(&A.end, 1);
        } else fprintf(stderr, "audience: stop: %s was not written\n", A.cmd);
        break;
    default:
        break;
    }
}

/* ---- the mosaic and the status file ---- */
static field_t M;                       /* 640x240: the grid */

static void mosaic(void) {
    static uint8_t px[AUD_TILE_BYTES];
    uint8_t *fy = &M.y[0][0], *fcb = &M.c[0][0][0], *fcr = &M.c[1][0][0];
    uint64_t pts = 0;
    aud_mosaic_clear(fy, fcb, fcr);
    for (int i = 0; i < A.tiles; i++) {
        aud_slot_t m;
        if (aud_ring_read(A.map, i, &m, px) != 0 && aud_ring_read(A.map, i, &m, px) != 0) continue;
        aud_mosaic_place(fy, fcb, fcr, A.tiles, i, px);
        if (m.pts_us > pts) pts = m.pts_us;
    }
    const uint32_t sel = atomic_load_explicit(&aud_hdr(A.map)->selected, memory_order_relaxed);
    if (sel < (uint32_t)A.tiles) aud_mosaic_frame(fy, fcb, fcr, A.tiles, (int)sel);
    M.h = AUD_FIELD_H;
    M.lower = 0;
    cast_publish(&M, pts ? pts : cast_now_us(), 1);
}

static void write_status(void) {
    aud_row_t rows[AUD_TILES_MAX];
    char text[1024];
    const uint64_t now = cast_now_us();
    for (int i = 0; i < A.tiles; i++) {
        aud_slot_t m;
        int ok = 0;
        for (int k = 0; k < 3 && !ok; k++) ok = aud_ring_read(A.map, i, &m, NULL) == 0;
        if (!ok) {                      /* never written, or busy: its name is all it has */
            memset(&m, 0, sizeof m);
            m.band = (uint8_t)A.tile[i].band; m.ch = (uint8_t)A.tile[i].ch; m.mhz = (uint16_t)A.tile[i].mhz;
            m.dbm = -120;
        }
        rows[i] = (aud_row_t){ (char)m.band, m.ch, m.mhz, m.state, m.standard, m.dbm,
                               m.state != AUD_NONE && m.pts_us && now > m.pts_us ? (int)((now - m.pts_us) / 1000) : 0 };
    }
    const aud_hdr_t *h = aud_hdr(A.map);
    const int n = aud_status_format(text, sizeof text, A.tiles, atomic_load_explicit(&h->cycle, memory_order_relaxed),
                                    (int)atomic_load_explicit(&h->selected, memory_order_relaxed), atomic_load(&A.round_hop_ms), rows);
    if (n > 0) files_replace(A.status, text, (size_t)n);
}

static void *service_thread(void *unused) {
    (void)unused;
    int cl[AUD_CLIENTS_MAX], len[AUD_CLIENTS_MAX], n = 0;
    char buf[AUD_CLIENTS_MAX][80];
    int64_t next_mosaic = 0, status_at = 0, alive_at = 0, seen_at = mono_ms();
    unsigned status_cycle = ~0u, visits = 0;
    while (!atomic_load(&A.quit)) {
        struct pollfd pf[2 + AUD_CLIENTS_MAX];
        pf[0] = (struct pollfd){ .fd = A.listen_fd, .events = POLLIN };
        pf[1] = (struct pollfd){ .fd = A.wake[0], .events = POLLIN };
        for (int i = 0; i < n; i++) pf[2 + i] = (struct pollfd){ .fd = cl[i], .events = POLLIN };
        const int polled = n;
        if (poll(pf, (nfds_t)(2 + polled), 50) > 0) {
            if (pf[1].revents & POLLIN) { char b[16]; while (read(A.wake[0], b, sizeof b) > 0) { } }
            for (int i = polled - 1; i >= 0; i--) {         /* downwards: a removed client is replaced by one already handled */
                if (!(pf[2 + i].revents & (POLLIN | POLLHUP | POLLERR | POLLNVAL))) continue;
                const ssize_t r = recv(cl[i], buf[i] + len[i], sizeof buf[i] - 1 - (size_t)len[i], MSG_DONTWAIT);
                if (r > 0) {
                    len[i] += (int)r;
                    char *nl;
                    while ((nl = memchr(buf[i], '\n', (size_t)len[i]))) {
                        *nl = 0;
                        if (nl > buf[i] && nl[-1] == '\r') nl[-1] = 0;
                        control(buf[i]);
                        len[i] -= (int)(nl + 1 - buf[i]);
                        memmove(buf[i], nl + 1, (size_t)len[i]);
                    }
                    if (len[i] >= (int)sizeof buf[i] - 1) len[i] = 0;     /* a line that long is nobody's */
                    continue;
                }
                if (r < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) && !(pf[2 + i].revents & (POLLHUP | POLLERR | POLLNVAL))) continue;
                close(cl[i]);
                --n;
                cl[i] = cl[n]; len[i] = len[n]; memcpy(buf[i], buf[n], sizeof buf[i]);
            }
            if (pf[0].revents & POLLIN) {
                const int fd = accept4(A.listen_fd, NULL, NULL, SOCK_CLOEXEC | SOCK_NONBLOCK);
                if (fd >= 0) {
                    if (n >= AUD_CLIENTS_MAX || send_ring(fd) < 0) close(fd);
                    else { cl[n] = fd; len[n] = 0; n++; }
                }
            }
        }
        const int64_t now = mono_ms();
        /* Nobody to look at the tiles: the app left without a stop (killed, or the service restarted a dead child
         * after it closed), and the radio would hop under a black plane for ever. A cast viewer counts as someone,
         * as it can pick. The start counts too, for the app to connect. */
        if (n > 0 || cast_wanted()) seen_at = now;
        else if (now - seen_at >= AUD_IDLE_MS && !atomic_load(&A.end)) {
            fprintf(stderr, "audience: t=%lld nobody is looking: back to the picture\n", (long long)now);
            atomic_store(&A.leave_tuned, 1);
            atomic_store(&A.end, 1);
        }
        if (cast_wanted() && now >= next_mosaic) {
            next_mosaic = now + 1000 / TG_AUDIENCE_MOSAIC_FPS;
            mosaic();
        }
        /* from this thread, which may wait for flash: a hop loop that hangs stops the touches, and the service kills us */
        const unsigned seen = atomic_load_explicit(&A.visits, memory_order_relaxed);
        if (seen != visits && now - alive_at >= ALIVE_MS) {
            visits = seen;
            alive_at = now;
            utimensat(AT_FDCWD, A.alive, NULL, 0);
        }
        const unsigned cycle = atomic_load_explicit(&aud_hdr(A.map)->cycle, memory_order_relaxed);
        if (cycle != status_cycle || now - status_at >= STATUS_MAX_MS) {
            status_cycle = cycle;
            status_at = now;
            write_status();
        }
    }
    for (int i = 0; i < n; i++) close(cl[i]);
    return NULL;
}

/* ---- the hop loop ---- */
static fm_cvbs_demod_t D;
static uint8_t g_px[AUD_TILE_BYTES];    /* the visit's tile: its clear fields blended into what the channel showed */
static uint8_t g_field[AUD_TILE_BYTES]; /* one clear field, scaled */
typedef struct { aud_blend_t bl; int std; } tile_pic_t;
static tile_pic_t g_pic[AUD_TILES_MAX];  /* each tile's blend; bss, not stack: 230 KB each */

static struct { int last_mhz, last_gain, colour; int64_t last_tune_ms; } H = { .last_gain = RADIO_GAIN_NONE };

typedef struct {
    int failed;                         /* radio_tune or radio_start refused */
    int frames;                         /* frames taken: 0, and the radio gave nothing */
    int early;                          /* no line sync in the first EARLY_MS of samples: the visit was cut short */
    int good, std;                      /* clear fields seen; 1 NTSC, 2 PAL */
    int resets;                         /* of those, fields that started the tile over (another scene) */
    double level;                       /* the peaks' median on scan.c's scale; 0 when there were none */
    int hop_ms, visit_ms;               /* tune + start; the whole visit */
    int tune_ms;                        /* of hop_ms, the hook's wait for L1C to move the radio (radio_stats_t.tune_ms) */
    unsigned restarts;
} visit_t;

static int cmp_int(const void *a, const void *b) {
    const int x = *(const int *)a, y = *(const int *)b;
    return (x > y) - (x < y);
}

static int clamp_gain(int g) { return g < RADIO_GAIN_MIN ? RADIO_GAIN_MIN : g > RADIO_GAIN_MAX ? RADIO_GAIN_MAX : g; }

/* scan.c video()'s loop: the decoder on 4096 samples at a time, lost ones skipped over. Every clear field is blended
 * into b and the result is in g_px. Stops with `want` clear fields, at dwell_ms of samples, or CAP_MS of wall time. */
static visit_t visit(const aud_tile_t *t, tile_pic_t *b, int gain, int want, uint32_t dwell_ms, const volatile int *stop) {
    visit_t v = { 0 };
    const int64_t begin = mono_ms();
    /* the decoder is made ready while the radio is still being waited for: a hop costs no more for it */
    memset(&D, 0, sizeof D);
    fm_cvbs_init(&D, RADIO_RATE, H.colour);
    D.no_weak = 1;
    const int need_reopen = H.last_mhz == t->mhz && H.last_gain != gain;
    const int64_t wait = aud_hop_wait_ms(H.last_tune_ms, mono_ms(), AUD_MIN_HOP_MS);
    if (wait > 0) usleep((useconds_t)wait * 1000);
    const int64_t tuned = mono_ms();
    H.last_tune_ms = tuned;
    radio_gain(gain);
    if (radio_tune(t->mhz) < 0 || radio_start_chunks(RADIO_ALL, RADIO_FLAGS, CHUNK_FRAMES) < 0) {
        v.failed = 1;
        v.visit_ms = (int)(mono_ms() - begin);
        return v;
    }
    H.last_mhz = t->mhz;
    H.last_gain = gain;
    v.hop_ms = (int)(mono_ms() - tuned);

    uint32_t prev_epoch = 0, samples = 0;
    int wait_epoch = 0, waited = 0, peaks[PEAKS_MAX], np = 0;
    if (need_reopen) {
        radio_frame_t *f0 = radio_next(300);
        if (f0) {
            prev_epoch = f0->gain_epoch;
            if (f0->gain != RADIO_GAIN_NONE) {
                wait_epoch = 1;
                radio_gain_again(gain);
            }
            radio_done();
        }
    }
    const uint32_t dwell = RADIO_RATE / 1000 * dwell_ms;
    const uint32_t early_samples = RADIO_RATE / 1000 * EARLY_MS;
    uint32_t hs0 = D.hsync_count;
    uint64_t jumps = 0, steps = 0;
    int done = 0;
    while (samples < dwell && !done && !*stop && !atomic_load(&A.end) && mono_ms() - tuned < CAP_MS) {
        radio_frame_t *f = radio_next(100);
        if (!f) {
            if (mono_ms() - tuned >= 300 && !v.frames) break;      /* nothing at all: the radio is not giving samples */
            continue;
        }
        const int fg = f->gain;
        const int match = (fg == RADIO_GAIN_NONE) || (fg == gain && (!wait_epoch || f->gain_epoch != prev_epoch));
        if (!match) {
            radio_done();
            if (++waited >= GAIN_WAIT_MAX) break;
            continue;
        }
        wait_epoch = 0;
        v.frames++;
        if (f->u.h.n && np < PEAKS_MAX) peaks[np++] = f->u.h.peak;
        if (f->u.h.lost) {
            fm_cvbs_skip(&D, f->u.h.lost);
            jumps = steps = 0;
            hs0 = D.hsync_count;
        }
        const uint32_t n = f->u.h.n;
        for (uint32_t o = 0; o < n && !done;) {
            const uint32_t k = n - o < PIECE ? n - o : PIECE;
            const uint8_t *ph = f->u.bytes + sizeof f->u.h + o;
            jumps += noise_steps(ph, (int)k);
            steps += k;
            const int ends = fm_cvbs_process_phase8(&D, ph, k);
            o += k;
            if (ends <= 0) continue;
            const unsigned lines = D.hsync_count - hs0;
            const int clear = ends == 1 && lines > FIELD_LINES && jumps * 100u < steps * NOISE_CLEAR;
            hs0 = D.hsync_count;
            jumps = steps = 0;
            if (!clear) continue;
            aud_scale_nv12(&D.out_y[0][0], &D.out_c[0][0][0], &D.out_c[1][0][0], D.out_h == 288 ? 288 : 240, g_field);
            const int std = D.out_h == 288 ? 2 : 1;
            if (b->std != std) b->bl.n = 0;
            b->std = std;
            v.resets += aud_blend_field(&b->bl, g_field, g_px);
            v.std = std;
            if (++v.good >= want) done = 1;
        }
        samples += n;
        radio_done();
        if (!done && aud_no_signal(samples, early_samples, D.hsync_locked, D.hsync_count, D.hsync_on_time)) {
            v.early = 1;
            done = 1;
        }
    }
    radio_stats_t rs;
    radio_stats(&rs);
    v.restarts = rs.restarts;
    v.tune_ms = (int)rs.tune_ms;
    radio_stop();
    if (np) {
        qsort(peaks, (size_t)np, sizeof *peaks, cmp_int);
        v.level = aud_level_norm(peaks[np / 2], gain);
    }
    v.visit_ms = (int)(mono_ms() - begin);
    return v;
}

static void first_in_line(int prio) {
    const struct sched_param sp = { .sched_priority = prio };
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) setpriority(PRIO_PROCESS, 0, -10);
}

static char *slurp(const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) return NULL;
    char *b = malloc(65536);
    size_t n = b ? fread(b, 1, 65535, f) : 0;
    fclose(f);
    if (b) b[n] = 0;
    return b;
}

static void teardown(int have_thread) {
    atomic_store(&A.quit, 1);
    if (A.wake[1] >= 0 && write(A.wake[1], "x", 1) < 0) { }
    if (have_thread) pthread_join(A.th, NULL);
    if (A.wake[0] >= 0) close(A.wake[0]);
    if (A.wake[1] >= 0) close(A.wake[1]);
    A.wake[0] = A.wake[1] = -1;
    cast_close();
    if (A.listen_fd >= 0) close(A.listen_fd);
    if (A.sock[0]) unlink(A.sock);
    if (A.status[0]) unlink(A.status);
    if (A.map) munmap(A.map, AUD_MAP_SIZE);
    if (A.fd >= 0) close(A.fd);
}

int audience_run(const char *dir, const char *run, const volatile int *stop) {
    memset(&A, 0, sizeof A);
    A.fd = A.listen_fd = -1;
    A.wake[0] = A.wake[1] = -1;
    A.sel_want = -1;
    A.pick_want = 0;
    A.leave_tuned = 0;
    snprintf(A.sock, sizeof A.sock, "%s/%s", run, TG_AUDIENCE_SOCKET);
    snprintf(A.status, sizeof A.status, "%s/%s", run, TG_AUDIENCE_STATUS);
    snprintf(A.cmd, sizeof A.cmd, "%s/analog.cmd", dir);
    snprintf(A.conf, sizeof A.conf, "%s/analog.conf", dir);
    snprintf(A.alive, sizeof A.alive, "%s/analog.status", dir);
    snprintf(A.pick, sizeof A.pick, "%s/%s", run, AUD_PICK_FILE);
    char path[300];
    char *conf_text = slurp(A.conf);                    /* the state file: mode and the remembered channel */
    snprintf(path, sizeof path, "%s", AUD_SETTINGS);
    char *set_text = slurp(path);                       /* the mod's settings: channels, dwell and colour */
    snprintf(path, sizeof path, "%s/scan-results.txt", dir);
    char *scan_text = slurp(path);
    aud_conf_t conf;
    aud_conf_reset(&conf);
    aud_conf_parse(conf_text, &conf);
    aud_conf_parse_settings(set_text, &conf);
    A.tiles = aud_tiles_build(conf.src, scan_text, conf.rem_band, conf.rem_ch0, A.tile);
    free(conf_text);
    free(set_text);
    free(scan_text);
    if (A.tiles < 1) { fprintf(stderr, "audience: no channel to show\n"); return 1; }
    H = (typeof(H)){ .last_gain = RADIO_GAIN_NONE, .colour = conf.colour };
    /* Every clear field in the dwell goes into the tile: the visit costs the same L1C step either way (hop120) */
    const int want = 1 << 20;
    memset(g_pic, 0, sizeof g_pic);
    const uint32_t dwell = conf.smooth ? TG_AUDIENCE_DWELL_SMOOTH_MS : TG_AUDIENCE_DWELL_MS;
    int first = 0;                      /* the tile the grid starts on: the channel that was on */
    for (int i = 0; i < A.tiles && conf.rem_band >= 0; i++)
        if (A.tile[i].band == ANALOG_BAND_LETTER[conf.rem_band] && A.tile[i].ch == conf.rem_ch0 + 1) first = i;

    if (radio_open() < 0) return 1;

    A.fd = (int)syscall(SYS_memfd_create, "tg-analog-audience", MFD_CLOEXEC);
    if (A.fd < 0 || ftruncate(A.fd, (off_t)AUD_MAP_SIZE) < 0 ||
        (A.map = mmap(NULL, AUD_MAP_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, A.fd, 0)) == MAP_FAILED) {
        fprintf(stderr, "audience: ring: %s\n", strerror(errno));
        A.map = NULL;
        teardown(0);
        radio_close();
        return 1;
    }
    aud_ring_init(A.map, A.tiles, A.tile);
    atomic_store_explicit(&aud_hdr(A.map)->selected, (uint32_t)first, memory_order_relaxed);
    if ((A.listen_fd = listen_on(A.sock)) < 0) {
        teardown(0);
        radio_close();
        return 1;
    }
    char cast_path[300];
    snprintf(cast_path, sizeof cast_path, "%s/%s", run, TG_CAST_SOCKET);
    if (cast_open(cast_path, 0) < 0) fprintf(stderr, "audience: no mosaic for Screen Cast\n");
    if (pipe2(A.wake, O_CLOEXEC | O_NONBLOCK) < 0) {
        teardown(0);
        radio_close();
        return 1;
    }
    /* before first_in_line: the service thread is not real-time */
    if (pthread_create(&A.th, NULL, service_thread, NULL) != 0) {
        teardown(0);
        radio_close();
        return 1;
    }
    first_in_line(PRIO_WORK);
    fprintf(stderr, "audience: t=%lld %d tiles, %s, %s, %u ms a visit at most\n", (long long)mono_ms(), A.tiles,
            conf.smooth ? "smooth" : "snapshot", conf.colour ? "colour" : "luma", dwell);

    int gain[AUD_TILES_MAX], have[AUD_TILES_MAX] = { 0 }, slot = 0, rc = 0, empty = 0;
    for (int i = 0; i < A.tiles; i++) gain[i] = clamp_gain(A.tile[i].level > 0 ? aud_gain_for(A.tile[i].level) : AUD_SCAN_GAIN);
    /* A tile that misses backs off to every 2nd, then 4th sweep; a tile with a picture is looked at every sweep. */
    int streak[AUD_TILES_MAX] = { 0 };
    unsigned due[AUD_TILES_MAX] = { 0 }, sweep = 0;
    aud_slot_t head[AUD_TILES_MAX];             /* each tile's head as the writer last wrote it */
    for (int i = 0; i < A.tiles; i++) memcpy(&head[i], aud_slot(A.map, i), sizeof head[i]);

    struct { unsigned hops, fields, misses, restarts, slow; uint64_t hop_sum, visit_sum, tune_sum; unsigned hop_max; } S = { 0 };
    int64_t log_at = mono_ms();
    int round_hops = 0, round_sum = 0, visited = 0;     /* visited: this sweep had a tile due (cycle counts those) */
    while (!*stop && !atomic_load(&A.end)) {
        if (due[slot] > sweep) {                    /* skipped this sweep: no time passes here */
            if (++slot == A.tiles) {
                slot = 0;
                sweep++;
                if (visited) {
                    if (round_hops) atomic_store(&A.round_hop_ms, round_sum / round_hops);
                    round_hops = round_sum = 0;
                    atomic_fetch_add_explicit(&aud_hdr(A.map)->cycle, 1, memory_order_release);
                    visited = 0;
                }
            }
            continue;
        }
        const visit_t v = visit(&A.tile[slot], &g_pic[slot], gain[slot], want, dwell, stop);
        if (*stop || atomic_load(&A.end)) break;
        atomic_fetch_add_explicit(&A.visits, 1, memory_order_relaxed);
        S.hops++;
        S.visit_sum += (uint64_t)v.visit_ms;
        S.restarts += v.restarts;
        if (v.visit_ms > SLOW_VISIT_MS) S.slow++;
        if (!v.failed) {
            S.hop_sum += (uint64_t)v.hop_ms;
            S.tune_sum += (uint64_t)v.tune_ms;
            if ((unsigned)v.hop_ms > S.hop_max) S.hop_max = (unsigned)v.hop_ms;
            round_hops++;
            round_sum += v.hop_ms;
        }
        /* a radio that gave nothing for a whole round needs a new load, as for a search that measures nothing */
        empty = v.failed || !v.frames ? empty + 1 : 0;
        if (empty >= (A.tiles > 2 ? A.tiles : 2)) {
            fprintf(stderr, "audience: t=%lld the radio gave nothing\n", (long long)mono_ms());
            rc = SCAN_DEAF;
            break;
        }
        aud_slot_t *m = &head[slot];
        m->hop_ms = (uint32_t)v.hop_ms;
        if (v.level > 0) {
            m->dbm = (int8_t)aud_dbm(v.level);
            gain[slot] = clamp_gain(aud_gain_for(v.level));
        }
        if (v.good) {
            have[slot] = 1;
            S.fields++;
            m->state = AUD_LIVE;
            m->standard = (uint8_t)v.std;
            m->pts_us = cast_now_us();
            aud_ring_write(A.map, slot, m, g_px);
        } else {
            if (!v.failed) S.misses++;
            m->state = have[slot] ? AUD_STALE : AUD_NONE;
            aud_ring_write(A.map, slot, m, NULL);
        }
        if (v.good) streak[slot] = 0;
        else if (!v.failed && streak[slot] < 2) streak[slot]++;
        due[slot] = sweep + (1u << streak[slot]);
        visited = 1;
        const int sw = atomic_exchange(&A.sel_want, -1);
        if (sw >= 0 && sw < A.tiles && sw != slot) {
            slot = sw;                      /* the ring moved: show that channel next, even if it is backed off */
            if (due[slot] > sweep) due[slot] = sweep;
        } else if (++slot == A.tiles) {
            slot = 0;
            sweep++;
            if (round_hops) atomic_store(&A.round_hop_ms, round_sum / round_hops);
            round_hops = round_sum = 0;
            atomic_fetch_add_explicit(&aud_hdr(A.map)->cycle, 1, memory_order_release);
            visited = 0;
        }
        const int64_t now = mono_ms();
        if (now - log_at >= LOG_MS) {
            fprintf(stderr, "audience: t=%lld %d tiles, %u hops, hop ms mean %.0f (radio wait %.0f) max %u, visit ms mean %.0f, %u fields, %u misses, %u slow visits, %u radio restarts\n",
                    (long long)now, A.tiles, S.hops, S.hops ? (double)S.hop_sum / S.hops : 0.0, S.hops ? (double)S.tune_sum / S.hops : 0.0, S.hop_max, S.hops ? (double)S.visit_sum / S.hops : 0.0,
                    S.fields, S.misses, S.slow, S.restarts);
            memset(&S, 0, sizeof S);
            log_at = now;
        }
    }
    fprintf(stderr, "audience: t=%lld end\n", (long long)mono_ms());
    /* A pick or a stop is followed straight away by the picture child: leave the radio on the picked channel, tuned
     * and with our gain, instead of restoring the stock gains and parking it, only for the picture to tune again. */
    const int swept = atomic_load(&A.leave_tuned) && rc == 0;
    const int ps = atomic_load(&A.pick_want) - 1;
    if (swept && ps >= 0 && ps < A.tiles && H.last_mhz != A.tile[ps].mhz) {
        const int64_t wait = aud_hop_wait_ms(H.last_tune_ms, mono_ms(), AUD_MIN_HOP_MS);
        if (wait > 0) usleep((useconds_t)wait * 1000);
        H.last_tune_ms = mono_ms();
        radio_gain(gain[ps]);
        if (radio_tune(A.tile[ps].mhz) == 0) { H.last_mhz = A.tile[ps].mhz; H.last_gain = gain[ps]; }
    }
    teardown(1);
    if (swept) {
        radio_close_tuned();
        fprintf(stderr, "audience: t=%lld left tuned %d MHz\n", (long long)mono_ms(), H.last_mhz);
    } else radio_close();
    fprintf(stderr, "audience: t=%lld ended\n", (long long)mono_ms());
    return rc;
}
