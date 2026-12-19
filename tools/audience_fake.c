// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * A host stand-in for the audience child: serves audience.sock as the audience contract says,
 * with moving test tiles, so the grid app can be driven and looked at without goggles.
 *
 *   audience_fake <socket> [--tiles N] [--log FILE] [--silent] [--exit-after-ms N]
 *
 * Slot i is Raceband channel i+1. Slots 0, 1, 4.. are live and move; slot 2 is stale (frozen, written once
 * 12 s ago); slot 3 has no video. Every control line is appended to FILE as received; `pick` and `stop`
 * end it, as they end the child. --silent writes no tile at all, --exit-after-ms closes the socket.
 * Written from the contract, not from the app's code: it keeps its own copy of the layout.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <poll.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#define AUD_W 320
#define AUD_H 240
#define NV12 (AUD_W * AUD_H * 3 / 2)

typedef struct {
    uint32_t magic, version, tiles, width, height, slot_size;
    _Atomic uint32_t selected, cycle;
    uint32_t pad[8];
} hdr_t;
typedef struct {
    _Atomic uint32_t seq;
    uint8_t band, ch;
    uint16_t mhz;
    uint8_t state, standard;
    int8_t dbm;
    uint8_t pad0;
    uint64_t pts_us;
    uint32_t hop_ms;
    uint32_t pad[9];
} slot_t;
_Static_assert(sizeof(hdr_t) == 64 && sizeof(slot_t) == 64, "contract sizes");

static const uint16_t RACEBAND[8] = { 5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917 };
static const uint8_t HUE[8][2] = { { 90, 200 }, { 200, 100 }, { 60, 60 }, { 128, 128 }, { 180, 70 }, { 100, 170 }, { 140, 190 }, { 70, 140 } };

static uint64_t now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

/* A gradient in the slot's hue with a white bar sweeping across it and a block that counts the frames. */
static void paint(uint8_t *nv12, int slot, unsigned frame)
{
    uint8_t *y = nv12, *uv = nv12 + AUD_W * AUD_H;
    const int bar = (int)(frame * 12 % AUD_W), box = (int)(frame % 8);
    for (int r = 0; r < AUD_H; r++)
        for (int c = 0; c < AUD_W; c++) {
            int v = 40 + r * 120 / AUD_H + c * 30 / AUD_W;
            if (c >= bar && c < bar + 10) v = 235;
            if (r < 24 && c >= 8 + box * 20 && c < 24 + box * 20) v = 235;
            y[r * AUD_W + c] = (uint8_t)v;
        }
    for (int r = 0; r < AUD_H / 2; r++)
        for (int c = 0; c < AUD_W / 2; c++) {
            const int on = 2 * c >= bar && 2 * c < bar + 10;
            uv[r * AUD_W + 2 * c] = on ? 128 : HUE[slot][0];
            uv[r * AUD_W + 2 * c + 1] = on ? 128 : HUE[slot][1];
        }
}

static uint8_t *g_map;
static size_t g_slot_size;
static int g_tiles = 4;

static void write_slot(int i, int state, int dbm, uint64_t pts, unsigned frame, int repaint)
{
    slot_t *s = (slot_t *)(g_map + sizeof(hdr_t) + (size_t)i * g_slot_size);
    const uint32_t seq = atomic_load_explicit(&s->seq, memory_order_relaxed);
    atomic_store_explicit(&s->seq, seq + 1 + (seq & 1), memory_order_release);   /* odd while written */
    const uint32_t odd = atomic_load_explicit(&s->seq, memory_order_relaxed);
    atomic_thread_fence(memory_order_release);
    s->band = 'R';
    s->ch = (uint8_t)(i + 1);
    s->mhz = RACEBAND[i];
    s->state = (uint8_t)state;
    s->standard = 1;
    s->dbm = (int8_t)dbm;
    s->pts_us = pts;
    s->hop_ms = 150;
    if (repaint) paint((uint8_t *)(s + 1), i, frame);
    atomic_store_explicit(&s->seq, odd + 1, memory_order_release);
}

static void logline(FILE *log, const char *l)
{
    if (!log) return;
    fprintf(log, "%s\n", l);
    fflush(log);
}

int main(int argc, char **argv)
{
    const char *path = argc > 1 ? argv[1] : NULL, *logp = NULL;
    int silent = 0;
    long exit_after = -1;
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--tiles") && i + 1 < argc) g_tiles = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--log") && i + 1 < argc) logp = argv[++i];
        else if (!strcmp(argv[i], "--silent")) silent = 1;
        else if (!strcmp(argv[i], "--exit-after-ms") && i + 1 < argc) exit_after = atol(argv[++i]);
        else path = NULL;
    }
    if (!path || g_tiles < 1 || g_tiles > 8) {
        fprintf(stderr, "usage: %s <socket> [--tiles 1..8] [--log FILE] [--silent] [--exit-after-ms N]\n", argv[0]);
        return 2;
    }
    FILE *log = logp ? fopen(logp, "a") : NULL;

    g_slot_size = sizeof(slot_t) + NV12;
    const size_t size = sizeof(hdr_t) + (size_t)g_tiles * g_slot_size;
    const int mfd = (int)syscall(SYS_memfd_create, "audience-fake", 1u);
    if (mfd < 0 || ftruncate(mfd, (off_t)size) < 0) { perror("memfd"); return 1; }
    g_map = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, mfd, 0);
    if (g_map == MAP_FAILED) { perror("mmap"); return 1; }
    hdr_t *h = (hdr_t *)g_map;
    h->magic = 0x54474155u;
    h->version = 1;
    h->tiles = (uint32_t)g_tiles;
    h->width = AUD_W;
    h->height = AUD_H;
    h->slot_size = (uint32_t)g_slot_size;

    int ls = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    struct sockaddr_un a = { .sun_family = AF_UNIX };
    if (strlen(path) >= sizeof a.sun_path) { fprintf(stderr, "socket path too long\n"); return 1; }
    memcpy(a.sun_path, path, strlen(path));
    unlink(path);
    if (ls < 0 || bind(ls, (struct sockaddr *)&a, sizeof a) < 0 || listen(ls, 4) < 0) { perror(path); return 1; }

    int cl[4], ncl = 0;
    char buf[4][64];
    size_t blen[4] = { 0 };
    unsigned frame = 0;
    const uint64_t t0 = now_us();
    uint64_t next = 0;
    int done = 0;
    if (!silent && g_tiles > 2) write_slot(2, 2, -70, t0 - 12000000u, 0, 1);
    while (!done) {
        struct pollfd pf[5] = { { ls, POLLIN, 0 } };
        for (int i = 0; i < ncl; i++) pf[1 + i] = (struct pollfd){ cl[i], POLLIN, 0 };
        poll(pf, (nfds_t)(1 + ncl), 50);
        if (pf[0].revents & POLLIN) {
            int c = accept4(ls, NULL, NULL, SOCK_CLOEXEC);
            if (c >= 0 && ncl < 4) {
                char one = '1';
                struct iovec iov = { &one, 1 };
                union { char b[CMSG_SPACE(sizeof(int))]; struct cmsghdr al; } cb;
                memset(&cb, 0, sizeof cb);
                struct msghdr m = { .msg_iov = &iov, .msg_iovlen = 1, .msg_control = cb.b, .msg_controllen = sizeof cb.b };
                struct cmsghdr *cm = CMSG_FIRSTHDR(&m);
                cm->cmsg_level = SOL_SOCKET;
                cm->cmsg_type = SCM_RIGHTS;
                cm->cmsg_len = CMSG_LEN(sizeof(int));
                memcpy(CMSG_DATA(cm), &mfd, sizeof(int));
                if (sendmsg(c, &m, MSG_NOSIGNAL) == 1) { blen[ncl] = 0; cl[ncl++] = c; } else close(c);
            } else if (c >= 0) close(c);
        }
        for (int i = 0; i < ncl && !done; i++) {
            if (!(pf[1 + i].revents & (POLLIN | POLLHUP))) continue;
            const ssize_t r = recv(cl[i], buf[i] + blen[i], sizeof buf[i] - 1 - blen[i], MSG_DONTWAIT);
            if (r == 0 || (r < 0 && errno != EAGAIN)) {
                close(cl[i]);
                cl[i] = cl[--ncl];
                memcpy(buf[i], buf[ncl], sizeof buf[i]);
                blen[i] = blen[ncl];
                i--;
                continue;
            }
            if (r > 0) blen[i] += (size_t)r;
            buf[i][blen[i]] = 0;
            char *nl;
            while ((nl = strchr(buf[i], '\n'))) {
                *nl = 0;
                logline(log, buf[i]);
                int slot;
                if (sscanf(buf[i], "sel %d", &slot) == 1 && slot >= 0 && slot < g_tiles)
                    atomic_store(&h->selected, (uint32_t)slot);
                else if (!strncmp(buf[i], "pick ", 5) || !strcmp(buf[i], "stop")) done = 1;
                memmove(buf[i], nl + 1, strlen(nl + 1) + 1);
                blen[i] = strlen(buf[i]);
            }
        }
        const uint64_t t = now_us();
        if (exit_after >= 0 && t - t0 >= (uint64_t)exit_after * 1000) done = 1;
        if (!silent && t >= next) {
            next = t + 200000;
            for (int i = 0; i < g_tiles; i++) {
                if (i == 2) continue;
                if (i == 3) { if (!frame) write_slot(i, 0, -90, 0, frame, 0); continue; }
                write_slot(i, 1, -50 - 7 * i, t, frame, 1);
            }
            frame++;
            atomic_fetch_add(&h->cycle, 1);
        }
    }
    for (int i = 0; i < ncl; i++) close(cl[i]);
    close(ls);
    unlink(path);
    return 0;
}
