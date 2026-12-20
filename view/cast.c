// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * cast.c: the clean analog picture for Screen Cast (contract "cast").
 *
 * One memfd holds a small header and a ring of NV12 slots. A Unix stream socket in run/analog
 * hands the fd to a viewer with SCM_RIGHTS; the viewer mmaps it and reads the newest completed
 * frame. The caster thread copies the finished field into the next slot (scaled to the output
 * size) at most fps times a second, or every field while a viewer asked for fps_high, and only
 * while a viewer is connected. Slots carry
 * a seq (0 while being written); a viewer that sees its slot change discards it, so a slot
 * overwritten mid-read never shows as a new picture.
 */
#define _GNU_SOURCE
#include "cast.h"
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <poll.h>
#include <stdatomic.h>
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
#include "../gen/tg_analog_contract.h"

#ifndef MFD_CLOEXEC
#define MFD_CLOEXEC 0x0001u
#endif

typedef struct {
    uint32_t magic, version, slots, width, height, stride, slot_size, fps;
    _Atomic uint32_t latest_seq;
    uint32_t pad[6];
} cast_hdr_t;

typedef struct {
    _Atomic uint32_t seq;       /* 0: being written; else the frame's global seq */
    uint32_t pad;
    uint64_t pts_us;
} cast_slot_t;

static struct {
    int fd;
    int listen_fd;
    int wake[2];                    /* cast_close wakes the thread out of its poll */
    pthread_t thread;
    int started;
    _Atomic int stop;
    _Atomic int clients;
    _Atomic int every_field;    /* a viewer asked for fps_high */
    uint8_t *map;
    size_t map_size, slot_size, data_off, frame_bytes;
    int width, height;
    char path[108];
    ino_t listen_ino;
    uint32_t seq;
    uint64_t next_us;
} C;

uint64_t cast_now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

static size_t align_up(size_t n, size_t a) { return (n + a - 1) & ~(a - 1); }

int cast_wanted(void) { return atomic_load_explicit(&C.clients, memory_order_relaxed) > 0; }

static void client_close(int *fds, int *fps, int *n, int at) {
    close(fds[at]);
    --*n;
    fds[at] = fds[*n];
    fps[at] = fps[*n];
    atomic_store_explicit(&C.clients, *n, memory_order_relaxed);
}

static void every_field_if_asked(const int *fps, int n) {
    int any = 0;
    for (int i = 0; i < n; i++) any |= fps[i] == TG_CAST_FPS_HIGH;
    atomic_store_explicit(&C.every_field, any, memory_order_relaxed);
}

/* A listening socket bound to path; its inode in *ino. -1 on failure. */
static int listen_on(const char *path, ino_t *ino) {
    int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd < 0) return -1;
    struct sockaddr_un addr;
    memset(&addr, 0, sizeof addr);
    addr.sun_family = AF_UNIX;
    snprintf(addr.sun_path, sizeof addr.sun_path, "%s", path);
    unlink(path);
    struct stat st;
    if (bind(fd, (struct sockaddr *)&addr, sizeof addr) < 0 || listen(fd, TG_CAST_CLIENTS_MAX) < 0 || stat(path, &st) < 0) {
        fprintf(stderr, "cast: %s: %s\n", path, strerror(errno));
        close(fd);
        return -1;
    }
    *ino = st.st_ino;
    return fd;
}

/* The socket's name can be removed under it (a cleaner of the run directory): bind it again so a viewer that
 * starts later still finds it. Viewers already connected keep their ring. */
static void keep_name(void) {
    struct stat st;
    if (stat(C.path, &st) == 0 && st.st_ino == C.listen_ino) return;
    ino_t ino;
    int fd = listen_on(C.path, &ino);
    if (fd < 0) return;
    fprintf(stderr, "cast: %s was gone; listening again\n", C.path);
    close(C.listen_fd);
    C.listen_fd = fd;
    C.listen_ino = ino;
}

static void *cast_thread(void *unused) {
    (void)unused;
    int clients[TG_CAST_CLIENTS_MAX], fps[TG_CAST_CLIENTS_MAX];
    int n = 0;
    unsigned rounds = 0;
    while (!atomic_load_explicit(&C.stop, memory_order_relaxed)) {
        if (++rounds % 5 == 0) keep_name();
        struct pollfd pf[2 + TG_CAST_CLIENTS_MAX];
        pf[0] = (struct pollfd){ .fd = C.listen_fd, .events = POLLIN };
        pf[1] = (struct pollfd){ .fd = C.wake[0], .events = POLLIN };
        for (int i = 0; i < n; i++) pf[2 + i] = (struct pollfd){ .fd = clients[i], .events = POLLIN };
        const int polled = n;               /* a client accepted below has no pf entry this round */
        if (poll(pf, (nfds_t)(2 + polled), 200) <= 0) continue;
        if (pf[1].revents & POLLIN) { char b[16]; while (read(C.wake[0], b, sizeof b) > 0) { } }
        for (int i = 0; i < polled; i++) {
            if (!(pf[2 + i].revents & (POLLIN | POLLHUP | POLLERR | POLLNVAL))) continue;
            char b[64];
            ssize_t r = recv(clients[i], b, sizeof b, MSG_DONTWAIT);
            int gone = r == 0 || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) ||
                       (pf[1 + i].revents & (POLLHUP | POLLERR | POLLNVAL));
            /* a viewer may ask for a rate (a byte fps or fps_high, the last one counts); other bytes are ignored */
            for (ssize_t k = 0; k < r; k++)
                if (b[k] == TG_CAST_FPS || b[k] == TG_CAST_FPS_HIGH) fps[i] = b[k];
            if (!gone) {
                every_field_if_asked(fps, n);
                continue;
            }
            client_close(clients, fps, &n, i);
            every_field_if_asked(fps, n);
            break;                                  /* one close a round; poll reports the rest again */
        }
        if (pf[0].revents & POLLIN) {
            int fd = accept4(C.listen_fd, NULL, NULL, SOCK_CLOEXEC | SOCK_NONBLOCK);
            if (fd >= 0) {
                if (n >= TG_CAST_CLIENTS_MAX) {
                    close(fd);
                } else {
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
                    memcpy(CMSG_DATA(c), &C.fd, sizeof(int));
                    if (sendmsg(fd, &m, MSG_NOSIGNAL) == 1) {
                        fps[n] = TG_CAST_FPS;
                        clients[n++] = fd;
                        atomic_store_explicit(&C.clients, n, memory_order_relaxed);
                    } else {
                        close(fd);
                    }
                }
            }
        }
    }
    for (int i = 0; i < n; i++) close(clients[i]);
    atomic_store_explicit(&C.clients, 0, memory_order_relaxed);
    atomic_store_explicit(&C.every_field, 0, memory_order_relaxed);
    return NULL;
}

int cast_open(const char *socket_path, int wide) {
    if (!socket_path || !*socket_path) return -1;
    memset(&C, 0, sizeof C);
    C.fd = -1;
    C.listen_fd = -1;
    C.wake[0] = C.wake[1] = -1;
    C.width = TG_CAST_WIDTH;
    C.height = wide ? TG_CAST_HEIGHT_169 : TG_CAST_HEIGHT_43;
    C.frame_bytes = (size_t)C.width * (size_t)C.height * 3 / 2;
    C.data_off = align_up(sizeof(cast_slot_t), 64);
    C.slot_size = align_up(C.data_off + C.frame_bytes, 64);
    C.map_size = align_up(sizeof(cast_hdr_t), 64) + C.slot_size * TG_CAST_SLOTS;

    C.fd = (int)syscall(SYS_memfd_create, "tg-analog-cast", MFD_CLOEXEC);
    if (C.fd < 0) {
        fprintf(stderr, "cast: memfd: %s\n", strerror(errno));
        return -1;
    }
    if (ftruncate(C.fd, (off_t)C.map_size) < 0) {
        fprintf(stderr, "cast: memfd size: %s\n", strerror(errno));
        close(C.fd);
        C.fd = -1;
        return -1;
    }
    C.map = mmap(NULL, C.map_size, PROT_READ | PROT_WRITE, MAP_SHARED, C.fd, 0);
    if (C.map == MAP_FAILED) {
        fprintf(stderr, "cast: mmap: %s\n", strerror(errno));
        close(C.fd);
        C.fd = -1;
        C.map = NULL;
        return -1;
    }
    cast_hdr_t *h = (cast_hdr_t *)C.map;
    h->magic = TG_CAST_MAGIC;
    h->version = TG_CAST_VERSION;
    h->slots = TG_CAST_SLOTS;
    h->width = (uint32_t)C.width;
    h->height = (uint32_t)C.height;
    h->stride = (uint32_t)C.width;
    h->slot_size = (uint32_t)C.slot_size;
    h->fps = TG_CAST_FPS_HIGH;
    atomic_init(&h->latest_seq, 0);
    for (unsigned i = 0; i < TG_CAST_SLOTS; i++)
        atomic_init(&((cast_slot_t *)(C.map + align_up(sizeof(cast_hdr_t), 64) + i * C.slot_size))->seq, 0);

    if (strlen(socket_path) >= sizeof C.path) goto fail;
    snprintf(C.path, sizeof C.path, "%s", socket_path);
    C.listen_fd = listen_on(C.path, &C.listen_ino);
    if (C.listen_fd < 0) goto fail;
    if (pipe2(C.wake, O_CLOEXEC | O_NONBLOCK) < 0) goto fail;
    atomic_store(&C.stop, 0);
    atomic_store(&C.clients, 0);
    C.next_us = 0;
    C.seq = 0;
    if (pthread_create(&C.thread, NULL, cast_thread, NULL) != 0) goto fail;
    C.started = 1;
    return 0;

fail:
    if (C.listen_fd >= 0) close(C.listen_fd);
    if (C.wake[0] >= 0) close(C.wake[0]);
    if (C.wake[1] >= 0) close(C.wake[1]);
    C.wake[0] = C.wake[1] = -1;
    munmap(C.map, C.map_size);
    close(C.fd);
    C.listen_fd = C.fd = -1;
    C.map = NULL;
    return -1;
}

void cast_close(void) {
    if (!C.started) return;
    atomic_store(&C.stop, 1);
    if (C.wake[1] >= 0 && write(C.wake[1], "x", 1) < 0) { }
    pthread_join(C.thread, NULL);
    C.started = 0;
    if (C.wake[0] >= 0) close(C.wake[0]);
    if (C.wake[1] >= 0) close(C.wake[1]);
    C.wake[0] = C.wake[1] = -1;
    if (C.listen_fd >= 0) close(C.listen_fd);
    struct stat st;
    if (C.path[0] && stat(C.path, &st) == 0 && st.st_ino == C.listen_ino) unlink(C.path);
    if (C.map) munmap(C.map, C.map_size);
    if (C.fd >= 0) close(C.fd);
    C.listen_fd = C.fd = -1;
    C.map = NULL;
}

/* Where output row `row` of `rows` falls between the field's lines: the line above and the weight
 * of the one below, in 1/256. One field only: two woven fields comb wherever something moves. A
 * field's lines lie half a line of its own above (upper) or below (lower) the picture's middle, so
 * that at every field the two fields do not bob against each other. */
static void row_at(int row, int rows, int lines, int lower, int *line, int *w) {
    int pos = (int)(((2 * row + 1) * lines * 256LL) / (2 * rows)) - 64 - lower * 128;
    if (pos < 0) pos = 0;
    *line = pos >> 8;
    *w = pos & 255;
    if (*line >= lines - 1) { *line = lines - 1; *w = 0; }
}

static void blend_row(const uint8_t *a, const uint8_t *b, int w, int n, uint8_t *out) {
    if (!w) { memcpy(out, a, (size_t)n); return; }
    for (int x = 0; x < n; x++) out[x] = (uint8_t)((a[x] * (256 - w) + b[x] * w + 128) >> 8);
}

/* The field (FIELD_W samples a line, which is the cast width) to NV12 of C.width x C.height. */
static void from_field(const field_t *f, uint8_t *dst) {
    const int ch = C.height, lines = f->h;
    uint8_t *y = dst;
    for (int row = 0; row < ch; row++, y += C.width) {
        int l, w;
        row_at(row, ch, lines, f->lower, &l, &w);
        blend_row(f->y[l], f->y[l + (w ? 1 : 0)], w, FIELD_W, y);
    }
    uint8_t cb[FIELD_W / 2], cr[FIELD_W / 2];
    for (int row = 0; row < ch / 2; row++, y += C.width) {
        int l, w;
        row_at(row, ch / 2, lines, f->lower, &l, &w);
        blend_row(f->c[0][l], f->c[0][l + (w ? 1 : 0)], w, FIELD_W / 2, cb);
        blend_row(f->c[1][l], f->c[1][l + (w ? 1 : 0)], w, FIELD_W / 2, cr);
        for (int x = 0; x < FIELD_W / 2; x++) {
            y[2 * x] = cb[x];
            y[2 * x + 1] = cr[x];
        }
    }
}

void cast_publish(const field_t *f, uint64_t pts_us, int live) {
    if (!C.started || !f || !cast_wanted() || f->h < 2 || f->h > FIELD_H) return;
    const uint64_t now = cast_now_us();
    int fps = TG_CAST_IDLE_FPS;
    if (live) fps = atomic_load_explicit(&C.every_field, memory_order_relaxed) ? TG_CAST_FPS_HIGH : TG_CAST_FPS;
    const uint64_t period = 1000000u / (uint64_t)fps;
    /* every field, or every second at 59.94 fields/s: a field a little early against the period must
     * not wait for the next one (that halves the rate), so the schedule advances by the period and a
     * quarter of it is slack */
    if (now + period / 4 < C.next_us) return;
    C.next_us += period;
    if (C.next_us + period < now || C.next_us > now + period) C.next_us = now + period;
    const uint32_t seq = ++C.seq;
    const size_t base = align_up(sizeof(cast_hdr_t), 64);
    const size_t off = base + (size_t)((seq - 1) % TG_CAST_SLOTS) * C.slot_size;
    cast_slot_t *s = (cast_slot_t *)(C.map + off);
    atomic_store_explicit(&s->seq, 0, memory_order_relaxed);
    /* a release store does not keep the stores after it behind it: without the fence, ARM64 may show
     * new pixels to a reader that has not yet seen the 0 (aud_ring_write in audtile.h does the same) */
    atomic_thread_fence(memory_order_release);
    s->pts_us = pts_us;
    from_field(f, C.map + off + C.data_off);
    atomic_store_explicit(&s->seq, seq, memory_order_release);
    cast_hdr_t *h = (cast_hdr_t *)C.map;
    atomic_store_explicit(&h->latest_seq, seq, memory_order_release);
}
