// SPDX-License-Identifier: AGPL-3.0-or-later
#include "radio.h"
#include "headband.h"
#include "ram_free.h"
#include "tg_contract.h"
#include "../gen/tg_analog_contract.h"
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/usbdevice_fs.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define IFACE   10
#define MAGIC   0x494a444fu             /* every request and response of the hook */
enum { CMD_PING = 1, CMD_READ = 4, CMD_WRITE = 8, CMD_TUNE = 9 };

typedef struct { uint32_t magic, cmd, a[4]; } req_t;
typedef struct { uint32_t magic, cmd, status, len; } rsp_t;

/* The kernel keeps receiving into these while the thread is not scheduled (70 ms) */
#define PARK (2284u + 5633u - 5470u)    /* no analog channel, and away from O4's (5746 and 5200 MHz) */
#define URBS 128
#define CHUNK 64u                       /* frames per request, 34 ms; the next one is sent ahead (radio_start) */
#define APPLIED 8u                      /* frames after a gapless change's write by which its gain is in the samples (2 to 7 measured) */
#if TG_TUNE_LAYOUT == 2
#define ANSWER_MS 5000                  /* a tune by way of the channel beside it: 3.3 s at the most */
#else
#define ANSWER_MS 3000
#endif
#define SMALL_URBS 64                    /* of IQP_SMALL_URB: 67 ms */
#define SMALL_CHUNK 256u                /* pieces per request, 34 ms */
#define RING 256u                       /* frames the decoder may lag behind */

static struct usbdevfs_urb g_out;
static struct {
    int fd, ep_in, ep_out;
    struct usbdevfs_urb in[URBS];
    req_t out_req;
    int queued, out_busy;
    unsigned head;                      /* next URB to complete */
    unsigned off, len; int have;        /* the one being read is head - 1 */
    uint8_t *buf;
    int antennas; uint32_t flags;       /* radio_start's */
    unsigned chunk;                     /* frames per request in whole frames */
    int small, urbs;                    /* atomic: IQP_F_CP_OFFLOAD's small pieces; the transfers in use */
    int refused, unclean;               /* CP did not answer; the receiver started badly (Goggles N3) */
    int wait;                           /* ms for the next transfer */
    uint8_t *sbuf[SMALL_URBS];          /* theirs then: the kernel's own memory, so that a piece is seen before its transfer ends */
    const uint8_t *twin[SMALL_URBS];    /* the same memory, cached (twins_find); NULL: not found */
    void (*direct)(radio_frame_t *);    /* atomic */
    unsigned piece;                     /* the next one in the transfer `head` */
    uint64_t beat;                      /* ns: when the last one came */

    pthread_t th; int running;
    int stop;                           /* atomic */
    req_t first;
    pthread_mutex_t mu; pthread_cond_t cv;
    radio_frame_t *ring; unsigned wr, rd;
    int gain_want, gain_now, gain_ok;
    int tuned;                          /* nf the radio is on now, 0: not known */
    uint32_t tune_ms;                   /* the hook's CUR_NF wait in the last tune that ran, 0 after a skipped one */
    uint32_t epoch, epoch_wait;         /* radio_frame_t.gain_epoch; frames until it counts the last change */
    int gain_in;                        /* radio_frame_t.gain */
    int hasty;                          /* only looking: the stock firmware never answers */
    unsigned urb;                       /* bytes an IN transfer: the stream's frame size */
    uint32_t pos, run;                  /* radio_frame_t's, of the next frame */
    uint32_t carry;                     /* samples dropped here, owed to the next frame's `lost` */
    uint64_t good_us;                   /* when the radio's last report came */
    radio_stats_t st;
} R = { .fd = -1, .mu = PTHREAD_MUTEX_INITIALIZER, .gain_want = RADIO_GAIN_NONE, .gain_now = RADIO_GAIN_NONE };

uint64_t now_us(void) {
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

/* ---- the device ---- */
static long sysfs_num(const char *dev, const char *file, int base) {
    char p[300], b[32];
    snprintf(p, sizeof p, TG_PATH_USB_SYSFS "/%s/%s", dev, file);
    int fd = open(p, O_RDONLY | O_CLOEXEC);
    ssize_t n = fd >= 0 ? read(fd, b, sizeof b - 1) : -1;
    if (fd >= 0) close(fd);
    if (n <= 0) return -1;
    b[n] = 0;
    return strtol(b, NULL, base);
}

static int bulk(int ep, void *data, unsigned len, unsigned ms) {
    struct usbdevfs_bulktransfer b = { .ep = (unsigned)ep, .len = len, .timeout = ms, .data = data };
    return ioctl(R.fd, USBDEVFS_BULK, &b);
}

static uint32_t g_rsp_body[8];   /* last reply payload, for diagnostics */
static int command(uint32_t cmd, uint32_t a0, uint32_t *status) {
    req_t q = { MAGIC, cmd, { a0, 0, 0, 0 } };
    rsp_t r;
    uint8_t body[1024];
    memset(g_rsp_body, 0, sizeof g_rsp_body);
    if (bulk(R.ep_out, &q, sizeof q, R.hasty ? 150 : 1000) != (int)sizeof q) return -1;
    if (bulk(R.ep_in, body, sizeof body, R.hasty ? 150 : ANSWER_MS) != (int)sizeof r) return -1;
    memcpy(&r, body, sizeof r);
    if (r.magic != MAGIC || r.cmd != cmd || r.len > sizeof body) return -1;
    for (uint32_t got = 0; got < r.len;) {
        int n = bulk(R.ep_in, body, sizeof body, 3000);
        if (n <= 0) return -1;
        got += (uint32_t)n;
    }
    if (cmd == CMD_TUNE && r.len == 8) memcpy(&R.tune_ms, body + 4, 4);     /* the hook's answer: {CUR_NF, ms waited} */
    if (r.len >= 4) memcpy(g_rsp_body, body, r.len < sizeof g_rsp_body ? r.len : sizeof g_rsp_body);
    if (status) *status = r.status;
    return 0;
}

static int read_word(uint32_t addr, uint32_t *v) {
    const req_t q = { MAGIC, CMD_READ, { addr, 4, 0, 0 } };
    uint8_t b[1024];
    if (bulk(R.ep_out, (void *)&q, sizeof q, 1000) != (int)sizeof q) return -1;
    if (bulk(R.ep_in, b, sizeof b, 3000) != (int)sizeof(rsp_t)) return -1;
    if (bulk(R.ep_in, b, sizeof b, 3000) != 4) return -1;
    memcpy(v, b, 4);
    return 0;
}

/* The bulk endpoints of interface 10, from the descriptors usbfs returns */
static int endpoints(void) {
    uint8_t d[4096];
    ssize_t n = pread(R.fd, d, sizeof d, 0);
    int ours = 0;
    R.ep_in = R.ep_out = 0;
    for (ssize_t i = 0; i + 2 <= n && d[i] >= 2 && i + d[i] <= n; i += d[i]) {
        if (d[i + 1] == 4 && d[i] >= 9) ours = d[i + 2] == IFACE && d[i + 3] == 0;
        if (d[i + 1] == 5 && d[i] >= 7 && ours && (d[i + 3] & 3) == 2) {
            if (d[i + 2] & 0x80) R.ep_in = d[i + 2]; else R.ep_out = d[i + 2];
        }
    }
    return R.ep_in && R.ep_out ? 0 : -1;
}

static int gain_known(void);
static int gain_set_idle(int db);

static int attach(int quiet) {
    DIR *dir = opendir(TG_PATH_USB_SYSFS);
    if (!dir) return -1;
    char path[64] = "";
    for (struct dirent *e; !path[0] && (e = readdir(dir));) {
        if (e->d_name[0] == '.' || strchr(e->d_name, ':')) continue;
        if (sysfs_num(e->d_name, "idVendor", 16) != 0x2ca3 || sysfs_num(e->d_name, "idProduct", 16) != 0x1020) continue;
        snprintf(path, sizeof path, TG_PATH_USB_NODES "/%03ld/%03ld", sysfs_num(e->d_name, "busnum", 10),
                 sysfs_num(e->d_name, "devnum", 10));
    }
    closedir(dir);
    const char *why = "not on USB";
    uint32_t proto = 0;
    if (path[0] && (R.fd = open(path, O_RDWR | O_CLOEXEC)) < 0) why = strerror(errno);
    if (R.fd >= 0) {
        unsigned iface = IFACE;
        if (endpoints() < 0 || ioctl(R.fd, USBDEVFS_CLAIMINTERFACE, &iface) < 0) why = "its interface is taken";
        else if (command(CMD_PING, 0, &proto) < 0) why = "the receive hook does not answer";
        else if (proto != IQP_PROTO) why = "the receive hook is another version's";
        else return 0;
        close(R.fd);
        R.fd = -1;
    }
    if (!quiet) fprintf(stderr, "radio: %s\n", why);
    return -1;
}

int radio_hooked(void) {
    R.hasty = 1;
    const int ok = attach(1) == 0;
    R.hasty = 0;
    if (ok) close(R.fd);
    R.fd = -1;
    return ok;
}

#if TG_TUNE_LAYOUT == 2
/* Goggles N3: the hook writes the two tune slot words itself (CMD_TUNE); parking asks it to tune away */
int radio_park(int wait_ms, const volatile int *stop) {
    const uint64_t end = now_us() + (uint64_t)wait_ms * 1000u;
    while (!(stop && *stop) && now_us() < end) {
        R.hasty = 1;
        const int ok = attach(1) == 0;
        R.hasty = 0;
        if (!ok) { usleep(5000); continue; }
        uint32_t st = 1;
        const int r = (stop && *stop) || now_us() >= end ? -1 : command(CMD_TUNE, PARK, &st);     /* attach takes its time */
        close(R.fd);
        R.fd = -1;
        if (r == 0 && st == 0) return 0;
        usleep(100000);
    }
    return -1;
}
#else
/* The firmware fills in its search's channels about 0.3 s after the hook answers, passing through other values, and
 * starts to listen within 20 ms. An aircraft that is switched on is found in the first second; once linked, the
 * radio no longer follows these words. So they are changed the moment they are there. */
#define SCAN_CH    0x71286ab0u
#define SCAN_STOCK 0x00040a00u
#define TUNED      0x71248f7cu
int radio_park(int wait_ms, const volatile int *stop) {
    static const struct { req_t q; uint32_t w[4][2]; } m = { { MAGIC, CMD_WRITE, { 4, 0, 0, 0 } }, {
        { SCAN_CH, 0x00040000u | PARK }, { 0x71286ab8u, PARK << 16 | 1u }, { 0x71286ac4u, 0x00040000u | PARK }, { 0x71286ac8u, 0x00050000u | PARK } } };
    const uint64_t end = now_us() + (uint64_t)wait_ms * 1000u;
    int there = 0;
    while (!there && !(stop && *stop) && now_us() < end) {
        R.hasty = 1;
        const int ok = attach(1) == 0;
        R.hasty = 0;
        if (!ok) { usleep(5000); continue; }
        uint32_t v;
        while (!there && !(stop && *stop) && now_us() < end && read_word(SCAN_CH, &v) == 0) {
            rsp_t r;
            if (v == SCAN_STOCK && (bulk(R.ep_out, (void *)&m, sizeof m, 1000) != (int)sizeof m || bulk(R.ep_in, &r, sizeof r, 3000) != (int)sizeof r)) break;
            if (v == m.w[0][1] && read_word(TUNED, &v) == 0) there = (v & 0xffffu) == PARK;
            usleep(200);
        }
        close(R.fd);
        R.fd = -1;
    }
    return there ? 0 : -1;
}
#endif

int radio_ready(void) {
    R.hasty = 1;
    const int ok = attach(1) == 0;
    R.hasty = 0;
    const int ready = ok && gain_known();
    if (ok) close(R.fd);
    R.fd = -1;
    return ready;
}

static void release(void) {
    for (int i = 0; i < SMALL_URBS; i++) {
        if (R.twin[i]) { munmap((void *)(uintptr_t)R.twin[i], IQP_SMALL_URB); R.twin[i] = NULL; }
        if (R.sbuf[i]) { munmap(R.sbuf[i], IQP_SMALL_URB); R.sbuf[i] = NULL; }
    }
    close(R.fd); R.fd = -1;             /* first: the kernel may still receive into buf */
    free(R.buf); free(R.ring);
    R.buf = NULL; R.ring = NULL;
}

static void cond_init(void) {
    pthread_condattr_t a;
    pthread_condattr_init(&a);
    pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
    pthread_cond_init(&R.cv, &a);
    pthread_condattr_destroy(&a);
}

int radio_open(void) {
    static pthread_once_t once = PTHREAD_ONCE_INIT;         /* for all streams of the program */
    if (pthread_once(&once, cond_init) != 0 || attach(0) < 0) return -1;
    R.buf = malloc((size_t)URBS * RADIO_FRAME_MAX);
    R.urb = RADIO_FRAME + 1024u;
    R.ring = malloc(RING * sizeof *R.ring);
    R.gain_ok = gain_known();
    if (!R.gain_ok) fprintf(stderr, "radio: unknown firmware, the gain stays automatic\n");
#if TG_TUNE_LAYOUT != 2
    uint32_t v = 0;
    R.tuned = read_word(TUNED, &v) == 0 ? (int)(v & 0xffffu) : 0;
#endif
    if (R.gain_ok) R.gain_want = 0;
    if (R.buf && R.ring) return 0;
    release();
    return -1;
}

int radio_tune(int mhz) {
    uint32_t st = 1;
    if (mhz < 5470 || mhz > 5969) return -1;
    const uint32_t nf = 2284u + (uint32_t)(mhz - 5470);
    /* the gain tables are written while the search is held; radio_start's pk_start releases the search and opens the
     * new window, so it takes the new gain */
    if (R.gain_ok && gain_set_idle(R.gain_want) < 0) {     /* tuning opens a window with it */
        fprintf(stderr, "radio: gain_set_idle(%d) failed\n", R.gain_want);
        return -1;
    }
    R.gain_now = R.gain_want;
    /* an audience child left the radio here: no tune, no CUR_NF wait, no 35 ms. Only where the word is known to mean
     * that (the addresses are this firmware's) */
    if (TG_TUNE_LAYOUT != 2 && R.gain_ok && R.tuned == (int)nf) {
        fprintf(stderr, "radio: %d MHz was already tuned\n", mhz);
        R.tune_ms = 0;
        return 0;
    }
    R.tuned = 0;                        /* a tune that fails may still have moved the radio */
    R.tune_ms = 0;
    /* just after the radio's start its search takes a second or two to begin */
    for (int i = 0; i < 5; i++) {
        const int cr = command(CMD_TUNE, nf, &st);
        if (cr < 0) { fprintf(stderr, "radio: CMD_TUNE transport failed\n"); return -1; }
        if (st == 0) { R.tuned = (int)nf; return 0; }
        fprintf(stderr, "radio: CMD_TUNE nf=%u status=0x%x cur=%u ms=%u\n",
                nf, st, g_rsp_body[0], g_rsp_body[1]);
    }
    return -1;
}

/* ---- the stream ---- */
static int submit(struct usbdevfs_urb *u, int ep, void *data, int len) {
    memset(u, 0, sizeof *u);
    u->type = USBDEVFS_URB_TYPE_BULK;
    u->endpoint = (unsigned char)ep;
    u->buffer = data;
    u->buffer_length = len;
    return ioctl(R.fd, USBDEVFS_SUBMITURB, u);
}

static uint8_t *in_buf(unsigned i) { return R.small ? R.sbuf[i] : R.buf + (size_t)i * RADIO_FRAME_MAX; }
static volatile uint32_t *piece_mark(uint8_t *p) { return (volatile uint32_t *)(void *)(p + IQP_SMALL_BYTES - 4u); }

static int submit_in(unsigned i) {
    if (R.small) {
        for (unsigned k = 0; k < IQP_SMALL_URB; k += IQP_SMALL_BYTES) *piece_mark(R.sbuf[i] + k) = 0;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
    }
    if (submit(&R.in[i], R.ep_in, in_buf(i), (int)R.urb) < 0) return -1;
    R.queued++;
    return 0;
}

#if TG_TUNE_LAYOUT == 2
/* Frames that ask() came across while it looked for its own transfer: reap() hands them out first, in their order */
static struct { struct usbdevfs_urb *u[URBS]; unsigned wr, rd; } g_early;
#endif
static struct usbdevfs_urb *reap(int ms) {
#if TG_TUNE_LAYOUT == 2
    if (g_early.rd != g_early.wr) { R.queued--; return g_early.u[g_early.rd++ % URBS]; }
#endif
    for (;;) {
        struct usbdevfs_urb *u = NULL;
        if (ioctl(R.fd, USBDEVFS_REAPURBNDELAY, &u) == 0) {
            if (u == &g_out) R.out_busy = 0; else R.queued--;
            return u;
        }
        if (errno != EAGAIN) return NULL;
        struct pollfd p = { .fd = R.fd, .events = POLLOUT };
        if (poll(&p, 1, ms) <= 0 || (p.revents & ~POLLOUT)) return NULL;
    }
}

static void queue_stop(void) {
    for (int i = 0; i < R.urbs; i++) ioctl(R.fd, USBDEVFS_DISCARDURB, &R.in[i]);
    if (R.out_busy) ioctl(R.fd, USBDEVFS_DISCARDURB, &g_out);
    while ((R.queued > 0 || R.out_busy) && reap(500)) { }
}

static int ask(const req_t *q) {
#if TG_TUNE_LAYOUT == 2
    /* the previous request may have gone out without its event being read yet */
    for (struct usbdevfs_urb *u = NULL; R.out_busy && ioctl(R.fd, USBDEVFS_REAPURBNDELAY, &u) == 0; ) {
        if (u == &g_out) R.out_busy = 0;
        else g_early.u[g_early.wr++ % URBS] = u;        /* at most the URBS that are queued */
    }
#endif
    if (R.out_busy) return -1;
    R.out_req = *q;
    if (submit(&g_out, R.ep_out, &R.out_req, sizeof R.out_req) < 0) return -1;
    R.out_busy = 1;
    return 0;
}

static int read_exact(void *dst, unsigned n) {
    uint8_t *o = dst;
    while (n) {
        if (R.have && R.off < R.len) {
            unsigned c = R.len - R.off < n ? R.len - R.off : n;
            memcpy(o, in_buf((R.head + (unsigned)R.urbs - 1) % (unsigned)R.urbs) + R.off, c);
            o += c; n -= c; R.off += c;
            continue;
        }
        if (R.have) { R.have = 0; if (submit_in((R.head + (unsigned)R.urbs - 1) % (unsigned)R.urbs) < 0) return -1; }
        struct usbdevfs_urb *u = reap(R.wait);
        if (!u || u->status != 0) return -1;
        if (u == &g_out) continue;
        if (u != &R.in[R.head]) return -1;
        R.len = (unsigned)u->actual_length; R.off = 0; R.have = 1;
        R.head = (R.head + 1) % (unsigned)R.urbs;
    }
    return 0;
}

static uint64_t now_ns(void) {
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000u + (uint64_t)t.tv_nsec;
}

/* Out of memory that is not cached for us: 256 bytes asked for before the first is used (measured 2026-12-19: 183 MB/s; as
 * memcpy does it 95, 64 bytes at a time 48) */
static void copy_uncached(uint8_t *d, const uint8_t *s, unsigned n) {
#ifdef __aarch64__
    for (; n >= 256; n -= 256, s += 256, d += 256)
        __asm__ volatile("ldp q0, q1, [%0]\n ldp q2, q3, [%0, #32]\n ldp q4, q5, [%0, #64]\n ldp q6, q7, [%0, #96]\n"
            "ldp q16, q17, [%0, #128]\n ldp q18, q19, [%0, #160]\n ldp q20, q21, [%0, #192]\n ldp q22, q23, [%0, #224]\n"
            "stp q0, q1, [%1]\n stp q2, q3, [%1, #32]\n stp q4, q5, [%1, #64]\n stp q6, q7, [%1, #96]\n"
            "stp q16, q17, [%1, #128]\n stp q18, q19, [%1, #160]\n stp q20, q21, [%1, #192]\n stp q22, q23, [%1, #224]\n"
            :: "r"(s), "r"(d) : "memory", "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7", "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23");
#endif
    memcpy(d, s, n);
}

/* ---- the transfers' memory a second time ----
 * The kernel maps it for us without the cache, because the USB controller writes past it: reading 4 KiB takes 22 us. The same pages
 * through /dev/mem are cached: 3 us, the lines thrown out before every read (measured 2026-12-19, 0 stale words). Only ever read.
 * Where they are nobody tells: each is signed, and the signatures are looked for in the RAM the kernel hands out, never in
 * what /proc/iomem has as reserved. A kernel that does not allow it (STRICT_DEVMEM) leaves the slow way. */
#define PAGE 4096u
#define TWIN_PAGES (SMALL_URBS * IQP_SMALL_URB / PAGE)
static void lines_drop(const uint8_t *p, unsigned n) {
#ifdef __aarch64__
    for (unsigned i = 0; i < n; i += 64) __asm__ volatile("dc civac, %0" :: "r"(p + i) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
#else
    (void)p; (void)n;
#endif
}

static void twins_find(void) {
    static uint64_t at[TWIN_PAGES];
    uint64_t r[48][2];
    const uint64_t t0 = now_us();
    FILE *const io = fopen("/proc/iomem", "r");
    const int n = io ? ram_free(io, r, 48) : 0;
    if (io) fclose(io);
    const int m = open("/dev/mem", O_RDONLY | O_CLOEXEC);
    unsigned found = 0, twins = 0;
    if (m < 0 || !n) { if (m >= 0) close(m); fprintf(stderr, "radio: its transfers are read past the cache\n"); return; }
    memset(at, 0, sizeof at);
    uint64_t key = (t0 ^ (uint64_t)getpid() << 40) * 0x9e3779b97f4a7c15ull;
    key ^= key >> 29; key *= 0xbf58476d1ce4e5b9ull; key &= ~(uint64_t)0xffff;
    for (unsigned i = 0; i < TWIN_PAGES; i++) {
        volatile uint64_t *w = (volatile uint64_t *)(void *)(R.sbuf[i * PAGE / IQP_SMALL_URB] + i * PAGE % IQP_SMALL_URB);
        w[0] = key | i; w[1] = ~key ^ (uint64_t)i * 0x100000001b3ull;
    }
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    for (int k = 0; k < n && found < TWIN_PAGES; k++) {
        const uint64_t end = r[k][1] & ~(uint64_t)(PAGE - 1);
        for (uint64_t a = (r[k][0] + PAGE - 1) & ~(uint64_t)(PAGE - 1); a < end && found < TWIN_PAGES; a += 4u << 20) {
            const size_t len = end - a < (4u << 20) ? (size_t)(end - a) : 4u << 20;
            const uint8_t *p = mmap(NULL, len, PROT_READ, MAP_SHARED, m, (off_t)a);
            if (p == MAP_FAILED) { found = 0; k = n; break; }
            for (size_t o = 0; o < len; o += PAGE) {
                lines_drop(p + o, 64);
                const volatile uint64_t *w = (const volatile uint64_t *)(const void *)(p + o);
                const uint64_t x = w[0] ^ key;
                if (x >= TWIN_PAGES || at[x] || w[1] != (~key ^ x * 0x100000001b3ull)) continue;
                at[x] = a + o; found++;
            }
            munmap((void *)(uintptr_t)p, len);
        }
    }
    for (unsigned i = 0; i < SMALL_URBS; i++) {
        const uint64_t *q = at + i * (IQP_SMALL_URB / PAGE);
        int whole = q[0] != 0;
        for (unsigned j = 1; j < IQP_SMALL_URB / PAGE; j++) whole &= q[j] == q[0] + j * PAGE;
        if (!whole) continue;
        void *p = mmap(NULL, IQP_SMALL_URB, PROT_READ, MAP_SHARED, m, (off_t)q[0]);
        if (p != MAP_FAILED) { R.twin[i] = p; twins++; }
    }
    close(m);
    fprintf(stderr, "radio: %u of %u transfers are read through the cache, found in %.0f ms\n", twins, SMALL_URBS, (double)(now_us() - t0) / 1e3);
}

/* The next piece, as soon as its last word is in memory; its transfer goes on. The thread sleeps until just before it is due.
 * `beat` keeps the radio's rhythm: a late wake-up does not move the next one. */
#define PIECE_NS (IQP_SMALL_N * 1000000000ull / RADIO_RATE)
static const uint8_t *piece_wait(void) {
    if (R.have) { R.have = 0; if (submit_in((R.head + (unsigned)R.urbs - 1) % (unsigned)R.urbs) < 0) return NULL; }
    uint8_t *const p = R.sbuf[R.head] + R.piece * IQP_SMALL_BYTES;
    const uint64_t t0 = now_ns(), due = R.beat + PIECE_NS;
    int looked = 0;
    for (uint64_t t = t0; !*piece_mark(p); t = now_ns()) {
        if (t - t0 > 1000000000ull) return NULL;
        const int far = due > t + 15000u;
        const uint64_t w = far ? due - 5000u : t - t0 > 3000000u ? t + 200000u : t + 15000u;
        looked |= !far;
        const struct timespec ts = { (time_t)(w / 1000000000u), (long)(w % 1000000000u) };
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
    }
    const uint64_t t = now_ns();
    R.beat = looked || t < due || t > due + 2000000u ? t : due - 1000u;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    return p;
}

/* The piece is used; its transfer goes back to the radio with its last one */
static int piece_done(void) {
    if (++R.piece < IQP_SMALL_URB / IQP_SMALL_BYTES) return 0;
    R.piece = 0;
    struct usbdevfs_urb *u;
    do u = reap(1000); while (u == &g_out);
    if (u != &R.in[R.head] || u->status != 0 || u->actual_length != (int)IQP_SMALL_URB) return -1;
    const unsigned i = R.head;
    R.head = (R.head + 1) % (unsigned)R.urbs;
    return submit_in(i);
}

static int take_frame(unsigned bytes) {
    static radio_frame_t spare;
    pthread_mutex_lock(&R.mu);
    const int full = R.wr - R.rd >= RING;
    pthread_mutex_unlock(&R.mu);
    void (*const take)(radio_frame_t *) = R.small ? __atomic_load_n(&R.direct, __ATOMIC_ACQUIRE) : NULL;
    radio_frame_t *f = full || take ? &spare : &R.ring[R.wr % RING];
    f->body = f->u.bytes + sizeof f->u.h;
    if (R.small) {
        const uint8_t *const p = piece_wait(), *const c = R.twin[R.head] ? R.twin[R.head] + R.piece * IQP_SMALL_BYTES : NULL;
        if (!p) return -1;
        if (c) {
            lines_drop(c, IQP_SMALL_BYTES);
            memcpy(f->u.bytes, c, take ? sizeof f->u.h : IQP_SMALL_BYTES);
            if (take) f->body = c + sizeof f->u.h;
        } else copy_uncached(f->u.bytes, p, IQP_SMALL_BYTES);
    } else if (read_exact(f->u.bytes, bytes) < 0) return -1;
    if (f->u.h.magic != IQP_MAGIC || f->u.h.n + sizeof f->u.h > bytes) return -1;
    const unsigned fmt = f->u.h.fmt & IQP_FMT_MASK;
    if (R.small && (fmt != IQP_FMT_IQ8_MRC4 || f->u.h.n != IQP_SMALL_N)) return -1;
    if (!R.small && !iqp_payload_fits(fmt, f->u.h.n, bytes)) return -1;
    if (R.epoch_wait && --R.epoch_wait == 0) { R.epoch++; R.gain_in = R.gain_now; }
    f->led = (R.first.a[3] & IQP_F_FAST_GAIN) && f->u.h.shift >= IQP_GAIN_LEAST;
    if (f->led) {
        const int db = (int)f->u.h.shift - IQP_GAIN_ZERO;
        if (db != R.gain_in) { R.gain_in = db; R.epoch++; pthread_mutex_lock(&R.mu); R.st.gains++; pthread_mutex_unlock(&R.mu); }
    }
    f->gain_epoch = R.epoch; f->gain = R.gain_in;
    R.pos += f->u.h.lost;
    f->pos = R.pos; f->run = R.run;
    R.pos += f->u.h.n;
    if (full && !take) R.carry += f->u.h.n + f->u.h.lost;
    else { f->u.h.lost += R.carry; R.carry = 0; f->t_us = now_us(); }
    pthread_mutex_lock(&R.mu);
    R.st.frames++;
    if (take) { }
    else if (full) R.st.overruns++;
    else { R.wr++; pthread_cond_signal(&R.cv); }
    pthread_mutex_unlock(&R.mu);
    if (take) take(f);
    return R.small ? piece_done() : 0;
}

/* One request's answer: a header, its frames, the hook's statistics. With `next`, that request
 * goes out right away, so that the hook finds it waiting and leaves no gap between the two. */
static int chunk(const req_t *q, const req_t *next) {
    rsp_t r;
    struct iqp_stats st;
    R.wait = q->a[3] & IQP_F_CONTINUE ? 1000 : RADIO_START_MS;
    const int got = read_exact(&r, sizeof r);
    R.wait = 1000;
    if (got < 0 || r.magic != MAGIC || r.cmd != CMD_IQ_STREAM_PACKED || !r.len) return -1;
    const unsigned f = IQP_STATUS_FMT(r.status), n = IQP_STATUS_N(r.status);
    const unsigned bytes = R.small ? IQP_SMALL_BYTES : (f == IQP_FMT_IQ8X4 ? n * 8u : f == IQP_FMT_PH8X2 ? n * 2u + IQP_PH8X2_PRELUDE : n) + (unsigned)sizeof(struct iqp_frame_hdr);
    if (R.small && !n) { if (r.status) R.unclean = 1; else R.refused = 1; return -1; }
    /* the hook counts from the ring's start: one begun anew in the middle is another run to both */
    if ((q->a[3] & IQP_F_CONTINUE) && !IQP_STATUS_RESUMED(r.status)) { R.pos = 0; R.run++; }
    if (bytes > RADIO_FRAME_MAX || (next && ask(next) < 0)) return -1;
    for (uint32_t i = 0; i < (q->a[0] & 0xffffu); i++) if (take_frame(bytes) < 0) return -1;
    if (read_exact(&st, sizeof st) < 0 || st.magic != IQP_STATS_MAGIC) return -1;
    pthread_mutex_lock(&R.mu);
    R.st.ring_lost += st.lost; R.st.paused += st.paused; R.st.pauses += st.pauses;
    if (st.lat[3] && st.cycles_per_tick) {
        const double us = 1000.0 / st.cycles_per_tick, least = st.lat[2] * us;
        R.st.lat_us += st.lat[0] * us; R.st.lat_n += st.lat[3];
        if (!R.st.lat_least || least < R.st.lat_least) R.st.lat_least = (float)least;
    }
    R.st.pack_cycles += (uint64_t)st.pack_cycles_hi << 32 | st.pack_cycles_lo; R.st.packed += st.samples; R.st.usb_cycles += (uint64_t)st.usb_cycles_hi << 32 | st.usb_cycles_lo;
#if TG_CP_LAYOUT == 2
    if (st.cp_most > R.st.cp_most) R.st.cp_most = st.cp_most;
    R.st.align = st.align;
    R.st.gain_again = st.gain_again;
#endif
    pthread_mutex_unlock(&R.mu);
    R.good_us = now_us();
    return 0;
}

/* ---- gain ----
 * The O4 search listens with three gains in turn, taken from its gain-control tables when it opens
 * a receive window; holding the search keeps the window and with it the gain. So all three become
 * the gain we want, and a change needs a new window: the search runs for one request, then it is
 * held again. All of it is the radio's RAM; radio_close() puts the stock values back. */
#define SEARCH_WORD  0x7302a690u
#define SEARCH_STOCK 0xe027e146u
#define GAIN_TABLES  5u
static const struct { uint32_t addr, a, b; } GAIN[GAIN_TABLES] = {      /* a: .. .. g0 g1, b: g2 .. .. .. */
    { 0x71277468u, 0x0aec1900u, 0x06121e2du }, { 0x712775a4u, 0x0aec1900u, 0x06121e2du },
    { 0x712776e0u, 0x0aec1900u, 0x06121e2du }, { 0x7127781cu, 0x0aec1900u, 0x06121e28u },
    { 0x71277958u, 0x0aec1900u, 0x06121e2du },
};
/* Next to them, the receiver's calibration for our band, by antenna and for both bandwidths. Two of its bytes
 * switch the DC correction, which takes a signal's mean for an offset, and FM's mean over a short time is anything:
 *   0x01000000  a quick estimate when a window opens; with the other one too, every millisecond. Measured after it:
 *               14 % of the signal on average, up to 55 %, different for every antenna and window.
 *   0x00000100  slow tracking: 1-5 % (measured at 20 MHz).
 * Until the search has been on its second channel, the lowest bit is set too.
 * So only the slow one. What stays of that is taken out of the phases (offset.c). */
#define DC_WORDS 8u
#define DC_STOCK 0x01000100u
#define DC_TRACK 0x00000100u
static const uint32_t DC[DC_WORDS] = { 0x7120ebd4u, 0x7120ebf0u, 0x7120ec0cu, 0x7120ec28u,
                                       0x7120ec44u, 0x7120ec60u, 0x7120ec7cu, 0x7120ec98u };
typedef struct { req_t q; uint32_t w[2 * GAIN_TABLES + DC_WORDS + 1][2]; } gain_msg_t;

/* The message that sets a gain (RADIO_GAIN_NONE: the stock three) and lets the search run */
static void gain_msg(gain_msg_t *m, int db) {
    const uint32_t g = (uint8_t)(int8_t)db;
    unsigned n = 0;
    for (unsigned i = 0; i < GAIN_TABLES; i++) {
        const int stock = db == RADIO_GAIN_NONE;
        m->w[n][0] = GAIN[i].addr;     m->w[n++][1] = stock ? GAIN[i].a : (GAIN[i].a & 0xffffu) | g << 16 | g << 24;
        m->w[n][0] = GAIN[i].addr + 4; m->w[n++][1] = stock ? GAIN[i].b : (GAIN[i].b & ~0xffu) | g;
    }
    for (unsigned i = 0; i < DC_WORDS; i++) {
        const int stock = db == RADIO_GAIN_NONE;
        m->w[n][0] = DC[i]; m->w[n++][1] = stock ? DC_STOCK : DC_TRACK;
    }
    m->w[n][0] = SEARCH_WORD; m->w[n++][1] = SEARCH_STOCK;
    m->q = (req_t){ MAGIC, CMD_WRITE, { n, 0, 0, 0 } };
}

/* Is this the firmware the addresses are for? The gains themselves may be ours, from a run that
 * was killed. */
static int gain_known(void) {
#if TG_GAIN_LAYOUT == 2
    return 1;           /* the hook writes the chip itself, without the L1 core's tables */
#else
    uint32_t v;
    for (unsigned i = 0; i < GAIN_TABLES; i++) {
        if (read_word(GAIN[i].addr, &v) < 0 || (v & 0xffffu) != (GAIN[i].a & 0xffffu)) return 0;
        if (read_word(GAIN[i].addr + 4, &v) < 0 || (v & ~0xffu) != (GAIN[i].b & ~0xffu)) return 0;
    }
    for (unsigned i = 0; i < DC_WORDS; i++)
        if (read_word(DC[i], &v) < 0 || (v & ~(DC_STOCK | 1u))) return 0;
    return 1;
#endif
}

static int gain_set_idle(int db) {
#if TG_GAIN_LAYOUT == 2
    if (db == RADIO_GAIN_NONE) return 0;        /* the L1 core sets its own at each window it opens */
    uint32_t st = 1;
    return command(CMD_N3_GAIN, (uint32_t)db, &st) < 0 || st ? -1 : 0;
#else
    gain_msg_t m;
    rsp_t r;
    gain_msg(&m, db);
    if (bulk(R.ep_out, &m, sizeof m, 1000) != (int)sizeof m || bulk(R.ep_in, &r, sizeof r, 3000) != (int)sizeof r) return -1;
    return r.magic == MAGIC && r.cmd == CMD_WRITE && r.status == m.q.a[0] ? 0 : -1;
#endif
}

static int write_streaming(gain_msg_t *pm) {
    static gain_msg_t m;
    rsp_t r;
    if (R.out_busy) return -1;
    m = *pm;
    if (submit(&g_out, R.ep_out, &m, (int)(sizeof m.q + m.q.a[0] * sizeof m.w[0])) < 0) return -1;
    R.out_busy = 1;
    return read_exact(&r, sizeof r) < 0 || r.magic != MAGIC || r.cmd != CMD_WRITE || r.status != m.q.a[0] || r.len ? -1 : 0;
}


/* Without a gap: the held search sent to its state 1, which opens a new window with the new gain (the AGC init copies
 * the presets) on the same channel, and is held again. 0 samples lost, a few lines. At 20 MHz with four receivers
 * (beyond the search's own limit of two) about one in 500-1000 of these stalls L1C into an assert and the radio
 * restarts (stress, 2026-12-09); flights change gain about once a minute, so that is one restart in 8-16 hours. */
#define SEARCH_STATE 0x71248f40u        /* the held search's state: 2 */
#if TG_GAIN_LAYOUT == 2
/* The hook answers between two requests, so the reply is among the frames */
static int gain_set_streaming_n3(int db) {
    static req_t q;
    rsp_t r;
    if (R.out_busy) return -1;
    q = (req_t){ MAGIC, CMD_N3_GAIN, { (uint32_t)db, 0, 0, 0 } };
    if (submit(&g_out, R.ep_out, &q, (int)sizeof q) < 0) return -1;
    R.out_busy = 1;
    return read_exact(&r, sizeof r) < 0 || r.magic != MAGIC || r.cmd != CMD_N3_GAIN || r.status || r.len ? -1 : 0;
}
#endif
static int gain_set_gapless(int db) {
#if TG_GAIN_LAYOUT == 2
    return gain_set_streaming_n3(db);
#else
    gain_msg_t m;
    gain_msg(&m, db);
    m.w[m.q.a[0] - 1][0] = SEARCH_STATE;           /* instead of releasing the search */
    m.w[m.q.a[0] - 1][1] = 1u;
    return write_streaming(&m);
#endif
}

void radio_gain(int db) {
    db = db < RADIO_GAIN_MIN ? RADIO_GAIN_MIN : db > RADIO_GAIN_MAX ? RADIO_GAIN_MAX : db;
    if (R.gain_ok) __atomic_store_n(&R.gain_want, db, __ATOMIC_RELAXED);
}

static struct { uint32_t run, at, len16; } g_fields;    /* under R.mu */
void radio_fields(uint32_t run, uint32_t at, uint32_t len16) {
    pthread_mutex_lock(&R.mu);
    g_fields.run = run; g_fields.at = at; g_fields.len16 = len16;
    pthread_mutex_unlock(&R.mu);
}

/* A request with what is known of the fields now */
static req_t with_fields(req_t q) {
    pthread_mutex_lock(&R.mu);
    const uint32_t at = g_fields.at, len16 = g_fields.run == R.run ? g_fields.len16 : HB_NONE;
    pthread_mutex_unlock(&R.mu);
    q.a[0] = hb_a0(q.a[0], len16); q.a[1] = hb_a1(q.a[1], at);
    return q;
}

static int g_again;                     /* atomic; stays until it is done, also over a break of the stream */
void radio_gain_again(int db) {
    if (!R.gain_ok) return;             /* unknown firmware: nothing is written there */
    radio_gain(db);
    __atomic_store_n(&g_again, 1, __ATOMIC_RELEASE);
}

static int stream(void) {
    R.piece = 0; R.beat = 0;
    R.head = R.off = R.len = 0; R.pos = 0; R.run++; R.have = R.queued = R.out_busy = 0;
#if TG_TUNE_LAYOUT == 2
    g_early.wr = g_early.rd = 0;
#endif
    for (unsigned i = 0; i < (unsigned)R.urbs; i++) if (submit_in(i) < 0) return -1;
    req_t q = R.first, more = R.first, last = R.first;
    more.a[3] |= IQP_F_CONTINUE;
    last.a[0] = R.small ? IQP_SMALL_URB / IQP_SMALL_BYTES : 1; last.a[3] = (last.a[3] | IQP_F_CONTINUE) & ~IQP_F_KEEP;
    if (ask(&q) < 0) return -1;
    while (!__atomic_load_n(&R.stop, __ATOMIC_ACQUIRE)) {
        const int want = __atomic_load_n(&R.gain_want, __ATOMIC_RELAXED);
        const int again = __atomic_load_n(&g_again, __ATOMIC_ACQUIRE);
        if (want == R.gain_now && !again) {
            const req_t next = with_fields(more);
            if (chunk(&q, &next) < 0) return -1;
            q = next;
            continue;
        }
        if (chunk(&q, NULL) < 0 || gain_set_gapless(want) < 0 || ask(&more) < 0) return -1;
        R.epoch_wait = R.small ? 4 * APPLIED : APPLIED;
        R.gain_now = want;
        if (again) __atomic_store_n(&g_again, 0, __ATOMIC_RELEASE);
        pthread_mutex_lock(&R.mu);
        R.st.gains++;
        pthread_mutex_unlock(&R.mu);
        q = more;
    }
    /* one request is still out; after it a last frame that stops the radio's buffer */
    return chunk(&q, &last) < 0 || chunk(&last, NULL) < 0 ? -1 : 0;
}

/* The requests and transfers for a stream, in small pieces or in whole frames */
static void plan(int small) {
    /* IQP_FMT_PH8X2: 2 bytes a sample in frames (and transfers) twice as long: as many samples a frame, so the hook's cost
     * per frame stays spread as thin (raw frames of a quarter of the samples took it to 50 core cycles a sample) */
    const int four = !small && (R.flags & IQP_F_FOUR) && R.antennas == RADIO_ALL, raw = four || ((R.flags & IQP_F_COMBINE) && R.antennas == RADIO_ALL);
    const unsigned hdr = (unsigned)sizeof(struct iqp_frame_hdr);
    R.urbs = small ? SMALL_URBS : URBS;
    /* one packet more than a frame: the zero-length packet the radio ends every frame with then completes the frame's own
     * transfer, not an empty one of its own (measured: half of all reaps were empty) */
    R.urb = small ? IQP_SMALL_URB : four ? RADIO_FRAME_MAX : (raw ? RADIO_FRAME_2 : RADIO_FRAME) + 1024u;
    R.first = (req_t){ MAGIC, CMD_IQ_STREAM_PACKED, { small ? SMALL_CHUNK : R.chunk, (uint32_t)R.antennas,
        small ? IQP_SMALL_N : four ? (RADIO_FRAME_MAX - 1024u - hdr) / 8u : raw ? (RADIO_FRAME_2 - hdr - IQP_PH8X2_PRELUDE) / 2u : RADIO_FRAME - hdr,
        (small ? R.flags : R.flags & ~IQP_F_CP_OFFLOAD) | IQP_F_KEEP } };
    __atomic_store_n(&R.small, small, __ATOMIC_RELEASE);
}

static void *reader(void *arg) {
    (void)arg;
    struct sched_param sp = { .sched_priority = RADIO_PRIO };
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    for (int tries = 0;; tries++) {
        const uint32_t before = R.st.frames;        /* only this thread writes it */
        R.unclean = 0;
        const int r = stream();
        queue_stop();
        if (r == 0) break;
        if (R.st.frames - before > 500) tries = 0;
        /* never a picture's worth from CP: the goggles combine the antennas. What worked and broke off is another matter */
        if (R.small && !__atomic_load_n(&R.stop, __ATOMIC_ACQUIRE) && (R.refused || (tries && R.st.frames < 500 && !R.unclean))) {
            fprintf(stderr, "radio: its second core %s, whole frames from now on\n", R.refused ? "does not answer" : "sends nothing");
            plan(0);
            tries = 0;
        }
        const int over = __atomic_load_n(&R.stop, __ATOMIC_ACQUIRE) || tries >= 3;
        pthread_mutex_lock(&R.mu);
        if (over) R.st.failed = 1;
        else R.st.restarts++;
        R.st.silent_ms = (uint32_t)((now_us() - R.good_us) / 1000u);
        pthread_mutex_unlock(&R.mu);
        if (over) break;
        usleep(300000);                 /* the hook gives up on the broken transfer */
        uint8_t junk[16384];
        while (bulk(R.ep_in, junk, sizeof junk, 50) > 0) { }
    }
    pthread_mutex_lock(&R.mu);
    pthread_cond_signal(&R.cv);
    pthread_mutex_unlock(&R.mu);
    void (*const take)(radio_frame_t *) = __atomic_load_n(&R.direct, __ATOMIC_ACQUIRE);
    if (take) take(NULL);
    return NULL;
}

void radio_direct(void (*take)(radio_frame_t *)) { __atomic_store_n(&R.direct, take, __ATOMIC_RELEASE); }
int radio_small(void) { return __atomic_load_n(&R.small, __ATOMIC_ACQUIRE); }

int radio_start_chunks(int antennas, uint32_t flags, unsigned frames) {
    if (frames < 1u || frames > 256u) return -1;
    R.antennas = antennas; R.flags = flags; R.chunk = frames; R.refused = 0;
    plan(TG_CAPS_CP && (flags & IQP_F_CP_OFFLOAD) && (flags & IQP_F_FOUR) && antennas == RADIO_ALL);
    __atomic_store_n(&R.stop, 0, __ATOMIC_RELEASE); R.wr = R.rd = 0; R.carry = 0;
    R.gain_in = R.gain_now;
    memset(&R.st, 0, sizeof R.st);
    R.st.tune_ms = R.tune_ms;
    R.good_us = now_us();
    if (R.small && !R.sbuf[0]) {
        for (int i = 0; i < SMALL_URBS; i++) {
            void *m = mmap(NULL, IQP_SMALL_URB, PROT_READ | PROT_WRITE, MAP_SHARED, R.fd, 0);
            if (m == MAP_FAILED) {
                fprintf(stderr, "radio: no memory for small pieces, whole frames instead\n");
                while (i--) { munmap(R.sbuf[i], IQP_SMALL_URB); R.sbuf[i] = NULL; }
                plan(0);
                break;
            }
            R.sbuf[i] = m;
        }
        if (R.small) twins_find();
    }
    if (pthread_create(&R.th, NULL, reader, NULL) != 0) return -1;
    R.running = 1;
    return 0;
}

int radio_start(int antennas, uint32_t flags) {
    return radio_start_chunks(antennas, flags, CHUNK);
}

radio_frame_t *radio_next(int ms) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    t.tv_nsec += (long)(ms % 1000) * 1000000L; t.tv_sec += ms / 1000;
    if (t.tv_nsec >= 1000000000L) { t.tv_nsec -= 1000000000L; t.tv_sec++; }
    pthread_mutex_lock(&R.mu);
    while (R.wr == R.rd && !R.st.failed)
        if (pthread_cond_timedwait(&R.cv, &R.mu, &t) != 0) break;
    radio_frame_t *f = R.wr == R.rd ? NULL : &R.ring[R.rd % RING];
    pthread_mutex_unlock(&R.mu);
    return f;
}

void radio_done(void) {
    pthread_mutex_lock(&R.mu);
    R.rd++;
    pthread_mutex_unlock(&R.mu);
}

void radio_stats(radio_stats_t *s) { pthread_mutex_lock(&R.mu); *s = R.st; pthread_mutex_unlock(&R.mu); }

void radio_stop(void) {
    if (!R.running) return;
    __atomic_store_n(&R.stop, 1, __ATOMIC_RELEASE);
    pthread_join(R.th, NULL);
    R.running = 0;
}

void radio_close(void) {
    if (R.fd < 0) return;
    radio_stop();
    if (R.gain_ok && gain_set_idle(RADIO_GAIN_NONE) < 0) fprintf(stderr, "radio: the stock gains were not restored\n");
    /* not back to O4's channels: it would link with an aircraft. Leaving analog restarts the radio anyway. */
    if (command(CMD_TUNE, PARK, NULL) < 0) fprintf(stderr, "radio: its search did not leave the channel\n");
    release();
}

void radio_close_tuned(void) {
    if (R.fd < 0) return;
    radio_stop();
    release();
}
