// SPDX-License-Identifier: AGPL-3.0-or-later
/* view/radio.c on the host against a pretended hook on a fake usbfs: the picture's radio_start asks for 64 frames a
 * request (as before), radio_start_chunks asks for the frames given, the stream delivers them at 15.36 Msps, and
 * radio_stop's wait is the requests it drains: two of chunk frames plus one frame. The fake device files and the
 * paths (TEST_ROOT, TG_PATH_USB_SYSFS, TG_PATH_USB_NODES) come from the generated test header in -I before device/sdk. */
#define _GNU_SOURCE
#include "../view/radio.c"
#include <assert.h>
#include <poll.h>
#include <sys/stat.h>
#include <sys/wait.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __func__, __LINE__, #c); fails++; } } while (0)

static double now_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000.0 + t.tv_nsec / 1e6;
}

/* ---- response queue: each CMD_IQ_STREAM_PACKED request gets a response of frames, frames produced at the radio rate ---- */
#define FRAME_MS (8176.0 / 15360.0)
typedef struct resp {
    uint8_t *buf;
    size_t len, pos;
    unsigned frames, frames_ready;
    int is_stream;
    struct resp *next;
} resp_t;
static resp_t *g_resp_head, *g_resp_tail;
static double g_due;
static unsigned g_req_frames[512];
static unsigned g_nreq;
static unsigned g_frames_delivered;          /* frames handed to host IN URBs */

static void resp_free(resp_t *r) { free(r->buf); free(r); }

static void resp_append(resp_t *r) {         /* the response the host will read */
    if (!g_resp_tail) g_resp_head = r; else g_resp_tail->next = r;
    g_resp_tail = r;
    g_due = now_ms() + FRAME_MS;             /* the header is ready; the first frame comes one frame time later */
}

static void resp_pump(double now) {
    while (now >= g_due) {
        resp_t *r = g_resp_head;
        while (r && (!r->is_stream || r->frames_ready >= r->frames)) r = r->next;
        if (!r) break;
        r->frames_ready++;
        g_due += FRAME_MS;
    }
}

static size_t resp_avail(const resp_t *r) {
    if (!r->is_stream) return r->len;
    size_t a = sizeof(rsp_t) + (size_t)r->frames_ready * 8192u;
    if (r->frames_ready == r->frames) a += sizeof(struct iqp_stats);
    return a < r->len ? a : r->len;
}

static resp_t *resp_stream(unsigned frames, uint32_t n, uint32_t flags) {
    resp_t *r = calloc(1, sizeof *r);
    (void)flags;
    const unsigned fmt = IQP_FMT_PHASE8;
    if (!frames) frames = 256;
    r->is_stream = 1;
    r->frames = frames;
    r->len = sizeof(rsp_t) + (size_t)frames * (size_t)(n + sizeof(struct iqp_frame_hdr)) + sizeof(struct iqp_stats);
    r->buf = malloc(r->len);
    assert(r->buf);
    const rsp_t hdr = { MAGIC, CMD_IQ_STREAM_PACKED, IQP_STATUS(n, fmt, 0), (uint32_t)(r->len - sizeof(rsp_t)) };
    memcpy(r->buf, &hdr, sizeof hdr);
    size_t o = sizeof hdr;
    for (unsigned i = 0; i < frames; i++) {
        struct iqp_frame_hdr fh = { .magic = IQP_MAGIC, .seq = (uint16_t)i, .fmt = (uint8_t)fmt, .shift = 0, .n = (uint16_t)n, .peak = 80 };
        memcpy(r->buf + o, &fh, sizeof fh); o += sizeof fh;
        memset(r->buf + o, 0, n); o += n;
    }
    struct iqp_stats st;
    memset(&st, 0, sizeof st);
    st.magic = IQP_STATS_MAGIC;
    memcpy(r->buf + o, &st, sizeof st);
    return r;
}

static resp_t *resp_bulk(const uint8_t *req, unsigned len) {
    resp_t *r = calloc(1, sizeof *r);
    uint32_t cmd = len >= 8 ? ((const uint32_t *)req)[1] : 0;
    uint32_t status = 0, plen = 0;
    uint8_t pl[64];
    memset(pl, 0, sizeof pl);
    if (cmd == CMD_PING) { status = IQP_PROTO; plen = 32; }
    else if (cmd == CMD_READ) { plen = 4; }
    const rsp_t h = { MAGIC, cmd, status, plen };
    r->len = sizeof h + plen;
    r->buf = malloc(r->len);
    memcpy(r->buf, &h, sizeof h);
    memcpy(r->buf + sizeof h, pl, plen);
    return r;
}

/* ---- the fake usbfs ---- */
static struct usbdevfs_urb *g_pend[512];
static int g_npend;
static struct usbdevfs_urb *g_done[600];
static int g_ndone;
static uint8_t g_bulk_in[4096];
static size_t g_bulk_len, g_bulk_pos;
static int g_got_stream;

static void done_push(struct usbdevfs_urb *u) { if (g_ndone < 600) g_done[g_ndone++] = u; }

int __wrap_ioctl(int fd, unsigned long request, void *arg) {
    (void)fd;
    if (request == USBDEVFS_CLAIMINTERFACE) return 0;
    if (request == USBDEVFS_BULK) {
        struct usbdevfs_bulktransfer *b = arg;
        if ((int)b->ep == R.ep_out) {
            resp_t *r = resp_bulk(b->data, b->len);
            g_bulk_len = r->len; g_bulk_pos = 0;
            memcpy(g_bulk_in, r->buf, r->len < sizeof g_bulk_in ? r->len : sizeof g_bulk_in);
            resp_free(r);
            return (int)b->len;
        }
        if ((int)b->ep == R.ep_in) {
            size_t left = g_bulk_len - g_bulk_pos;
            size_t k = b->len < left ? b->len : left;
            if (g_bulk_pos == 0) k = sizeof(rsp_t) < left ? sizeof(rsp_t) : left;   /* the hook writes header and payload apart */
            if (k) memcpy(b->data, g_bulk_in + g_bulk_pos, k);
            g_bulk_pos += k;
            return (int)k;
        }
        return -1;
    }
    if (request == USBDEVFS_SUBMITURB) {
        struct usbdevfs_urb *u = arg;
        if (u->endpoint == R.ep_out) {
            const req_t *q = (const req_t *)u->buffer;
            if (q->magic == MAGIC && q->cmd == CMD_IQ_STREAM_PACKED) {
                unsigned frames = q->a[0] & 0xffffu;
                if (g_nreq < sizeof g_req_frames / sizeof g_req_frames[0]) g_req_frames[g_nreq++] = frames;
                g_got_stream++;
                resp_t *r = resp_stream(frames, q->a[2], q->a[3]);
                resp_append(r);
            }
            u->status = 0; u->actual_length = (int)u->buffer_length;
            done_push(u);
            return 0;
        }
        if (g_npend < 512) g_pend[g_npend++] = u;
        return 0;
    }
    if (request == USBDEVFS_REAPURBNDELAY) {
        struct usbdevfs_urb **pu = arg;
        if (g_ndone) {
            *pu = g_done[0];
            memmove(g_done, g_done + 1, sizeof g_done[0] * (size_t)(g_ndone - 1));
            g_ndone--;
            return 0;
        }
        const double now = now_ms();
        resp_pump(now);
        while (g_npend) {
            struct usbdevfs_urb *u = g_pend[0];
            /* the response at the head only: its bytes come before anything from the next request */
            resp_t *r = g_resp_head;
            if (!r || resp_avail(r) <= r->pos) break;
            const size_t av = resp_avail(r) - r->pos;
            size_t k = (size_t)u->buffer_length < av ? (size_t)u->buffer_length : av;
            memcpy(u->buffer, r->buf + r->pos, k);
            if (r->is_stream) {
                const size_t p0 = r->pos, p1 = r->pos + k;
                const unsigned f0 = p0 <= sizeof(rsp_t) ? 0u : (unsigned)((p0 - sizeof(rsp_t)) / 8192u);
                unsigned f1 = p1 <= sizeof(rsp_t) ? 0u : (unsigned)((p1 - sizeof(rsp_t)) / 8192u);
                if (f1 > r->frames) f1 = r->frames;
                if(f1 > f0) g_frames_delivered += f1 - f0;
            }
            r->pos += k;
            u->status = 0; u->actual_length = (int)k;
            memmove(g_pend, g_pend + 1, sizeof g_pend[0] * (size_t)(--g_npend));
            /* free fully read responses at the head */
            while (g_resp_head && g_resp_head->pos >= g_resp_head->len) {
                resp_t *x = g_resp_head;
                g_resp_head = x->next;
                if (!g_resp_head) g_resp_tail = NULL;
                resp_free(x);
            }
            *pu = u;
            return 0;
        }
        errno = EAGAIN;
        return -1;
    }
    if (request == USBDEVFS_DISCARDURB) {
        struct usbdevfs_urb *u = arg;
        for (int i = 0; i < g_npend; i++)
            if (g_pend[i] == u) {
                memmove(g_pend + i, g_pend + i + 1, sizeof g_pend[0] * (size_t)(g_npend - i - 1));
                g_npend--;
                u->status = -2;
                done_push(u);
                return 0;
            }
        /* already completed in g_done: stays there; never submitted: nothing to do */
        return 0;
    }
    return -1;
}

int __wrap_poll(struct pollfd *fds, nfds_t n, int ms) {
    (void)fds; (void)n;
    const double now = now_ms();
    resp_pump(now);
    if (g_npend && g_due > now) {
        double w = g_due - now;
        if (w > ms) w = ms;
        if (w > 0) usleep((useconds_t)(w * 1000));
    }
    if (g_npend && now_ms() >= g_due) {
        for (nfds_t i = 0; i < n; i++) fds[i].revents = POLLOUT;
        return 1;
    }
    return 0;
}

/* ---- fake device files ---- */
static void wfile(const char *path, const char *text) {
    FILE *f = fopen(path, "w");
    assert(f);
    fputs(text, f);
    fclose(f);
}

static void setup_root(void) {
    char p[400];
    mkdir(TEST_ROOT, 0755);
    snprintf(p, sizeof p, "%s/sys", TEST_ROOT); mkdir(p, 0755);
    snprintf(p, sizeof p, "%s/sys/1-1", TEST_ROOT); mkdir(p, 0755);
    snprintf(p, sizeof p, "%s/sys/1-1/idVendor", TEST_ROOT); wfile(p, "2ca3\n");
    snprintf(p, sizeof p, "%s/sys/1-1/idProduct", TEST_ROOT); wfile(p, "1020\n");
    snprintf(p, sizeof p, "%s/sys/1-1/busnum", TEST_ROOT); wfile(p, "1\n");
    snprintf(p, sizeof p, "%s/sys/1-1/devnum", TEST_ROOT); wfile(p, "2\n");
    snprintf(p, sizeof p, "%s/dev", TEST_ROOT); mkdir(p, 0755);
    snprintf(p, sizeof p, "%s/dev/001", TEST_ROOT); mkdir(p, 0755);
    snprintf(p, sizeof p, "%s/dev/001/002", TEST_ROOT);
    FILE *f = fopen(p, "w");
    assert(f);
    const uint8_t d[9 + 9 + 7 + 7] = {
        9, 2, 0x20, 0, 1, 0, 0, 0x80, 50,
        9, 4, 10, 0, 2, 0xff, 0, 0, 0,
        7, 5, 0x81, 2, 0, 0, 0,
        7, 5, 0x02, 2, 0, 0, 0,
    };
    assert(fwrite(d, 1, sizeof d, f) == sizeof d);
    fclose(f);
}

static void run_case(unsigned frames, unsigned expect_req, double max_stop_ms, unsigned max_drain) {
    for (int i = 0; i < 3; i++) { char p[400]; snprintf(p, sizeof p, "%s/run", TEST_ROOT); mkdir(p, 0755); }
    radio_gain(10);
    CHECK(radio_tune(5658) == 0);
    g_nreq = 0; g_frames_delivered = 0;
    const double s0 = now_ms();
    CHECK(radio_start_chunks(RADIO_ALL, RADIO_FLAGS, frames) == 0);
    radio_frame_t *f = radio_next(300);
    CHECK(f && f->u.h.magic == IQP_MAGIC && f->u.h.n == 8176);
    if (f) radio_done();
    CHECK(g_nreq >= 1 && g_req_frames[0] == expect_req);
    const double t0 = now_ms(), d0 = (double)g_frames_delivered;
    radio_stop();
    const double dt = now_ms() - t0;
    const unsigned drained = g_frames_delivered - (unsigned)d0;
    printf("chunk %u: first request %u frames, start->first frame %.1f ms, stop %.1f ms, drained %u frames (with the consumer's %u frames of stream)\n",
           frames, g_nreq ? g_req_frames[0] : 0, t0 - s0, dt, drained, (unsigned)d0);
    CHECK(dt <= max_stop_ms);
    CHECK(drained <= max_drain);
}

int main(void) {
    setup_root();
    if (radio_open() != 0) { puts("radio_open failed"); return 1; }
    run_case(4, 4, 25.0, 2 * 4 + 4);
    run_case(8, 8, 30.0, 2 * 8 + 4);
    /* the picture's own radio_start is unchanged: a 64-frame request, and a stop that waits out the chunks */
    g_nreq = 0; g_frames_delivered = 0;
    radio_tune(5695);
    CHECK(radio_start(RADIO_ALL, RADIO_FLAGS) == 0);
    radio_frame_t *f = radio_next(300);
    CHECK(f && f->u.h.n == 8176);
    if (f) radio_done();
    CHECK(g_nreq >= 1 && g_req_frames[0] == 64);
    double t0 = now_ms();
    radio_stop();
    double dt = now_ms() - t0;
    printf("radio_start (picture): first request %u frames, stop %.1f ms, drained %u frames\n", g_req_frames[0], dt, g_frames_delivered);
    CHECK(dt > 25.0);                          /* still waits out the 64-frame chunks */
    CHECK(radio_start_chunks(RADIO_ALL, RADIO_FLAGS, 0) < 0);
    CHECK(radio_start_chunks(RADIO_ALL, RADIO_FLAGS, 257) < 0);
    radio_close();
    if (fails) { printf("%d checks failed\n", fails); return 1; }
    puts("ok");
    return 0;
}
