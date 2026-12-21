// SPDX-License-Identifier: AGPL-3.0-or-later
/* radio_tune's skip of a tune to the channel the radio already holds (view/radio.c), against a fake of the hook's
 * bulk endpoints: when it may skip, that a failed tune leaves no stale word behind, and that the hook's CUR_NF wait
 * (the second word of a tune's answer) is kept apart from a skipped tune's. */
#define _GNU_SOURCE
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <linux/usbdevice_fs.h>

static int g_tunes, g_fail_tune;
static uint32_t q_nf;
static uint32_t g_pending_cmd, g_pending_status, g_hook_ms, g_body_next;
static int fake_ioctl(int fd, unsigned long req, ...);
#define ioctl fake_ioctl
#include "../view/radio.c"
#undef ioctl

/* the hook: a tune answers status 0 with {CUR_NF, ms waited}, a write answers with its word count and no body */
static int fake_ioctl(int fd, unsigned long req, ...) {
    (void)fd;
    va_list ap;
    va_start(ap, req);
    struct usbdevfs_bulktransfer *b = va_arg(ap, struct usbdevfs_bulktransfer *);
    va_end(ap);
    if (req != USBDEVFS_BULK) return -1;
    if (b->ep == 1) {
        req_t q;
        memcpy(&q, b->data, sizeof q);
        if (q.cmd == CMD_TUNE) {
            g_tunes++;
            q_nf = q.a[0];
            if (g_fail_tune) return -1;
        }
        g_pending_cmd = q.cmd;
        g_pending_status = q.cmd == CMD_WRITE ? q.a[0] : 0;
        return (int)b->len;
    }
    if (g_body_next) {
        const uint32_t body[2] = { q_nf, g_hook_ms };
        g_body_next = 0;
        memcpy(b->data, body, sizeof body);
        return (int)sizeof body;
    }
    g_body_next = g_pending_cmd == CMD_TUNE;
    const rsp_t r = { MAGIC, g_pending_cmd, g_pending_status, g_body_next ? 8u : 0u };
    memcpy(b->data, &r, sizeof r);
    return (int)sizeof r;
}

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __func__, __LINE__, #c); fails++; } } while (0)

static void reset(int gain_ok, int tuned) {
    R.fd = 3; R.ep_out = 1; R.ep_in = 0x81;
    R.gain_ok = gain_ok;
    R.tuned = tuned;
    g_tunes = g_fail_tune = 0;
    g_hook_ms = g_body_next = 0;
    R.tune_ms = 0;
}

int main(void) {
    const int nf = 2284 + 5880 - 5470;

    reset(1, nf);                       /* only the G3 has a trusted tuned word */
    CHECK(radio_tune(5880) == 0 && g_tunes == (TG_TUNE_LAYOUT == 2));

    reset(0, nf);                       /* another firmware: the word at TUNED is anybody's */
    CHECK(radio_tune(5880) == 0 && g_tunes == 1);

    reset(1, nf);                       /* a failed tune to another channel: the radio may have moved */
    g_fail_tune = 1;
    CHECK(radio_tune(5806) < 0 && R.tuned == 0);
    g_fail_tune = 0;
    g_tunes = 0;
    CHECK(radio_tune(5880) == 0 && g_tunes == 1);       /* the old channel is tuned, not skipped */
    CHECK(R.tuned == nf);

    reset(1, 0);                        /* the hook waited 87 ms for L1C: the tune keeps it for the start's stats */
    g_hook_ms = 87;
    CHECK(radio_tune(5880) == 0 && R.tune_ms == 87);
    if (TG_TUNE_LAYOUT == 2) {
        CHECK(radio_tune(5880) == 0 && g_tunes == 2 && R.tune_ms == 87);
    } else {
        CHECK(radio_tune(5880) == 0 && g_tunes == 1 && R.tune_ms == 0);     /* skipped: no wait to report */
    }

    if (fails) { printf("%d checks failed\n", fails); return 1; }
    puts("ok");
    return 0;
}
