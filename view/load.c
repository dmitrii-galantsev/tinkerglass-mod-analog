// SPDX-License-Identifier: AGPL-3.0-or-later
// The way in is from OpenDJI's sdr/s2_ap_bringup.py, Copyright (c) 2026 LAP87, MIT (LICENSE.OpenDJI).
#include "load.h"
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/usbdevice_fs.h>
#include <poll.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/system_properties.h>
#include <termios.h>
#include <unistd.h>
#include "radio.h"
#include "tg_contract.h"
#include "../gen/tg_analog_contract.h"
#include "../hook/cp_offload.h"

#define AGENT     "dji.sdrs_agent_service"      /* 1 / 0: init starts / stops the radio's stock service */
#define AGENT_SVC "init.svc.dji_sdrs_agent"
/* The stock service cuts the radio's power when the goggles save some (a video from the Album, for one), and a
 * new one does not know that it is off. Exported only once that has happened. In its order. */
#define POWER_1   TG_PATH_RADIO_POWER_1
#define POWER_2   TG_PATH_RADIO_POWER_2
#define RESET     TG_PATH_RADIO_RESET
#define CONSOLE   TG_PATH_RADIO_CONSOLE         /* the boot loader's */
#define FW        TG_PATH_RADIO_FIRMWARE "/"
#define CALI      TG_PATH_RADIO_CALIBRATION "/"
/* DJI's service keeps one set of radio images per aircraft type and copies the last aircraft's into FW, so FW
 * may hold any of them. Our addresses are the O4 Air Unit Pro's. CALI's cp_nvram is the current type's pairing,
 * and with another type's the radio searches where radio_park cannot move it: the set's own blank one is sent.
 * The stock service stays off while the hook runs, as it writes the radio's copy back over CALI's (measured). */
#define SET       TG_PATH_RADIO_FIRMWARE_SET "/"

/* What the stock service sends, in its order */
static const struct { const char *part, *file; } STAGE[] = {
    { "modem-pub_key", FW "bootarea.img" },       { "modem-sparrow-scp", SET "scp.img" },
    { "modem-sparrow-info", SET "share_info.bin" }, { "modem-sparrow-amt", CALI "amt.bin" },
    { "modem-sparrow-pwr", SET "pwr.bin" },       { "modem-sparrow-cpnvram", SET "cp_nvram.bin" },
    { "modem-sparrow-rfnvram", CALI "rf_nvram.bin" }, { "modem-sparrow-ipc", SET "ipc.bin" },
    { "modem-sparrow-dsp", SET "dsp.img" },       { "modem-sparrow-l1c", SET "l1c.img" },
    { "modem-sparrow-cp", SET "cp.img" },         { "modem-sparrow-ap", SET "ap.img" },
};

/* The radio's loader values are per-platform in contract.json ("radio"). The hook takes the place of
 * one entry in the firmware's list of start functions and calls the one it replaced. */
#define HOOK_AT    TG_RADIO_HOOK_AT
#define HOOK_MAX   TG_RADIO_HOOK_MAX
#define HOOK_MIN   TG_RADIO_HOOK_MIN
#define START_SLOT TG_RADIO_START_SLOT
#define START_WORD TG_RADIO_START_WORD
#define DOWNLOAD   TG_RADIO_DOWNLOAD                  /* where the boot loader puts what it is sent */
/* The boot loader's jump table by partition: 0x57 "done", 0x06 "start the firmware" */
#define LK_AFTER_AP TG_RADIO_LK_AFTER_AP
static const uint32_t LK_AFTER_DATA[] = TG_RADIO_LK_AFTER_DATA;
/* The band table: the calibrated 5725-5875 MHz entry made to cover 5470-5970, all analog channels.
 * A stock word of 0 is not verified on this platform and is not checked. */
#define BANDS TG_RADIO_BAND_ADDR_COUNT
static const uint32_t BAND_ADDR[BANDS] = TG_RADIO_BAND_ADDR;
static const uint32_t BAND_STOCK[BANDS] = TG_RADIO_BAND_STOCK;
static const uint32_t BAND_OURS[BANDS] = TG_RADIO_BAND_OURS;

static const volatile int *g_stop;
static int stopped(void) { return g_stop && *g_stop; }

static int fail(const char *f, ...) {
    char b[512];
    va_list a;
    va_start(a, f);
    int k = snprintf(b, sizeof b, "radio: ");
    k += vsnprintf(b + k, sizeof b - (size_t)k, f, a);
    va_end(a);
    if (k >= (int)sizeof b - 1) k = (int)sizeof b - 2;
    b[k++] = '\n';
    (void)!write(STDERR_FILENO, b, (size_t)k);       /* one write: a line another process prints cannot land inside it */
    return -1;
}

/* ---- USB: the radio shows up as three devices in turn ---- */
static int usb_find(int vendor, int product, char path[64]) {
    DIR *d = opendir(TG_PATH_USB_SYSFS);
    path[0] = 0;
    for (struct dirent *e; d && !path[0] && (e = readdir(d));) {
        long v[4];
        static const char *const F[4] = { "idVendor", "idProduct", "busnum", "devnum" };
        if (e->d_name[0] == '.' || strchr(e->d_name, ':')) continue;
        for (int i = 0; i < 4; i++) {
            char p[300], b[16] = "";
            snprintf(p, sizeof p, TG_PATH_USB_SYSFS "/%s/%s", e->d_name, F[i]);
            int fd = open(p, O_RDONLY | O_CLOEXEC);
            ssize_t n = fd >= 0 ? read(fd, b, sizeof b - 1) : -1;
            if (fd >= 0) close(fd);
            v[i] = n > 0 ? strtol(b, NULL, i < 2 ? 16 : 10) : -1;
        }
        if (v[0] == vendor && v[1] == product) snprintf(path, 64, TG_PATH_USB_NODES "/%03ld/%03ld", v[2], v[3]);
    }
    if (d) closedir(d);
    return path[0] != 0;
}

static int usb_wait(int vendor, int product, int ms) {
    const uint64_t end = now_us() + (uint64_t)ms * 1000;
    do {
        char path[64];
        if (usb_find(vendor, product, path)) {
            int fd = open(path, O_RDWR | O_CLOEXEC);
            unsigned iface = 0;
            if (fd >= 0 && (product == 0x1020 || ioctl(fd, USBDEVFS_CLAIMINTERFACE, &iface) == 0)) return fd;
            if (fd >= 0) close(fd);
        }
        usleep(50000);
    } while (now_us() < end && !stopped());
    return -1;
}

static int bulk(int fd, int ep, const void *data, unsigned len, unsigned ms) {
    struct usbdevfs_bulktransfer b = { .ep = (unsigned)ep, .len = len, .timeout = ms, .data = (void *)data };
    return ioctl(fd, USBDEVFS_BULK, &b);
}

static uint8_t *slurp(const char *path, size_t max, size_t *len) {
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    uint8_t *b = fd >= 0 ? calloc(1, max + 4) : NULL;
    ssize_t n = 0;
    *len = 0;
    while (b && *len <= max && (n = read(fd, b + *len, max + 1 - *len)) > 0) *len += (size_t)n;
    if (fd >= 0) close(fd);
    if (b && n >= 0 && *len && *len <= max) return b;
    fail("cannot read %s", path);
    free(b);
    return NULL;
}

/* The chip's own loader takes the boot loader: a header with sums, then the image; it answers every
 * step with a letter. */
static int send_bootloader(int fd) {
    size_t n;
    uint8_t *b = slurp(FW "bootarea.img", 0x38000, &n), r[512];
    if (!b) return -1;
    uint32_t sum = 0, hello = 0x7c2a5260u, h[4] = { 0x7c2a5242u, (uint32_t)n };
    for (size_t i = 0; i + 3 < n; i += 4) { uint32_t w; memcpy(&w, b + i, 4); sum += w; }
    h[2] = sum; h[3] = h[0] + h[1] + sum;
    const int ok = bulk(fd, 0x01, &hello, 4, 2000) == 4 && bulk(fd, 0x81, r, sizeof r, 3000) > 0 && r[0] == 'D' &&
                   bulk(fd, 0x01, h, 16, 3000) == 16 && bulk(fd, 0x81, r, sizeof r, 3000) > 0 && r[0] == 'J' &&
                   bulk(fd, 0x01, b, (unsigned)n, 8000) == (int)n && bulk(fd, 0x81, r, sizeof r, 5000) > 0 && r[0] == 'I';
    free(b);
    return ok ? 0 : fail("the boot loader was not taken");
}

/* The boot loader speaks fastboot */
static int fastboot(int fd, const char *want, unsigned ms) {
    char r[513];
    for (int i = 0; i < 64; i++) {
        int n = bulk(fd, 0x81, r, sizeof r - 1, ms);
        if (n < 4) return -1;
        r[n] = 0;
        if (!strncmp(r, want, 4)) return 0;
        if (strncmp(r, "INFO", 4)) return fail("boot loader: %.60s", r);
    }
    return -1;
}

static int fb_send(int fd, const char *part, const uint8_t *b, size_t n) {
    char c[80];
    snprintf(c, sizeof c, "download:%08x", (unsigned)n);
    if (bulk(fd, 0x01, c, (unsigned)strlen(c), 3000) < 0 || fastboot(fd, "DATA", 5000) < 0) return -1;
    for (size_t o = 0; o < n;) {
        int k = bulk(fd, 0x01, b + o, n - o > 16384 ? 16384 : (unsigned)(n - o), 10000);
        if (k <= 0) return -1;
        o += (size_t)k;
    }
    if (fastboot(fd, "OKAY", 10000) < 0) return -1;
    if (!part) return 0;
    snprintf(c, sizeof c, "flash:%s", part);        /* its name; it goes to the radio's RAM */
    return bulk(fd, 0x01, c, (unsigned)strlen(c), 3000) < 0 ? -1 : fastboot(fd, "OKAY", 15000);
}

static int fb_file(int fd, const char *part, const char *file) {
    size_t n;
    uint8_t *b = slurp(file, 0xfffff, &n);
    const int r = b ? fb_send(fd, part, b, n) : -1;
    free(b);
    return r < 0 ? fail("%s was not taken", part) : 0;
}

/* ---- the boot loader's console ---- */
static int console_open(void) {
    int fd = open(CONSOLE, O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
    struct termios t;
    if (fd < 0 || tcgetattr(fd, &t) < 0) { if (fd >= 0) close(fd); return fail("%s: %s", CONSOLE, strerror(errno)); }
    cfmakeraw(&t);
    cfsetspeed(&t, B921600);
    t.c_cflag |= CLOCAL | CREAD;
    tcsetattr(fd, TCSANOW, &t);
    return fd;
}

/* Reads until the prompt comes back (after the echo of the command), or ms are over */
static int console_read(int fd, char *out, size_t max, int ms) {
    const uint64_t end = now_us() + (uint64_t)ms * 1000;
    size_t n = 0;
    while (now_us() < end) {
        struct pollfd p = { .fd = fd, .events = POLLIN };
        if (poll(&p, 1, TG_LOAD_QUIET_MS) <= 0) {
            if (n >= 2 && !memcmp(out + n - 2, "] ", 2)) return 1;
            continue;
        }
        ssize_t k = read(fd, out + n, max - 1 - n);
        if (k > 0) n += (size_t)k;
        if (n > max - 256) { memmove(out, out + n - 256, 256); n = 256; }
        out[n] = 0;
    }
    return 0;
}

static int console(int fd, char *out, size_t max, const char *f, ...) {
    char c[80];
    va_list a;
    va_start(a, f);
    int n = vsnprintf(c, sizeof c - 1, f, a);
    va_end(a);
    c[n++] = '\r';
    tcflush(fd, TCIFLUSH);
    out[0] = 0;
    if (write(fd, c, (size_t)n) != n) return -1;
    return console_read(fd, out, max, 600) ? 0 : fail("the boot loader's console does not answer (%.*s)", n - 1, c);
}

static int word_at(int fd, uint32_t addr, uint32_t *v) {
    char o[1024], at[16], *p;
    if (console(fd, o, sizeof o, "dw 0x%x 4", addr) < 0) return -1;
    snprintf(at, sizeof at, "0x%08x:", addr);
    for (char *q = o; *q; q++) if (*q >= 'A' && *q <= 'F') *q += 32;
    if (!(p = strstr(o, at))) return -1;
    *v = (uint32_t)strtoul(p + strlen(at), NULL, 16);
    return 0;
}

static int word_is(int fd, uint32_t addr, uint32_t want) {
    uint32_t v;
    return word_at(fd, addr, &v) == 0 && v == want;
}

static int set_word(int fd, uint32_t addr, uint32_t v) {
    char o[512];
    return console(fd, o, sizeof o, "mw 0x%x 0x%08x", addr, v);
}

/* ---- */
/* The stock service; 0 once it runs or has stopped, -1 if not within ms */
static int agent(int on, int ms) {
    char v[PROP_VALUE_MAX];
    if (__system_property_set(AGENT, on ? "1" : "0") != 0) return fail("the stock service cannot be %s", on ? "started" : "stopped");
    for (int t = 0;; t += 50) {
        if (__system_property_get(AGENT_SVC, v) > 0 && !strcmp(v, on ? "running" : "stopped")) return 0;
        if (t >= ms) return -1;
        usleep(50000);
    }
}
#define AGENT_MS 3000

static int power_on(const char *pin) {
    char v = '1';
    int fd = open(pin, O_RDWR | O_CLOEXEC);
    if (fd < 0) return 0;
    const int off = pread(fd, &v, 1, 0) == 1 && v == '0';
    if (off && pwrite(fd, "1", 1, 0) != 1) fail("%s: %s", pin, strerror(errno));
    close(fd);
    return off;
}

static int reset(int ms) {
    int fd = open(RESET, O_WRONLY | O_CLOEXEC);
    if (fd < 0) return fail("%s: %s", RESET, strerror(errno));
    int ok = write(fd, "0", 1) == 1;
    if (power_on(POWER_1) | power_on(POWER_2)) fprintf(stderr, "radio: its power was off\n");
    usleep(20000);
    ok &= write(fd, "1", 1) == 1;
    close(fd);
    /* the kernel notices a little later; until then the old device is still listed */
    char path[64];
    for (int i = 0; i < ms / 20 && usb_find(0x2ca3, 0x1020, path); i++) usleep(20000);
    return ok ? 0 : -1;
}

#if TG_FOUR_ENABLE
/* All four receivers on (contract.json, "four"; by LAP87, from Raven). The branch into the new code comes last. */
static int put_words(int tty, uint32_t at, const uint32_t *w, size_t n) {
    for (size_t i = 0; i < n; i++)
        if (set_word(tty, at + (uint32_t)i * 4u, w[i]) < 0 || !word_is(tty, at + (uint32_t)i * 4u, w[i])) return fail("four antennas: 0x%x was not written", at + (uint32_t)i * 4u);
    return 0;
}

static int zeros(int tty, uint32_t at, size_t n) {
    for (size_t i = 0; i < n; i++) if (!word_is(tty, at + (uint32_t)i * 4u, 0u)) return 0;
    return 1;
}

static int four_antennas(int tty) {
    static const uint32_t at[] = TG_FOUR_AT, stock[] = TG_FOUR_STOCK, ours[] = TG_FOUR_OURS, sync[] = TG_FOUR_SYNC, trace[] = TG_FOUR_TRACE;
    static const uint32_t entry[] = { TG_FOUR_ENTRY_OURS };
    for (size_t i = 0; i < TG_FOUR_AT_COUNT; i++)
        if (!word_is(tty, at[i], stock[i])) return fail("four antennas: 0x%x is not stock, leaving it alone", at[i]);
    if (!word_is(tty, TG_FOUR_ENTRY_AT, TG_FOUR_ENTRY_STOCK) || !zeros(tty, TG_FOUR_SYNC_AT, TG_FOUR_SYNC_COUNT) || !zeros(tty, TG_FOUR_TRACE_AT, TG_FOUR_TRACE_COUNT))
        return fail("four antennas: the place for the new code is not stock, leaving it alone");
    if (put_words(tty, TG_FOUR_SYNC_AT, sync, TG_FOUR_SYNC_COUNT) < 0 || put_words(tty, TG_FOUR_TRACE_AT, trace, TG_FOUR_TRACE_COUNT) < 0) return -1;
    for (size_t i = 0; i < TG_FOUR_AT_COUNT; i++) if (put_words(tty, at[i], &ours[i], 1) < 0) return -1;
    if (put_words(tty, TG_FOUR_ENTRY_AT, entry, 1) < 0) return -1;
    fprintf(stderr, "radio: all four receivers on\n");
    return 0;
}
#endif

#define START_RETRY_NO_CP (-2)

/* The second core's idle loop: one word to patch on the Goggles 3, two on the N3, whose loop is not aligned to a word */
static int idle_is(int tty, int ours) {
    return word_is(tty, TG_CP_IDLE_AT, ours ? TG_CP_IDLE_OURS : TG_CP_IDLE_ORIG) &&
           (!TG_CP_IDLE2_AT || word_is(tty, TG_CP_IDLE2_AT, ours ? TG_CP_IDLE2_OURS : TG_CP_IDLE2_ORIG));
}
static int idle_set(int tty, int ours) {
    return set_word(tty, TG_CP_IDLE_AT, ours ? TG_CP_IDLE_OURS : TG_CP_IDLE_ORIG) < 0 ||
           (TG_CP_IDLE2_AT && set_word(tty, TG_CP_IDLE2_AT, ours ? TG_CP_IDLE2_OURS : TG_CP_IDLE2_ORIG) < 0) ? -1 : 0;
}

static int start_with(const uint8_t *hook, size_t n, const uint8_t *cp, size_t cp_n) {
    char o[1024];
    int fd = usb_wait(0x2ca3, 0x0040, 8000);
    if (fd < 0) return fail("it did not come up after the reset");
    int r = send_bootloader(fd);
    close(fd);
    if (r < 0) return -1;
    if ((fd = usb_wait(0x18d1, 0xd00d, 8000)) < 0) return fail("its boot loader did not come up");
    const int tty = console_open();
    r = -1;
    if (tty < 0) goto out;
    for (int i = 0; i < 8 && r < 0; i++) {              /* past what it prints at its start */
        if (write(tty, "\r", 1) != 1) break;
        r = console_read(tty, o, sizeof o, 300) ? 0 : -1;
    }
    if (r < 0) { fail("no prompt from the boot loader"); goto out; }
    r = -1;
    if (console(tty, o, sizeof o, "mb 0x%x 0x57", LK_AFTER_AP) < 0) goto out;
    for (size_t i = 0; i < sizeof STAGE / sizeof *STAGE; i++) if (stopped() || fb_file(fd, STAGE[i].part, STAGE[i].file) < 0) goto out;
    uint32_t start = 0;
    int known = word_at(tty, START_SLOT, &start) == 0 && start == START_WORD;
    for (size_t i = 0; known && i < BANDS; i++) known = word_is(tty, BAND_ADDR[i], BAND_STOCK[i]);
#if TG_CAL_QUICK_DC_AT
    known = known && word_is(tty, TG_CAL_QUICK_DC_AT, TG_CAL_QUICK_DC_STOCK);
#endif
    if (!known) { fail("unknown firmware (0x%x = 0x%08x), leaving it alone", START_SLOT, start); goto out; }
    if (fb_send(fd, NULL, hook, n) < 0) goto out;
    if (console(tty, o, sizeof o, "mc 0x%x 0x%x 0x%x", DOWNLOAD, HOOK_AT, (unsigned)(n + 0xfff) & ~0xfffu) < 0) goto out;
    for (size_t i = 0; i + 4 <= n && !stopped(); i += (n / 8) & ~3u) {
        uint32_t w;
        memcpy(&w, hook + i, 4);
        if (!word_is(tty, HOOK_AT + (uint32_t)i, w)) { fail("the hook did not arrive whole"); goto out; }
    }
    if (stopped()) goto out;
#if TG_FOUR_ENABLE
    if (four_antennas(tty) < 0) goto out;
#endif
#if TG_SEIZE_ENABLE
    {
        static const uint32_t stub[] = TG_SEIZE_STUB_WORDS;
        static const uint32_t stock[] = TG_SEIZE_HOOK_STOCK;
        static const uint32_t ours[] = TG_SEIZE_HOOK_OURS;
        int ok = 1;
        for (size_t i = 0; i < TG_SEIZE_HOOK_STOCK_COUNT && ok; i++)
            ok = word_is(tty, TG_SEIZE_HOOK_AT + (uint32_t)i * 4u, stock[i]);
        if (!ok || !zeros(tty, TG_SEIZE_STUB_AT, TG_SEIZE_STUB_WORDS_COUNT)) {
            fail("the N3 seize stub site is not stock, leaving it alone");
            goto out;
        }
        if (set_word(tty, TG_SEIZE_FLAG, 0u) < 0) goto out;
        for (size_t i = 0; i < TG_SEIZE_STUB_WORDS_COUNT; i++)
            if (set_word(tty, TG_SEIZE_STUB_AT + (uint32_t)i * 4u, stub[i]) < 0) goto out;
        for (size_t i = 0; i < TG_SEIZE_HOOK_OURS_COUNT; i++)
            if (set_word(tty, TG_SEIZE_HOOK_AT + (uint32_t)i * 4u, ours[i]) < 0) goto out;
        for (size_t i = 0; i < TG_SEIZE_STUB_WORDS_COUNT && ok; i++)
            ok = word_is(tty, TG_SEIZE_STUB_AT + (uint32_t)i * 4u, stub[i]);
        for (size_t i = 0; i < TG_SEIZE_HOOK_OURS_COUNT && ok; i++)
            ok = word_is(tty, TG_SEIZE_HOOK_AT + (uint32_t)i * 4u, ours[i]);
        if (!ok) { fail("the N3 seize stub did not hold"); goto out; }
        fprintf(stderr, "radio: N3 seize gate stub installed (%zu B)\n", sizeof stub);
    }
#endif
#if TG_TUNE_LAYOUT == 2
    /* the search keeps the receiver on; its other word, the hold, is the hook's */
    if (!word_is(tty, TG_TUNE_OPEN_AT, TG_TUNE_OPEN_STOCK) || !word_is(tty, TG_TUNE_HOLD_AT, TG_TUNE_HOLD_STOCK)) {
        fail("the N3's search is not stock, leaving it alone");
        goto out;
    }
    if (set_word(tty, TG_TUNE_OPEN_AT, TG_TUNE_OPEN_OURS) < 0 || !word_is(tty, TG_TUNE_OPEN_AT, TG_TUNE_OPEN_OURS)) {
        fail("the N3's search did not take its word");
        goto out;
    }
#endif
    if (TG_CAPS_CP && cp && cp_n >= 4) {
        if (idle_is(tty, 0)) {
            if (fb_send(fd, NULL, cp, cp_n) < 0 ||
                console(tty, o, sizeof o, "mc 0x%x 0x%x 0x%x", DOWNLOAD, TG_CP_HOOK_LOAD_GLOBAL, (unsigned)(cp_n + 0xfff) & ~0xfffu) < 0) {
                if (!stopped()) {
                    fprintf(stderr, "radio: CP offload transfer/copy failed, retrying AP-only\n");
                    r = START_RETRY_NO_CP;
                }
                goto out;
            }
            size_t step = (cp_n / 4) & ~(size_t)3;
            if (step < 4) step = 4;
            int cp_ok = 1;
            for (size_t i = 0; i + 4 <= cp_n && !stopped() && cp_ok; i += step) {
                uint32_t w;
                memcpy(&w, cp + i, 4);
                cp_ok = word_is(tty, TG_CP_HOOK_LOAD_GLOBAL + (uint32_t)i, w);
            }
            if (stopped()) goto out;
            if (!cp_ok) {
                fprintf(stderr, "radio: CP offload hook skipped (verify failed), continuing AP-only\n");
            } else if (set_word(tty, TG_CP_CTRL_ADDR, 0u) < 0) {
                fprintf(stderr, "radio: CP control block init failed, retrying AP-only\n");
                r = START_RETRY_NO_CP;
                goto out;
            } else if (idle_set(tty, 1) == 0 && idle_is(tty, 1)) {
                fprintf(stderr, "radio: CP offload hook loaded (%zu B)\n", cp_n);
            } else if (idle_set(tty, 0) == 0 && idle_is(tty, 0)) {
                fprintf(stderr, "radio: CP idle patch failed, rolled back to AP-only\n");
            } else {
                fprintf(stderr, "radio: CP idle patch rollback unconfirmed, retrying AP-only\n");
                r = START_RETRY_NO_CP;
                goto out;
            }
        } else {
            fprintf(stderr, "radio: CP idle signature mismatch, continuing AP-only\n");
        }
    }
    for (size_t i = 0; i < BANDS; i++) if (set_word(tty, BAND_ADDR[i], BAND_OURS[i]) < 0) goto out;
#if TG_CAL_QUICK_DC_AT
    if (set_word(tty, TG_CAL_QUICK_DC_AT, TG_CAL_QUICK_DC_OURS) < 0 || !word_is(tty, TG_CAL_QUICK_DC_AT, TG_CAL_QUICK_DC_OURS)) { fail("the quick DC correction stays on"); goto out; }
#endif
    if (set_word(tty, START_SLOT, HOOK_AT | 1) < 0 || !word_is(tty, START_SLOT, HOOK_AT | 1)) goto out;
    for (size_t i = 0; i < sizeof LK_AFTER_DATA / sizeof *LK_AFTER_DATA; i++)
        if (console(tty, o, sizeof o, "mb 0x%x 0x06", LK_AFTER_DATA[i]) < 0) goto out;
    r = fb_file(fd, "modem-sparrow-dsp", SET "dsp.img");        /* and off it goes */
out:
    if (tty >= 0) close(tty);
    close(fd);
    return r;
}

/* Without wait tgd is stopping us: of its 3 s the picture may have taken one, and the stock service must be asked to
 * start before they are over. */
int radio_stock(int wait) {
    g_stop = NULL;
    if (agent(0, wait ? AGENT_MS : 500) < 0) fail("the stock service does not stop, resetting all the same");
    /* Never beside a hooked radio: it would write the blank pairing over the current type's */
    if (reset(wait ? 2000 : 300) < 0) return -1;
    if (agent(1, wait ? AGENT_MS : 500) < 0) return fail("the stock service does not start");
    if (!wait) return 0;
    int fd = usb_wait(0x2ca3, 0x1020, 20000);
    if (fd < 0) return fail("it did not come back");
    close(fd);
    return 0;
}

int radio_hold(void) {
    const int fd = open(RESET, O_WRONLY | O_CLOEXEC);
    if (fd < 0) {
        return fail("%s: %s", RESET, strerror(errno));
    }
    const int ok = write(fd, "0", 1) == 1;
    close(fd);
    if (!ok) {
        return fail("%s: %s", RESET, strerror(errno));
    }
    char path[64];
    for (int i = 0; i < 50 && usb_find(0x2ca3, 0x1020, path); i++) {
        usleep(20000);                  /* the kernel notices a little later */
    }
    return 0;
}

int radio_load(const char *path, const volatile int *stop) {
    size_t n, cp_n = 0;
    uint8_t *hook = slurp(path, HOOK_MAX, &n);
    if (!hook) return -1;
    n = (n + 3) & ~(size_t)3;
    /* Optional companion CP hook next to radio_hook.bin */
    uint8_t *cp = NULL;
    char cp_path[320];
    const char *slash = strrchr(path, '/');
    if (slash) {
        snprintf(cp_path, sizeof cp_path, "%.*scp_hook.bin", (int)(slash + 1 - path), path);
        if (access(cp_path, R_OK) == 0) {
            cp = slurp(cp_path, CP_HOOK_MAX, &cp_n);
            if (cp && cp_n < 4) { free(cp); cp = NULL; cp_n = 0; }
            if (cp) cp_n = (cp_n + 3) & ~(size_t)3;
        }
    }
    g_stop = stop;
    if (n < HOOK_MIN) { free(hook); free(cp); return fail("%s is no hook", path); }
    if (agent(0, AGENT_MS) < 0) { free(hook); free(cp); return fail("the stock service does not stop"); }   /* radio_stock() follows */
    int r = reset(2000) < 0 ? -1 : start_with(hook, n, cp, cp_n), fd = -1;
    if (r == START_RETRY_NO_CP && !stopped())
        r = reset(2000) < 0 ? -1 : start_with(hook, n, NULL, 0);
    free(hook);
    free(cp);
    if (r == 0 && (fd = usb_wait(0x2ca3, 0x1020, 10000)) < 0 && !stopped()) r = fail("it did not start with the hook");
    if (fd >= 0) close(fd);
    if (fd < 0) return -1;
    if (radio_park(4000, stop) < 0) return stopped() ? -1 : fail("its search does not follow us");
    /* The hook answers before the rest of the firmware is up. On a firmware whose tables we don't know
     * it is never "ready"; the picture then works with the radio's own gain. */
    for (int i = 0; i < 50 && !stopped(); i++) {
        if (radio_ready()) return 0;
        usleep(100000);
    }
    return stopped() ? -1 : radio_hooked() ? 0 : fail("the hook does not answer");
}
