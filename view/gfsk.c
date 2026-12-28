// SPDX-License-Identifier: AGPL-3.0-or-later
#include "gfsk.h"
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#ifdef __ANDROID__
#include <sys/system_properties.h>
#endif
#include <time.h>
#include <unistd.h>
#include "../gen/tg_analog_contract.h"

#if !TG_CAPS_GFSK
/* Goggles N3 (contract caps.gfsk = 0): the agent's pins are not verified; leave the 2.4 GHz link alone */
int gfsk_quiet(void) { return -1; }
void gfsk_back(void) {}
int gfsk_agent_runs(void) { return 0; }
#else

#define AGENT     "dji.gfsk_agent_service"      /* 1 / 0: init starts / stops it */
#define AGENT_SVC "init.svc.dji_gfsk_agent"
#define AGENT_MS  500                           /* init kills it outright */

/* The module's own link, as its agent uses it (measured): the nRF52810 is the SPI master and clocks a transfer of
 * XFER bytes every ~5 ms. A frame: 0x69, its length | 0x40 (to the module) or | 0x80 (from it), 0x56 or 0x65, the
 * sum of the bytes after this header, then the type. Power is 03 00 00 <level>; the module answers with a type 3. */
#define XFER      1031
#define HEAD      4
#define T_POWER   3
#define L_OFF     5         /* what DJI sets when the goggles are switched off: radio off, the module's clock runs */
#define FIND_MS   1000      /* it reports at least every 300 ms */
#define ACK_MS    300       /* it answers within ~25 ms */
#define DRAIN     10        /* transfers in a row without a power answer before ours: ~50 ms, twice its answer time */
#define FRAMES    8         /* frames start() looks at in one transfer */

#ifndef gfsk_spi_open
#define gfsk_spi_open() open(TG_GFSK_SPI, O_RDWR | O_CLOEXEC)
#endif

static int pin(const char *path, const char *v) {
    const int fd = open(path, O_WRONLY | O_CLOEXEC);
    const int ok = fd >= 0 && write(fd, v, 1) == 1;
    if (!ok) fprintf(stderr, "gfsk: %s: %s\n", path, strerror(errno));
    if (fd >= 0) close(fd);
    return ok ? 0 : -1;
}

int gfsk_agent_runs(void) {
    char v[PROP_VALUE_MAX];
    return __system_property_get(AGENT_SVC, v) > 0 && !strcmp(v, "running");
}

static int agent_gone(void) {
    char v[PROP_VALUE_MAX];
    for (int t = 0;; t += 20) {
        if (__system_property_get(AGENT_SVC, v) > 0 && !strcmp(v, "stopped")) return 1;
        if (t >= AGENT_MS) return 0;
        usleep(20000);
    }
}

static int pin_is(const char *path, char v) {
    char c = 0;
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    const int ok = fd >= 0 && read(fd, &c, 1) == 1 && c == v;
    if (fd >= 0) close(fd);
    return ok;
}

static long ms_now(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000L + t.tv_nsec / 1000000;
}

static unsigned char byte(const unsigned char *b, int i) { return b[i % XFER]; }

/* A whole frame from the module at or after from: where it starts, or -1. Once the agent is gone, our buffer no
 * longer starts where the module's transfer does (32 and 567 bytes off, seen), but the offset holds. */
static int frame(const unsigned char *b, int from, int *type) {
    for (int o = from; o < XFER; o++) {
        if (byte(b, o) != 0x69 || !(byte(b, o + 1) & 0x80) || byte(b, o + 2) != 0x65) continue;
        const int n = byte(b, o + 1) & 0x7f;
        unsigned sum = 0;
        for (int k = HEAD; k < n; k++) sum += byte(b, o + k);
        if (n <= HEAD || (sum & 0xff) != byte(b, o + 3)) continue;
        *type = byte(b, o + HEAD);
        return o;
    }
    return -1;
}

/* Where the module's transfer starts in ours: its first frame, the one no other frame ends at. A second frame can lie
 * at a lower index than the first when the first wraps over the end of our buffer. */
static int start(const unsigned char *b) {
    int at[FRAMES], end[FRAMES], n = 0, type;
    for (int o = frame(b, 0, &type); o >= 0 && n < FRAMES; o = frame(b, o + 1, &type)) {
        at[n] = o;
        end[n++] = (o + (byte(b, o + 1) & 0x7f)) % XFER;
    }
    for (int i = 0; i < n; i++) {
        int follows = 0;
        for (int j = 0; j < n && !follows; j++) follows = j != i && end[j] == at[i];
        if (!follows) return at[i];
    }
    return -1;
}

/* One transfer, 0 when it came. A read a signal cuts short is read again. */
static int xfer(int fd, unsigned char *b) {
    for (int i = 0; i < 4; i++) {
        const ssize_t n = read(fd, b, XFER);
        if (n == XFER) return 0;
        if (n >= 0 || errno != EINTR) break;
    }
    return -1;
}

static int power(int fd, int at, int level) {
    unsigned char b[XFER] = {0};
    const unsigned char f[] = {0x69, 0x40 | (HEAD + 4), 0x56, (unsigned char)(T_POWER + level), T_POWER, 0, 0,
                               (unsigned char)level};
    for (int k = 0; k < (int)sizeof f; k++) b[(at + k) % XFER] = f[k];
    return write(fd, b, XFER) == XFER ? 0 : -1;
}

static int answered(const unsigned char *b) {
    int type;
    for (int o = frame(b, 0, &type); o >= 0; o = frame(b, o + 1, &type))
        if (type == T_POWER) return 1;
    return 0;
}

#define SILENT    (-2)

/* The agent must be gone: it reads the same device. 0 once the module sleeps; SILENT when it gives no transfer for
 * all of FIND_MS (held in reset, or asleep for more than ~30 s, measured); -1 otherwise. A failed read is not silence:
 * only the whole window is. Answers the module gave the dying agent may still wait in the driver, and one of them
 * would pass for ours: they are read first, until DRAIN transfers in a row carry none, and only then is ours sent. */
static int asleep(void) {
    const int fd = gfsk_spi_open();
    if (fd < 0) {
        fprintf(stderr, "gfsk: %s: %s\n", TG_GFSK_SPI, strerror(errno));
        return -1;
    }
    unsigned char b[XFER];
    int at = -1, heard = 0, clean = 0, ok = 0;
    for (const long end = ms_now() + FIND_MS; clean < DRAIN && ms_now() < end;) {
        if (xfer(fd, b) < 0) {
            usleep(5000);
            continue;
        }
        heard = 1;
        if (at < 0) at = start(b);
        clean = at >= 0 && !answered(b) ? clean + 1 : 0;
    }
    if (clean == DRAIN && power(fd, at, L_OFF) == 0) {
        for (const long end = ms_now() + ACK_MS; !ok && ms_now() < end;) {
            if (xfer(fd, b) == 0) ok = answered(b);
            else usleep(5000);
        }
    }
    close(fd);
    if (ok) return 0;
    return heard ? -1 : SILENT;
}

static const char *not_asleep(int r) {
    if (r == 0) return "sleeps, but its pins cannot be set";
    if (r == SILENT) return "is not heard";
    return "does not confirm the sleep";
}

/* The agent first: stopped, it leaves the module as it is, and alive it resets one that does not answer. Then the
 * module sleeps as DJI has it sleep with the goggles off; amplifier and sync as the agent leaves them then. Held in
 * reset instead, it is silent too, but its clock stands still, and that is the clock the goggles start from. */
int gfsk_quiet(void) {
    if (__system_property_set(AGENT, "0") == 0 && agent_gone()) {
        const int r = asleep();
        if (r == 0 && pin(TG_GFSK_AMPLIFIER, "1") == 0 && pin(TG_GFSK_SYNC, "0") == 0) return 0;
        /* Asleep already, by another mod or a service that was killed: then it does not confirm again, or gives no transfers.
         * Only a confirmed sleep leaves these pins, the agent has the last two the other way round (measured). No reset:
         * the module's clock would be lost, and the goggles started 4 days behind (measured). */
        if (pin_is(TG_GFSK_RESET, '1') && pin_is(TG_GFSK_AMPLIFIER, '1') && pin_is(TG_GFSK_SYNC, '0')) return 0;
        fprintf(stderr, "gfsk: the module %s; held in reset\n", not_asleep(r));
        if (pin(TG_GFSK_RESET, "0") == 0 && pin(TG_GFSK_AMPLIFIER, "1") == 0 && pin(TG_GFSK_SYNC, "0") == 0) return 0;
    }
    gfsk_back();
    return -1;
}

/* A sleeping module wakes with its agent, in ~2 s, as at each start after the goggles were off (measured). */
void gfsk_back(void) {
    if (__system_property_set(AGENT, "1") != 0) fprintf(stderr, "gfsk: its agent cannot be started\n");
}

#endif /* TG_CAPS_GFSK */
