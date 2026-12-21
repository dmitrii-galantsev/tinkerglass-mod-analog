// SPDX-License-Identifier: AGPL-3.0-or-later
#include "power.h"
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "../files_lock.h"

static const char *const NAMES[POWER_CLKS] = { "ddr" };

static struct {
    char governor[200], set[200], cur[200], saved[300], boot[200];
    long long low;
    int down;
    int back_failed;            /* the last write back failed and was said: the next tries are quiet */
    char back[32];              /* the old value as written back, prepared for the crash handler */
    size_t back_n;
} P[POWER_CLKS];

static void note(int clk, const char *f, ...) __attribute__((format(printf, 2, 3)));
static void note(int clk, const char *f, ...)
{
    char b[256];
    va_list a;
    va_start(a, f);
    int k = snprintf(b, sizeof b, "power: %s: ", NAMES[clk]);
    k += vsnprintf(b + k, sizeof b - (size_t)k, f, a);
    va_end(a);
    if (k >= (int)sizeof b - 1) {
        k = (int)sizeof b - 2;
    }
    b[k++] = '\n';
    (void)!write(STDERR_FILENO, b, (size_t)k);
}

static ssize_t clk_get(const char *path, char *b, size_t n)
{
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        b[0] = 0;
        return -1;
    }
    const ssize_t k = read(fd, b, n - 1);
    close(fd);
    b[k > 0 ? k : 0] = 0;
    return k;
}

static int clk_put(const char *path, const char *text, size_t n)
{
    const int fd = open(path, O_WRONLY | O_TRUNC | O_CLOEXEC);
    if (fd < 0) {
        return -1;
    }
    const int ok = write(fd, text, n) == (ssize_t)n;
    return close(fd) == 0 && ok ? 0 : -1;
}

static int line_len(const char *s) { return (int)strcspn(s, "\n"); }

void power_clock_init(int clk, const char *governor, const char *set, const char *cur, const char *saved, const char *boot,
                      long long low)
{
    snprintf(P[clk].governor, sizeof P[clk].governor, "%s", governor);
    snprintf(P[clk].set, sizeof P[clk].set, "%s", set);
    snprintf(P[clk].cur, sizeof P[clk].cur, "%s", cur);
    snprintf(P[clk].saved, sizeof P[clk].saved, "%s", saved);
    snprintf(P[clk].boot, sizeof P[clk].boot, "%s", boot);
    P[clk].low = low;
    P[clk].down = 0;
}

int power_is_down(int clk) { return P[clk].down; }

int power_down(int clk)
{
    char b[64];
    char boot[64];
    char text[96];
    if (P[clk].down) {
        return 0;
    }
    if (P[clk].low <= 0) {
        note(clk, "no parked value known on these goggles");
        return 1;
    }
    clk_get(P[clk].governor, b, sizeof b);
    if (strncmp(b, "userspace", 9) != 0) {
        note(clk, "governor %.*s, not userspace: left alone", line_len(b), b);
        return 1;
    }
    clk_get(P[clk].set, b, sizeof b);
    long long old = strtoll(b, NULL, 10);
    if (old <= 0) {
        clk_get(P[clk].cur, b, sizeof b);
        old = strtoll(b, NULL, 10);
    }
    if (old <= 0) {
        note(clk, "its value is not known: left alone");
        return 1;
    }
    if (old <= P[clk].low) {
        note(clk, "at %lld already, not above %lld", old, P[clk].low);
        return 1;
    }
    if (clk_get(P[clk].boot, boot, sizeof boot) <= 0) {
        note(clk, "no boot id: left alone");
        return 1;
    }
    const int n = snprintf(text, sizeof text, "%.*s\n%lld\n", line_len(boot), boot, old);
    if (files_replace(P[clk].saved, text, (size_t)n) != 0) {
        note(clk, "%s: %s, left alone", P[clk].saved, strerror(errno));
        return -1;
    }
    P[clk].back_n = (size_t)snprintf(P[clk].back, sizeof P[clk].back, "%lld\n", old);
    char want[32];
    const int w = snprintf(want, sizeof want, "%lld\n", P[clk].low);
    if (clk_put(P[clk].set, want, (size_t)w) != 0) {
        note(clk, "writing %lld: %s", P[clk].low, strerror(errno));
        unlink(P[clk].saved);
        return -1;
    }
    P[clk].down = 1;
    clk_get(P[clk].cur, b, sizeof b);
    note(clk, "from %lld to %lld, now %.*s", old, P[clk].low, line_len(b), b);
    return 0;
}

int power_back(int clk)
{
    char b[64];
    if (!P[clk].down) {
        return 0;
    }
    if (clk_put(P[clk].set, P[clk].back, P[clk].back_n) != 0) {
        if (!P[clk].back_failed) {
            note(clk, "writing %.*s back: %s", line_len(P[clk].back), P[clk].back, strerror(errno));
        }
        P[clk].back_failed = 1;
        return -1;
    }
    P[clk].back_failed = 0;
    P[clk].down = 0;
    unlink(P[clk].saved);
    clk_get(P[clk].cur, b, sizeof b);
    note(clk, "back to %.*s, now %.*s", line_len(P[clk].back), P[clk].back, line_len(b), b);
    return 0;
}

void power_back_crash(void)
{
    for (int clk = 0; clk < POWER_CLKS; clk++) {
        if (!P[clk].down) {
            continue;
        }
        const int fd = open(P[clk].set, O_WRONLY | O_TRUNC | O_CLOEXEC);
        if (fd < 0) {
            continue;
        }
        (void)!write(fd, P[clk].back, P[clk].back_n);
        close(fd);
    }
}

void power_recover(int clk)
{
    char text[128];
    char boot[64];
    if (clk_get(P[clk].saved, text, sizeof text) <= 0) {
        return;
    }
    const int idn = line_len(text);
    const char *value = text[idn] ? text + idn + 1 : "";
    const long long old = strtoll(value, NULL, 10);
    clk_get(P[clk].boot, boot, sizeof boot);
    const int same = idn == line_len(boot) && !strncmp(text, boot, (size_t)idn);
    if (!same || old <= 0) {
        unlink(P[clk].saved);
        return;
    }
    char back[32];
    const int n = snprintf(back, sizeof back, "%lld\n", old);
    if (clk_put(P[clk].set, back, (size_t)n) != 0) {
        note(clk, "a killed service left it low; writing %lld back: %s", old, strerror(errno));
        return;
    }
    unlink(P[clk].saved);
    note(clk, "a killed service left it low: back to %lld", old);
}
