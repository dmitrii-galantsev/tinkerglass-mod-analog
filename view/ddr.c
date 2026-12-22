// SPDX-License-Identifier: AGPL-3.0-or-later
#include "ddr.h"
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "../files_lock.h"

static struct {
    char governor[200], set[200], cur[200], saved[300], boot[200];
    long long low;
    int down;
    int back_failed;            /* the last write back failed and was said: the next tries are quiet */
    char back[32];              /* the old value as written back, prepared for the crash handler */
    size_t back_n;
} D;

static void note(const char *f, ...) __attribute__((format(printf, 1, 2)));
static void note(const char *f, ...)
{
    char b[256];
    va_list a;
    va_start(a, f);
    int k = snprintf(b, sizeof b, "power: ddr: ");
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

/* governor must be userspace; set is what we write; cur is what runs, and the value to put back where set holds none
 * (userspace/set_freq reads "undefined" after a boot) */
void ddr_init(const char *devfreq, const char *saved, const char *boot, long long low)
{
    snprintf(D.governor, sizeof D.governor, "%s/governor", devfreq);
    snprintf(D.set, sizeof D.set, "%s/userspace/set_freq", devfreq);
    snprintf(D.cur, sizeof D.cur, "%s/cur_freq", devfreq);
    snprintf(D.saved, sizeof D.saved, "%s", saved);
    snprintf(D.boot, sizeof D.boot, "%s", boot);
    D.low = low;
    D.down = 0;
}

int ddr_down(void)
{
    char b[64];
    char boot[64];
    char text[96];
    if (D.down) {
        return 0;
    }
    if (D.low <= 0) {
        note("no parked value known on these goggles");
        return 1;
    }
    clk_get(D.governor, b, sizeof b);
    if (strncmp(b, "userspace", 9) != 0) {
        note("governor %.*s, not userspace: left alone", line_len(b), b);
        return 1;
    }
    clk_get(D.set, b, sizeof b);
    long long old = strtoll(b, NULL, 10);
    if (old <= 0) {
        clk_get(D.cur, b, sizeof b);
        old = strtoll(b, NULL, 10);
    }
    if (old <= 0) {
        note("its value is not known: left alone");
        return 1;
    }
    if (old <= D.low) {
        note("at %lld already, not above %lld", old, D.low);
        return 1;
    }
    if (clk_get(D.boot, boot, sizeof boot) <= 0) {
        note("no boot id: left alone");
        return 1;
    }
    const int n = snprintf(text, sizeof text, "%.*s\n%lld\n", line_len(boot), boot, old);
    if (files_replace(D.saved, text, (size_t)n) != 0) {
        note("%s: %s, left alone", D.saved, strerror(errno));
        return -1;
    }
    D.back_n = (size_t)snprintf(D.back, sizeof D.back, "%lld\n", old);
    char want[32];
    const int w = snprintf(want, sizeof want, "%lld\n", D.low);
    D.down = 1;                         /* first: the crash handler puts the old value back from here on */
    if (clk_put(D.set, want, (size_t)w) != 0) {
        note("writing %lld: %s", D.low, strerror(errno));
        D.down = 0;
        unlink(D.saved);
        return -1;
    }
    clk_get(D.cur, b, sizeof b);
    note("from %lld to %lld, now %.*s", old, D.low, line_len(b), b);
    return 0;
}

int ddr_back(void)
{
    char b[64];
    if (!D.down) {
        return 0;
    }
    if (clk_put(D.set, D.back, D.back_n) != 0) {
        if (!D.back_failed) {
            note("writing %.*s back: %s", line_len(D.back), D.back, strerror(errno));
        }
        D.back_failed = 1;
        return -1;
    }
    D.back_failed = 0;
    D.down = 0;
    unlink(D.saved);
    clk_get(D.cur, b, sizeof b);
    note("back to %.*s, now %.*s", line_len(D.back), D.back, line_len(b), b);
    return 0;
}

void ddr_back_crash(void)
{
    if (!D.down) {
        return;
    }
    const int fd = open(D.set, O_WRONLY | O_TRUNC | O_CLOEXEC);
    if (fd < 0) {
        return;
    }
    (void)!write(fd, D.back, D.back_n);
    close(fd);
}

void ddr_recover(void)
{
    char text[128];
    char boot[64];
    if (clk_get(D.saved, text, sizeof text) <= 0) {
        return;
    }
    const int idn = line_len(text);
    const char *value = text[idn] ? text + idn + 1 : "";
    const long long old = strtoll(value, NULL, 10);
    clk_get(D.boot, boot, sizeof boot);
    const int same = idn == line_len(boot) && !strncmp(text, boot, (size_t)idn);
    if (!same || old <= 0) {
        unlink(D.saved);
        return;
    }
    char back[32];
    const int n = snprintf(back, sizeof back, "%lld\n", old);
    if (clk_put(D.set, back, (size_t)n) != 0) {
        note("a killed service left it low; writing %lld back: %s", old, strerror(errno));
        return;
    }
    unlink(D.saved);
    note("a killed service left it low: back to %lld", old);
}
