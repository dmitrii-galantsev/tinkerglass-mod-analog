// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef _GNU_SOURCE
#define _GNU_SOURCE      /* pipe2 */
#endif
#include "logstamp.h"
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "tg_contract.h"

/* A child that outlives the service only loses its messages (SIGPIPE is ignored). */
static struct { int in, out; pthread_t th; volatile int run, up; } L;

static int64_t mono_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

/* The file is emptied when it grows; this thread is the only one writing it, so the offset is ours. */
static void put_line(const char *s, size_t n, int64_t ms) {
    char b[2048 + 40];
    struct stat st;
    if (fstat(L.out, &st) == 0 && S_ISREG(st.st_mode) && st.st_size > TG_LIMIT_LOG_BYTES && ftruncate(L.out, 0) == 0) lseek(L.out, 0, SEEK_SET);
    int k = snprintf(b, sizeof b, "[%lld.%03lld] ", (long long)(ms / 1000), (long long)(ms % 1000));
    memcpy(b + k, s, n);
    k += (int)n;
    if (b[k - 1] != '\n') b[k++] = '\n';
    for (int done = 0, r; done < k; done += r)
        if ((r = (int)write(L.out, b + done, (size_t)(k - done))) < 0 && errno != EINTR) return;
}

static void *pump(void *arg) {
    char in[1024], line[2048];
    size_t n = 0;
    int64_t at = 0;
    (void)arg;
    for (;;) {
        struct pollfd p = { .fd = L.in, .events = POLLIN };
        const int r = poll(&p, 1, 50);
        if (r == 0 && !L.run) break;
        if (r <= 0) { if (r < 0 && errno != EINTR) break; continue; }
        const ssize_t got = read(L.in, in, sizeof in);
        if (got < 0 && errno == EINTR) continue;
        if (got <= 0) break;
        const int64_t now = mono_ms();
        for (ssize_t i = 0; i < got; i++) {
            if (!n) at = now;
            line[n++] = in[i];
            if (in[i] == '\n' || n == sizeof line) { put_line(line, n, at); n = 0; }
        }
    }
    if (n) put_line(line, n, at);
    return NULL;
}

int logstamp_start(void) {
    int p[2];
    const int out = fcntl(STDERR_FILENO, F_DUPFD_CLOEXEC, 10);
    if (out < 0) return -1;
    if (pipe2(p, O_CLOEXEC) < 0) { close(out); return -1; }
    L.in = p[0];
    L.out = out;
    L.run = 1;
    if (pthread_create(&L.th, NULL, pump, NULL) != 0) { close(p[0]); close(p[1]); close(out); return -1; }
    L.up = 1;
    fflush(stdout);
    dup2(p[1], STDOUT_FILENO);
    dup2(p[1], STDERR_FILENO);
    close(p[1]);
    setvbuf(stdout, NULL, _IOLBF, 0);      /* the stamp is when the line was made, not when a buffer filled */
    return 0;
}

void logstamp_stop(void) {
    int left = 0;
    if (!L.up) return;
    fflush(stdout);
    for (int i = 0; i < 40 && ioctl(L.in, FIONREAD, &left) == 0 && left > 0; i++) usleep(5000);
    L.run = 0;
    pthread_join(L.th, NULL);
    L.up = 0;
}
