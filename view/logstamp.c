// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef _GNU_SOURCE
#define _GNU_SOURCE      /* pipe2 */
#endif
#include "logstamp.h"
#include <ctype.h>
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
#include "../gen/tg_analog_contract.h"

/* A child that outlives the service only loses its messages (SIGPIPE is ignored). kids: the write end children get
 * (logstamp_child); the service's own stdout and stderr are the other pipe. */
static struct { int kids; pthread_t th; volatile int run, up; } L = { .kids = -1 };
/* One input per writer: a line one of them left unfinished routes only that writer's rest, so a DJI piece a child
 * cut cannot take the service's next line into DJI's file. */
typedef struct { int fd, to; size_t n; int64_t at, last; char line[2048]; } in_t;
static in_t I[2];
/* What one read produced is written with one write(2) per file. dji: DJI's own lines; fd < 0 where stderr was no
 * file with a path: they stay with ours. */
static struct { int fd; off_t size, cap; char b[4096 + 40]; size_t n; } O[2];

static int64_t mono_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

/* A file is emptied when it grows; this thread is the only one writing it, so whole lines go in at its end. */
static void flush_out(int i) {
    if (O[i].n == 0) return;
    if (O[i].size > O[i].cap && ftruncate(O[i].fd, 0) == 0) { lseek(O[i].fd, 0, SEEK_SET); O[i].size = 0; }
    for (size_t done = 0; done < O[i].n;) {
        const ssize_t r = write(O[i].fd, O[i].b + done, O[i].n - done);
        if (r < 0 && errno != EINTR) break;
        if (r > 0) done += (size_t)r;
    }
    O[i].size += (off_t)O[i].n;
    O[i].n = 0;
}

static void flush_all(void) { flush_out(0); flush_out(1); }

/* DJI's libraries tag a line `DUSS<nn> :` after a date, a time and ids (or `I DUSS<nn> :`, logcat's) */
static int from_dji(const char *s, size_t n) {
    const char *t = memmem(s, n < 64 ? n : 64, "DUSS", 4);
    return t && t + 8 <= s + n && (t == s || t[-1] == ' ') && isxdigit((unsigned char)t[4]) && isxdigit((unsigned char)t[5]) && t[6] == ' ' && t[7] == ':';
}

/* to: the file, or -1 to tell from the text; returns the file it went to */
static int put_line(const char *s, size_t n, int64_t ms, int to) {
    int i = to;
    if (i < 0) i = O[1].fd >= 0 && from_dji(s, n);
    if (O[i].n + n + 40 > sizeof O[i].b) flush_out(i);
    O[i].n += (size_t)snprintf(O[i].b + O[i].n, 40, "[%lld.%03lld] ", (long long)(ms / 1000), (long long)(ms % 1000));
    memcpy(O[i].b + O[i].n, s, n);
    O[i].n += n;
    if (s[n - 1] != '\n') O[i].b[O[i].n++] = '\n';
    return i;
}

#define IDLE_MS 50

/* After IDLE_MS without input from this writer: one that cut its line (stdio flushes whole blocks) must not swallow
 * the next one's, and its next bytes may come from another process on the same pipe. */
static void close_line(in_t *s) {
    if (s->n) put_line(s->line, s->n, s->at, s->to);
    s->n = 0;
    s->to = -1;
}

/* -1 when every writer of this input is gone */
static int take(in_t *s) {
    char in[1024];
    const ssize_t got = read(s->fd, in, sizeof in);
    if (got < 0 && errno == EINTR) return 0;
    if (got <= 0) return -1;
    const int64_t now = mono_ms();
    s->last = now;
    for (ssize_t i = 0; i < got; i++) {
        if (!s->n) s->at = now;
        s->line[s->n++] = in[i];
        if (in[i] != '\n' && s->n < sizeof s->line) continue;
        /* the rest of a line longer than ours goes where its start went: only that has the tag */
        const int went = put_line(s->line, s->n, s->at, s->to);
        s->to = in[i] == '\n' ? -1 : went;
        s->n = 0;
    }
    return 0;
}

static void *pump(void *arg) {
    (void)arg;
    for (;;) {
        struct pollfd p[2] = { { .fd = I[0].fd, .events = POLLIN }, { .fd = I[1].fd, .events = POLLIN } };
        if (p[0].fd < 0 && p[1].fd < 0) break;
        const int r = poll(p, 2, IDLE_MS);
        if (r < 0 && errno != EINTR) break;
        for (int i = 0; i < 2 && r > 0; i++)
            if (p[i].revents && take(&I[i]) < 0) I[i].fd = -1;
        const int64_t now = mono_ms();
        for (int i = 0; i < 2; i++)
            if (now - I[i].last >= IDLE_MS) close_line(&I[i]);
        flush_all();
        if (r == 0 && !L.run) break;
    }
    close_line(&I[0]);
    close_line(&I[1]);
    flush_all();
    return NULL;
}

void logstamp_lines(void) {
    setvbuf(stdout, NULL, _IOLBF, 0);      /* the stamp is when the line was made, not when a 4 KiB block filled; DJI's libraries print through it */
}

int logstamp_start(void) {
    int p[2], q[2];
    char path[300], dji[320];
    const int out = fcntl(STDERR_FILENO, F_DUPFD_CLOEXEC, 10);
    if (out < 0) return -1;
    if (pipe2(p, O_CLOEXEC) < 0) { close(out); return -1; }
    if (pipe2(q, O_CLOEXEC) < 0) { close(p[0]); close(p[1]); close(out); return -1; }
    struct stat st;
    const int file = fstat(out, &st) == 0 && S_ISREG(st.st_mode);
    const int64_t now = mono_ms();
    I[0] = (in_t){ .fd = p[0], .to = -1, .last = now };       /* the service's own */
    I[1] = (in_t){ .fd = q[0], .to = -1, .last = now };       /* its children's */
    L.kids = q[1];
    O[0].fd = out;
    O[0].cap = TG_LIMIT_LOG_BYTES;
    O[0].size = file ? st.st_size : 0;
    O[1].fd = -1;
    O[1].cap = TG_SERVICE_LOG_DJI_BYTES;
    O[1].size = 0;
    const ssize_t k = readlink("/proc/self/fd/2", path, sizeof path - 1);
    char *slash = k > 0 ? (path[k] = 0, strrchr(path, '/')) : NULL;
    if (slash && file && (size_t)snprintf(dji, sizeof dji, "%.*s/" TG_SERVICE_LOG_DJI_FILE, (int)(slash - path), path) < sizeof dji)
        O[1].fd = open(dji, O_WRONLY | O_CREAT | O_TRUNC | O_APPEND | O_CLOEXEC, 0644);
    L.run = 1;
    if (pthread_create(&L.th, NULL, pump, NULL) != 0) {
        close(p[0]); close(p[1]); close(q[0]); close(q[1]); close(out);
        if (O[1].fd >= 0) close(O[1].fd);
        L.kids = -1;
        return -1;
    }
    L.up = 1;
    fflush(stdout);
    dup2(p[1], STDOUT_FILENO);
    dup2(p[1], STDERR_FILENO);
    close(p[1]);
    logstamp_lines();
    return 0;
}

void logstamp_child(void) {
    if (L.kids < 0) return;
    dup2(L.kids, STDOUT_FILENO);
    dup2(L.kids, STDERR_FILENO);
}

static int pending(void) {
    int a = 0, b = 0;
    if (I[0].fd >= 0 && ioctl(I[0].fd, FIONREAD, &a) < 0) a = 0;
    if (I[1].fd >= 0 && ioctl(I[1].fd, FIONREAD, &b) < 0) b = 0;
    return a + b;
}

void logstamp_stop(void) {
    if (!L.up) return;
    fflush(stdout);
    for (int i = 0; i < 40 && pending() > 0; i++) usleep(5000);
    L.run = 0;
    pthread_join(L.th, NULL);
    L.up = 0;
    if (O[1].fd >= 0) close(O[1].fd);
    O[1].fd = -1;
    if (L.kids >= 0) close(L.kids);
    L.kids = -1;
}
