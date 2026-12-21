// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef _GNU_SOURCE
#define _GNU_SOURCE      /* pipe2 */
#endif
#include "logstamp.h"
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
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

/* A child that outlives the service only loses its messages (SIGPIPE is ignored). kids: the write ends children get
 * for stdout and stderr (logstamp_child); the service's own stdout and stderr are two more pipes. */
static struct { int kids[2]; pthread_t th; volatile int run, up; } L = { .kids = { -1, -1 } };
/* One input per stream: a line one of them left unfinished routes only that stream's rest, so a DJI piece cut short
 * on a stdout cannot take the next stderr line, the service's or a child's, into DJI's file. */
typedef struct { int fd, to; size_t n; int64_t at, last; char line[2048]; } in_t;
enum { IN_OUT, IN_ERR, IN_KID_OUT, IN_KID_ERR, IN_N };
static in_t I[IN_N];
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
    char in[PIPE_BUF];   /* an isolated atomic write must fit before the next idle check */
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

/* until the first unfinished line goes idle: input on another stream must not put that off */
static int wait_ms(void) {
    const int64_t now = mono_ms();
    int64_t w = IDLE_MS;
    for (int i = 0; i < IN_N; i++)
        if (I[i].n && I[i].last + IDLE_MS - now < w) w = I[i].last + IDLE_MS - now;
    if (w < 0) w = 0;
    return (int)w;
}

static void *pump(void *arg) {
    (void)arg;
    for (;;) {
        struct pollfd p[IN_N];
        int live = 0;
        for (int i = 0; i < IN_N; i++) {
            p[i] = (struct pollfd){ .fd = I[i].fd, .events = POLLIN };
            live += I[i].fd >= 0;
        }
        if (!live) break;
        const int r = poll(p, IN_N, wait_ms());
        if (r < 0 && errno != EINTR) break;
        /* before reading: what came after a line went idle starts a new one */
        const int64_t now = mono_ms();
        for (int i = 0; i < IN_N; i++)
            if (now - I[i].last >= IDLE_MS) close_line(&I[i]);
        for (int i = 0; i < IN_N && r > 0; i++)
            if (p[i].revents && take(&I[i]) < 0) I[i].fd = -1;
        flush_all();
        if (r == 0 && !L.run) break;
    }
    for (int i = 0; i < IN_N; i++) close_line(&I[i]);
    flush_all();
    return NULL;
}

void logstamp_lines(void) {
    setvbuf(stdout, NULL, _IOLBF, 0);      /* the stamp is when the line was made, not when a 4 KiB block filled; DJI's libraries print through it */
}

static void close_pipes(int (*p)[2], int n) {
    for (int i = 0; i < n; i++) { close(p[i][0]); close(p[i][1]); }
}

int logstamp_start(void) {
    int p[IN_N][2];
    char path[300], dji[320];
    const int out = fcntl(STDERR_FILENO, F_DUPFD_CLOEXEC, 10);
    if (out < 0) return -1;
    for (int i = 0; i < IN_N; i++) {
        if (pipe2(p[i], O_CLOEXEC) == 0) continue;
        close_pipes(p, i);
        close(out);
        return -1;
    }
    struct stat st;
    const int file = fstat(out, &st) == 0 && S_ISREG(st.st_mode);
    const int64_t now = mono_ms();
    for (int i = 0; i < IN_N; i++) I[i] = (in_t){ .fd = p[i][0], .to = -1, .last = now };
    L.kids[0] = p[IN_KID_OUT][1];
    L.kids[1] = p[IN_KID_ERR][1];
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
        close_pipes(p, IN_N);
        close(out);
        if (O[1].fd >= 0) close(O[1].fd);
        L.kids[0] = L.kids[1] = -1;
        return -1;
    }
    L.up = 1;
    fflush(stdout);
    dup2(p[IN_OUT][1], STDOUT_FILENO);
    dup2(p[IN_ERR][1], STDERR_FILENO);
    close(p[IN_OUT][1]);
    close(p[IN_ERR][1]);
    logstamp_lines();
    return 0;
}

void logstamp_child(void) {
    if (L.kids[0] < 0) return;
    dup2(L.kids[0], STDOUT_FILENO);
    dup2(L.kids[1], STDERR_FILENO);
}

static int pending(void) {
    int sum = 0;
    for (int i = 0; i < IN_N; i++) {
        int k = 0;
        if (I[i].fd >= 0 && ioctl(I[i].fd, FIONREAD, &k) == 0) sum += k;
    }
    return sum;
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
    for (int i = 0; i < 2; i++) {
        if (L.kids[i] >= 0) close(L.kids[i]);
        L.kids[i] = -1;
    }
}
