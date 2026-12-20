// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * Small files written by a thread of their own. Flash can keep a writer waiting for a long time, and the radio's
 * samples wait for nobody: the threads of the picture must not write to it. No locks: a thread of normal priority
 * that loses its core while it holds one would stop the picture as well.
 */
#ifndef TG_ANALOG_LATER_H
#define TG_ANALOG_LATER_H
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <semaphore.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

enum { LATER_STATUS, LATER_CLOCK, LATER_LOG, LATER_FLIGHT, LATER_READ, LATER_N };         /* each is filled by one thread only */

static struct {
    sem_t sem;
    pthread_t th;
    int running, quit;                                          /* quit: atomic */
    struct { int full, append; void (*call)(void); char path[300], text[960]; } f[LATER_N]; /* full: atomic, says whose turn it is */
} g_later;

#define LATER_APPEND_MAX (2 << 20)

static void later_write(const char *path, const char *text, int append) {
    char tmp[sizeof g_later.f[0].path + 4];
    if (!path[0]) { fputs(text, stderr); return; }
    if (append) {
        int fd = open(path, O_WRONLY | O_APPEND | O_CREAT, 0644);
        if (fd < 0) return;
        struct stat st;
        if (fstat(fd, &st) < 0) { close(fd); return; }
        if (st.st_size > LATER_APPEND_MAX) {
            snprintf(tmp, sizeof tmp, "%s.1", path);
            if (rename(path, tmp) < 0) { close(fd); return; }
            close(fd);
            fd = open(path, O_WRONLY | O_APPEND | O_CREAT, 0644);
            if (fd < 0) return;
        }
        FILE *f = fdopen(fd, "a");
        if (f) { fputs(text, f); fclose(f); }
        else close(fd);
        return;
    }
    snprintf(tmp, sizeof tmp, "%s.tmp", path);
    FILE *f = fopen(tmp, "w");
    if (!f) return;
    const int good = fputs(text, f) >= 0;
    if (fclose(f) == 0 && good) rename(tmp, path);
}

static void *later_run(void *arg) {
    (void)arg;
    for (int quit = 0; !quit;) {
        while (sem_wait(&g_later.sem) != 0) { }
        quit = __atomic_load_n(&g_later.quit, __ATOMIC_ACQUIRE);
        for (int i = 0; i < LATER_N; i++) {
            if (!__atomic_load_n(&g_later.f[i].full, __ATOMIC_ACQUIRE)) continue;
            if (g_later.f[i].call) g_later.f[i].call();
            else later_write(g_later.f[i].path, g_later.f[i].text, g_later.f[i].append);
            __atomic_store_n(&g_later.f[i].full, 0, __ATOMIC_RELEASE);
        }
    }
    return NULL;
}

/* Before the caller raises its own priority: the thread inherits it */
static int later_start(void) {
    if (sem_init(&g_later.sem, 0, 0) != 0 || pthread_create(&g_later.th, NULL, later_run, NULL) != 0) return -1;
    g_later.running = 1;
    return 0;
}

/* Never waits. 0: the one before is still being written. path "": the log. append: added to the file, which is
 * renamed to .1 once it passes LATER_APPEND_MAX */
static int later_to(int i, const char *path, const char *text, int append) {
    if (__atomic_load_n(&g_later.f[i].full, __ATOMIC_ACQUIRE)) return 0;
    g_later.f[i].append = append;
    g_later.f[i].call = NULL;
    snprintf(g_later.f[i].path, sizeof g_later.f[i].path, "%s", path);
    snprintf(g_later.f[i].text, sizeof g_later.f[i].text, "%s", text);
    __atomic_store_n(&g_later.f[i].full, 1, __ATOMIC_RELEASE);
    sem_post(&g_later.sem);
    return 1;
}

static int later(int i, const char *path, const char *text) { return later_to(i, path, text, 0); }

/* Never waits: call runs on the writing thread (a read from flash). 0: the one before has not run yet */
static int later_call(int i, void (*call)(void)) {
    if (__atomic_load_n(&g_later.f[i].full, __ATOMIC_ACQUIRE)) return 0;
    g_later.f[i].call = call;
    __atomic_store_n(&g_later.f[i].full, 1, __ATOMIC_RELEASE);
    sem_post(&g_later.sem);
    return 1;
}

/* What was handed over is written first */
static void later_stop(void) {
    if (!g_later.running) return;
    __atomic_store_n(&g_later.quit, 1, __ATOMIC_RELEASE);
    sem_post(&g_later.sem);
    pthread_join(g_later.th, NULL);
    g_later.running = 0;
}
#endif
