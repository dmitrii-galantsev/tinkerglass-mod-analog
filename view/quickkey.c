// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * quickkey — the joystick pushed up over the analog picture opens the quick bar (quickbar.c), as it opens
 * the camera settings bar over an O4 picture.
 *
 * The key is the lease's (screen.c claims it in run/display/gui_hide), so core.display keeps it from the UI,
 * but only while the UI shows nothing that takes the buttons: in DJI's menus and panels it stays theirs. This
 * thread reads the same device and asks the menu to start the bar, under the same conditions: the lease is
 * ours, the UI is not busy and no popup is open (the bar itself has one while it is up).
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "quickkey.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <time.h>
#include <unistd.h>

#include "tg_contract.h"
#include "tg_request.h"

#define QUICK_ENTRY "analog.1"          /* mod.json's second menu entry (hidden): the quick bar */
#define AGAIN_MS 800                    /* one press, one bar: the menu takes ~100 ms to start it */

static pthread_t g_thread;
static volatile int g_run, g_started;

static long long mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void run_path(char *out, size_t n, const char *name)
{
    const char *root = getenv("TG_RUN_ROOT");
    snprintf(out, n, "%s/%s", root && *root ? root : TG_PATH_RUN, name);
}

/* Somebody else has the buttons: a stock menu or panel, or a popup (the bar itself included) */
static int buttons_taken(void)
{
    char p[256];
    run_path(p, sizeof p, TG_FILE_UI_BUSY);
    if (access(p, F_OK) == 0) return 1;
    run_path(p, sizeof p, TG_FILE_POPUP_LOCK);
    int fd = open(p, O_RDWR | O_CLOEXEC);
    if (fd < 0) return 0;
    int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    close(fd);
    return held;
}

static void open_bar(void)
{
    char prefix[256], path[TG_REQUEST_PATH];
    run_path(prefix, sizeof prefix, TG_FILE_LAUNCH);
    static const char line[] = QUICK_ENTRY "\n";
    if (tg_request_put(prefix, "analog_view", line, sizeof line - 1, path, sizeof path) == 0)
        fprintf(stderr, "quickkey: the quick bar\n");
    else
        fprintf(stderr, "quickkey: no launch request (%s)\n", strerror(errno));
}

static void *watch(void *arg)
{
    (void)arg;
    char dev[64];
    snprintf(dev, sizeof dev, "/dev/input/%s", TG_KEY_UP_DEV);
    int fd = open(dev, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) { fprintf(stderr, "quickkey: %s: %s\n", dev, strerror(errno)); return NULL; }
    long long last = 0;
    while (g_run) {
        struct pollfd p = { fd, POLLIN, 0 };
        if (poll(&p, 1, 200) <= 0) continue;
        struct input_event ev[16];
        ssize_t n = read(fd, ev, sizeof ev);
        for (ssize_t i = 0; i < n / (ssize_t)sizeof ev[0]; i++) {
            if (ev[i].type != EV_KEY || ev[i].code != TG_KEY_UP_CODE || ev[i].value != 1) continue;
            long long now = mono_ms();
            if (now - last < AGAIN_MS || buttons_taken()) continue;
            last = now;
            open_bar();
        }
    }
    close(fd);
    return NULL;
}

void quickkey_start(void)
{
    if (g_started) return;
    g_run = 1;
    g_started = pthread_create(&g_thread, NULL, watch, NULL) == 0;
}

void quickkey_stop(void)
{
    if (!g_started) return;
    g_run = 0;
    pthread_join(g_thread, NULL);
    g_started = 0;
}
