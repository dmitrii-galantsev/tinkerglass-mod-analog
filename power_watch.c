// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "power_watch.h"

#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <linux/input.h>
#include <poll.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include "files_lock.h"
#include "gen/tg_analog_contract.h"
#include "idle.h"
#include "record.h"
#include "stock_ui.h"
#include "tg_contract.h"
#include "tg_hub.h"
#include "tg_sym.h"

#ifndef POWER_WATCH_NOW                 /* the host test runs on a clock of its own, without threads */
#define POWER_WATCH_NOW() mono_ms()
#define POWER_WATCH_THREADS 1
#define POWER_WATCH_NOHOLD TG_POWER_NOHOLD_FILE
#endif
#ifndef POWER_WATCH_CLIENT
#define POWER_WATCH_CLIENT TG_POWER_SYSMODE_CLIENT
#endif
#ifndef POWER_WATCH_RUN                 /* and its own run directory */
#define POWER_WATCH_RUN TG_PATH_RUN
#endif
#ifndef POWER_WATCH_SYM                 /* the host test hands in its own proximity getters */
#define POWER_WATCH_SYM(name) tg_sym(name)
#endif
#define HUB_RETRY_MS 5000
#define SYM_RETRY_TICKS 16              /* 4 s: libapp_util.so may come after us */
#define SYM_TRIES 8                     /* then the getters are not in this UI */
#define KEY_POLL_MS 500

static const tg_host *H;
static char g_want[300];
static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;
static idle_t g_idle;                   /* under g_mu: the IMU thread and the worker */
static int g_detecting;                 /* atomic: the detector runs (a setting on while analog is on), and its threads */
static int g_park_min;                  /* atomic: power_save in minutes, 0 for Off */
static int g_keys_on, g_imu_on;         /* the threads run */
static int g_keys_dead;                 /* atomic: a key device cannot be read: nobody can say there is no use */
static unsigned g_keys;                 /* atomic: presses seen */
static int64_t g_key_ms;                /* atomic: the last one's time */
static struct {
    int (*enabled)(void), (*away)(void);
} X;

static int64_t mono_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return ((int64_t)t.tv_sec * 1000) + (t.tv_nsec / 1000000);
}

/* ---- keys: our own fds, read past core.display's key filter (it interposes read() in dji_glasses) ---- */
static int open_key(const char *name)
{
    char dev[64];
    snprintf(dev, sizeof dev, "%s/%s", TG_PATH_INPUT_DIR, name);
    const int fd = open(dev, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        TG_LOG(H, TG_WARN, "power: %s: %s", dev, strerror(errno));
    }
    return fd;
}

static void read_keys(int fd)
{
    struct input_event ev[16];
    const long n = syscall(SYS_read, fd, ev, sizeof ev);
    for (long i = 0; i < n / (long)sizeof ev[0]; i++) {
        if (ev[i].type != EV_KEY || ev[i].value != 1) {
            continue;
        }
        __atomic_store_n(&g_key_ms, mono_ms(), __ATOMIC_RELAXED);
        __atomic_add_fetch(&g_keys, 1, __ATOMIC_RELEASE);
    }
}

/* Until the detector stops. A key device that cannot be read holds the detector at in use until then. */
static void *keys(void *arg)
{
    (void)arg;
    struct pollfd p[2] = { { open_key(TG_KEY_BACK_DEV), POLLIN, 0 }, { open_key(TG_KEY_UP_DEV), POLLIN, 0 } };
    int dead = p[0].fd < 0 || p[1].fd < 0;
    while (!dead && __atomic_load_n(&g_detecting, __ATOMIC_RELAXED)) {
        if (poll(p, 2, KEY_POLL_MS) <= 0) {
            continue;
        }
        for (int d = 0; d < 2; d++) {
            dead |= (p[d].revents & (POLLERR | POLLHUP | POLLNVAL)) != 0;
            if (p[d].revents & POLLIN) {
                read_keys(p[d].fd);
            }
        }
    }
    if (dead) {
        TG_LOG(H, TG_WARN, "power: a key cannot be read: the goggles count as in use");
        __atomic_store_n(&g_keys_dead, 1, __ATOMIC_RELAXED);
    }
    while (dead && __atomic_load_n(&g_detecting, __ATOMIC_RELAXED)) {
        usleep(KEY_POLL_MS * 1000);
    }
    for (int d = 0; d < 2; d++) {
        if (p[d].fd >= 0) {
            close(p[d].fd);
        }
    }
    __atomic_store_n(&g_keys_dead, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&g_keys_on, 0, __ATOMIC_RELEASE);
    return NULL;
}

/* ---- head attitude from core.hub, only while the detector runs: the first subscriber starts the MCU's stream ---- */
static void *imu(void *arg)
{
    (void)arg;
    int64_t tried = 0;
    int said = 0;
    while (__atomic_load_n(&g_detecting, __ATOMIC_RELAXED)) {
        if (mono_ms() - tried < HUB_RETRY_MS) {
            usleep(200 * 1000);
            continue;
        }
        tried = mono_ms();
        int st = 0;
        const int fd = tg_hub_open("analog", NULL, &st);
        if (fd >= 0) {
            st = tg_hub_subscribe(fd, TG_HUB_TOPIC_IMU);
        }
        if (fd < 0 || st != TG_HUB_OK) {
            if (!said) {
                TG_LOG(H, TG_WARN, "power: no head attitude: %s", tg_hub_strerror(st));
            }
            said = 1;
            tg_hub_close(fd);
            continue;
        }
        TG_LOG(H, TG_INFO, "power: head attitude from the hub");
        said = 0;
        tg_hub_msg m;
        int r = 0;
        while (__atomic_load_n(&g_detecting, __ATOMIC_RELAXED) && (r = tg_hub_recv(fd, &m, 200)) >= 0) {
            if (r == 0 || m.hdr.type != TG_HUB_SAMPLE || m.hdr.topic != TG_HUB_TOPIC_IMU) {
                continue;
            }
            const idle_sample s = { .t_ms = (int64_t)(m.u.imu.t_us / 1000),
                                    .q = { .w = m.u.imu.w, .x = m.u.imu.x, .y = m.u.imu.y, .z = m.u.imu.z } };
            pthread_mutex_lock(&g_mu);
            idle_imu(&g_idle, &s);
            pthread_mutex_unlock(&g_mu);
        }
        tg_hub_close(fd);
        if (r < 0) {
            TG_LOG(H, TG_WARN, "power: the hub went away");
        }
    }
    __atomic_store_n(&g_imu_on, 0, __ATOMIC_RELEASE);
    return NULL;
}

static void start(void *(*fn)(void *), int *on)     // NOLINT(readability-non-const-parameter): written by __atomic_store_n
{
    if (__atomic_load_n(on, __ATOMIC_ACQUIRE)) {
        return;
    }
    pthread_t th;
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
    __atomic_store_n(on, 1, __ATOMIC_RELEASE);
    if (pthread_create(&th, &a, fn, NULL) != 0) {
        __atomic_store_n(on, 0, __ATOMIC_RELEASE);
    }
    pthread_attr_destroy(&a);
}

/* ---- the slower inputs ---- */
/* DJI's proximity, read only (ProximityManager in libapp_util.so); its getter says "near" when the sensor is off */
static int proximity(void)
{
    static int ticks;
    static int tries;
    if (!X.away && tries < SYM_TRIES && ticks-- <= 0) {
        ticks = SYM_RETRY_TICKS;
        tries++;
        *(void **)&X.enabled = POWER_WATCH_SYM("gls_sysmode_get_proximity_enabled");
        *(void **)&X.away = X.enabled ? POWER_WATCH_SYM("gls_sysmode_get_proximity") : NULL;
    }
    if (!X.away || !(X.enabled() & 0xff)) {
        return IDLE_PROX_UNKNOWN;
    }
    if (X.away() & 0xff) {
        return IDLE_PROX_AWAY;
    }
    return IDLE_PROX_NEAR;
}

static int held_lock(const char *name)
{
    char p[256];
    snprintf(p, sizeof p, "%s/%s", POWER_WATCH_RUN, name);
    const int fd = open(p, O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        return 0;
    }
    const int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    close(fd);
    return held;
}

/* DJI busy for a reason of its own, unless the bench's nohold file is there (goggles on a PC's USB, watched over ADB) */
static int dji_busy(void)
{
    static int said;
    const int nohold = access(POWER_WATCH_NOHOLD, F_OK) == 0;
    if (nohold != said) {
        TG_LOG(H, TG_INFO, "power: %s: DJI's own busy reasons %s", POWER_WATCH_NOHOLD, nohold ? "ignored" : "count again");
    }
    said = nohold;
    return !nohold && stock_ui_dji_busy();
}

/* A menu, a panel or a popup has the buttons (view/quickkey.c buttons_taken), DJI is busy for a reason of its own, or a
 * key cannot be read */
static int hold(void)
{
    char p[256];
    if (dji_busy() || __atomic_load_n(&g_keys_dead, __ATOMIC_RELAXED)) {
        return 1;
    }
    snprintf(p, sizeof p, "%s/%s", POWER_WATCH_RUN, TG_FILE_UI_BUSY);
    if (access(p, F_OK) == 0) {
        return 1;
    }
    return held_lock(TG_FILE_POPUP_LOCK);
}

static int status_int(const char *status, const char *key)
{
    char k[32];
    snprintf(k, sizeof k, "\n%s=", key);
    const char *v = strstr(status, k);
    return v ? atoi(v + strlen(k)) : 0;
}

static int locked(const char *status)
{
    if (strncmp(status, "state=viewing\n", 14) != 0) {
        return 0;
    }
    return status_int(status, "video") || status_int(status, "link");
}

/* The settings in minutes, 0 for Off */
typedef struct { int park; } save_t;

static int setting(const char *key)
{
    char v[16];
    if (H->cfg_get(NULL, key, v, sizeof v) <= 0) {
        return 0;
    }
    return atoi(v);
}

static save_t saved(int analog)
{
    save_t s = { 0 };
    if (!analog) {
        return s;
    }
    s.park = __atomic_load_n(&g_park_min, __ATOMIC_RELAXED);
    return s;
}

static const char *prox_name(int prox)
{
    if (prox == IDLE_PROX_NEAR) {
        return "near";
    }
    if (prox == IDLE_PROX_AWAY) {
        return "away";
    }
    return "unknown";
}

/* ---- every round ---- */
/* The request file asks the service for the park, with DDR lowered */
static void ask(int park)
{
    static int last;
    static int failed;
    if (park == last) {
        return;
    }
    if (!park) {
        unlink(g_want);
        TG_LOG(H, TG_INFO, "power: the detector asks the service for nothing");
        last = park;
        return;
    }
    if (files_replace(g_want, "", 0) != 0) {
        if (!failed) {
            TG_LOG(H, TG_WARN, "power: %s: %s", g_want, strerror(errno));
        }
        failed = 1;
        return;
    }
    failed = 0;
    TG_LOG(H, TG_INFO, "power: the detector asks the service for the park");
    last = park;
}

static void detector_log(const idle_t *d, int prox, int64_t now)
{
    TG_LOG(H, TG_INFO, "power: %s (%s), proximity %s, desk %d, keys %u, moves %u, put on %u, locks %u",
           IDLE_STATE_NAME[d->state], d->why, prox_name(prox), idle_desk(d, now), d->keys, d->moves, d->near_edges,
           d->lock_edges);
}

/* The detector's state while a setting is on, started anew when one changes; one log line a change of state */
static struct { save_t set; int last; } T = { .last = -1 };

/* The detector's tiers from the setting: IDLE, and with it the park, `park` min after the last use and the last lock */
static idle_params tiers(save_t s)
{
    idle_params p = IDLE_PARAMS_DEFAULT;
    p.deep_ms = INT_MAX;
    if (s.park) {
        p.lock_memory_ms = s.park * 60000;
        p.idle_ms = p.lock_memory_ms;
    }
    p.still_ms = p.idle_ms / 2 < p.still_ms ? p.idle_ms / 2 : p.still_ms;
    return p;
}

static void detector_switch(save_t s, int64_t now)
{
    if (s.park == T.set.park) {
        return;
    }
    const int want = s.park != 0;
    const idle_params p = tiers(s);
    pthread_mutex_lock(&g_mu);
    idle_init(&g_idle, &p, now);
    pthread_mutex_unlock(&g_mu);
    __atomic_store_n(&g_detecting, want, __ATOMIC_RELAXED);
    TG_LOG(H, TG_INFO, "power: idle detector %s: park %d min (0: Off)", want ? "on" : "off", s.park);
    T.set = s;
    T.last = -1;
}

/* Under g_mu */
static void detector_said(int state, int prox, int64_t now)
{
    if (state == T.last) {
        return;
    }
    detector_log(&g_idle, prox, now);
    T.last = state;
}

static void detector_tick(const idle_inputs *in, unsigned new_keys)
{
    pthread_mutex_lock(&g_mu);
    if (new_keys) {
        idle_key(&g_idle, __atomic_load_n(&g_key_ms, __ATOMIC_RELAXED));
    }
    const int state = idle_tick(&g_idle, in);
    detector_said(state, in->prox, in->now_ms);
    pthread_mutex_unlock(&g_mu);
}

void power_watch_step(int analog, const char *status)
{
    static unsigned keys_seen;
    const int64_t now = POWER_WATCH_NOW();
    const save_t set = saved(analog);
    detector_switch(set, now);
    if (!set.park) {
        ask(0);
        return;
    }
    if (POWER_WATCH_THREADS) {
        start(keys, &g_keys_on);
        start(imu, &g_imu_on);
    }
    const unsigned keys_now = __atomic_load_n(&g_keys, __ATOMIC_ACQUIRE);
    const unsigned new_keys = keys_now - keys_seen;
    keys_seen = keys_now;
    const idle_inputs in = { .now_ms = now, .locked = locked(status), .prox = proximity(), .flying = stock_ui_flying(),
                             .recording = record_runs(), .hold = hold() };
    detector_tick(&in, new_keys);
    ask(set.park && T.last >= IDLE_IDLE);
}

/* The setting is read here, at the start and on the loader's notice, never in a round */
static void settings_read(void) { __atomic_store_n(&g_park_min, setting("power_save"), __ATOMIC_RELAXED); }

void power_watch_start(const tg_host *host, const char *analog_dir)
{
    H = host;
    snprintf(g_want, sizeof g_want, "%s/%s", analog_dir, TG_POWER_REQUEST_FILE);
    unlink(g_want);                     /* a request from a UI that died: this one's detector starts ACTIVE */
    if (POWER_WATCH_CLIENT == 0) {
        TG_LOG(H, TG_INFO, "power: Power save does nothing on these goggles");
        return;
    }
    settings_read();
}

/* The loader's notice of new settings (its watcher thread). Never called from this module: another module's
 * tg_mod_changed, loaded RTLD_GLOBAL before this one, would answer the call. */
__attribute__((visibility("default"))) void tg_mod_changed(int what)
{
    if (!(what & TG_CHANGED_CONFIG) || !H || POWER_WATCH_CLIENT == 0) {
        return;
    }
    settings_read();
}

#ifdef TG_ANALOG_TEST
void power_watch_test_imu(const idle_sample *s)
{
    pthread_mutex_lock(&g_mu);
    idle_imu(&g_idle, s);
    pthread_mutex_unlock(&g_mu);
}

void power_watch_test_key(int64_t t_ms)
{
    __atomic_store_n(&g_key_ms, t_ms, __ATOMIC_RELAXED);
    __atomic_add_fetch(&g_keys, 1, __ATOMIC_RELEASE);
}
#endif
