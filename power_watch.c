// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "power_watch.h"

#include <dlfcn.h>
#include <errno.h>
#include <limits.h>
#include <fcntl.h>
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
#include "power_off.h"
#include "power_switch.h"
#include "record.h"
#include "stock_ui.h"
#include "tg_contract.h"
#include "tg_hub.h"
#include "tg_sym.h"
#include "warn.h"

#ifndef POWER_WATCH_NOW                 /* the host test runs on a clock of its own, without threads, and switches nothing off */
#define POWER_WATCH_NOW() mono_ms()
#define POWER_WATCH_THREADS 1
#define POWER_OFF(h) power_off_request(h)
#define POWER_WATCH_SWITCH TG_POWER_TEST_SWITCH
#endif
#ifndef POWER_WATCH_CLIENT
#define POWER_WATCH_CLIENT TG_POWER_SYSMODE_CLIENT
#endif
#ifndef POWER_WATCH_RUN                 /* and its own run directory */
#define POWER_WATCH_RUN TG_PATH_RUN
#endif
#ifndef POWER_WATCH_SYM                 /* the host test hands in its own buzzer and proximity getters */
#define POWER_WATCH_SYM(name) tg_sym(name)
#endif
#define HUB_RETRY_MS 5000
#define SYM_RETRY_TICKS 16              /* 4 s: libapp_util.so may come after us */
#define SYM_TRIES 8                     /* then the getters are not in this UI (Goggles N3) */
#define KEY_POLL_MS 500

static const tg_host *H;
static char g_wake[300], g_want[300];
static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;
static idle_t g_idle;                   /* under g_mu: the IMU thread and the worker */
static int g_detecting;                 /* atomic: the detector runs (a setting on while analog is on) */
static int g_park_min, g_off_min;       /* atomic: power_save and power_off in minutes, 0 for Off */
static int g_volume = -1;               /* atomic: power_volume in % */
static int g_keys_on, g_imu_on;         /* the threads run */
static int g_keys_want;                 /* atomic: the key reader is wanted (the detector, or a test switch) */
static int g_keys_dead;                 /* atomic: no key device could be read: nobody can say there is no use */
static unsigned g_keys;                 /* atomic: presses seen */
static int64_t g_key_ms;                /* atomic: the last one's time */
static struct {
    int (*enabled)(void), (*away)(void);
    void *(*instance)(void);            /* BuzzerManager::getInstance() */
    int (*play_back)(void *, int, int, int);    /* BuzzerManager::playBack(hz, duty, ms): blocks for the note */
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

static void *keys(void *arg)
{
    (void)arg;
    struct pollfd p[2] = { { open_key(TG_KEY_BACK_DEV), POLLIN, 0 }, { open_key(TG_KEY_UP_DEV), POLLIN, 0 } };
    while ((p[0].fd >= 0 || p[1].fd >= 0) && __atomic_load_n(&g_keys_want, __ATOMIC_RELAXED)) {
        if (poll(p, 2, KEY_POLL_MS) <= 0) {
            continue;
        }
        for (int d = 0; d < 2; d++) {
            if (p[d].revents & (POLLERR | POLLHUP | POLLNVAL)) {
                close(p[d].fd);
                p[d].fd = -1;
                continue;
            }
            if (p[d].revents & POLLIN) {
                read_keys(p[d].fd);
            }
        }
    }
    const int dead = p[0].fd < 0 && p[1].fd < 0;
    for (int d = 0; d < 2; d++) {
        if (p[d].fd >= 0) {
            close(p[d].fd);
        }
    }
    if (dead) {
        TG_LOG(H, TG_WARN, "power: no key can be read: the goggles count as in use");
    }
    __atomic_store_n(&g_keys_dead, dead, __ATOMIC_RELAXED);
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

/* A menu, a panel or a popup has the buttons (view/quickkey.c buttons_taken), or DJI is busy for a reason of its own
 * (unless the test switch says nohold) */
static int hold(int bits)
{
    char p[256];
    if (stock_ui_dji_busy() && !(bits & POWER_NOHOLD)) {
        return 1;
    }
    if (__atomic_load_n(&g_keys_dead, __ATOMIC_RELAXED)) {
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

/* The settings, minutes with 0 for Off: an old power_save (Log, On) reads as Off */
typedef struct { int park, off; } save_t;

static int minutes(const char *key)
{
    char v[16];
    if (H->cfg_get(NULL, key, v, sizeof v) <= 0) {
        return 0;
    }
    return atoi(v);
}

static int volume(void)
{
    char v[16];
    if (H->cfg_get(NULL, "power_volume", v, sizeof v) <= 0) {
        return 0;
    }
    return atoi(v);
}

static save_t saved(int analog)
{
    save_t s = { 0, 0 };
    if (!analog) {
        return s;
    }
    s.park = __atomic_load_n(&g_park_min, __ATOMIC_RELAXED);
    s.off = __atomic_load_n(&g_off_min, __ATOMIC_RELAXED);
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

/* ---- the warning (warn.h) ---- */
static struct {
    int on;
    int ms;                             /* its length */
    int64_t start;
    int next;                           /* the beep to come */
    int second;                         /* its second click is due this round */
    const char *what;                   /* "test switch" or "detector" */
    int detector;                       /* the detector's: it ends with WARN, the test switch leaves it alone */
    int played;                         /* clicks handed to the buzzer */
    const char *silent;                 /* why the last click was not, NULL when it was */
} W;

#ifndef POWER_WATCH_SOUNDS_WRAPS
#define POWER_WATCH_SOUNDS_WRAPS() sounds_wraps()
/* Whether DJI's notes go through another mod's gs_buzzer_playback (the Sounds mod's, which scales them by its volume) */
static int sounds_wraps(void)
{
    Dl_info i;
    const void *f = dlsym(RTLD_DEFAULT, "gs_buzzer_playback");
    if (!f || !dladdr(f, &i) || !i.dli_fname) {
        return 0;
    }
    const char *base = strrchr(i.dli_fname, '/');
    return strcmp(base ? base + 1 : i.dli_fname, "libapp_util.so") != 0;
}
#endif

/* The Sounds mod's volume over our notes, 100 when it leaves them alone */
static int sounds_volume(void)
{
    char v[16];
    if (!POWER_WATCH_SOUNDS_WRAPS()) {
        return 100;
    }
    if (H->cfg_get("sounds", "all", v, sizeof v) > 0 && !strcmp(v, "0")) {
        return 100;
    }
    if (H->cfg_get("sounds", "volume", v, sizeof v) <= 0) {
        return 100;
    }
    return atoi(v);
}

/* Why a click cannot be heard at this volume, NULL when it can */
static const char *unheard(int vol)
{
    char v[16];
    if (vol <= 0) {
        return "Warning volume 0";
    }
    if (H->cfg_get("sounds", "sound", v, sizeof v) > 0 && !strcmp(v, "Off")) {
        return "the Sounds mod is Off";
    }
    if (!X.play_back) {
        *(void **)&X.instance = POWER_WATCH_SYM("_ZN13BuzzerManager11getInstanceEv");
        *(void **)&X.play_back = X.instance ? POWER_WATCH_SYM("_ZN13BuzzerManager8playBackEiii") : NULL;
    }
    if (!X.play_back) {
        return "no BuzzerManager";
    }
    return NULL;
}

/* One click of the warning sound at this volume, through DJI's buzzer player; NULL when played, else why not */
static const char *note(int vol)
{
    const char *why = unheard(vol);
    if (why) {
        return why;
    }
    void *mgr = X.instance();
    if (!mgr) {
        return "no BuzzerManager";
    }
    X.play_back(mgr, WARN_HZ, warn_duty(vol, sounds_volume()), WARN_NOTE_MS);
    return NULL;
}

static void click(int k, int second, int64_t now)
{
    struct timespec wall;
    clock_gettime(CLOCK_REALTIME, &wall);
    W.silent = note(__atomic_load_n(&g_volume, __ATOMIC_RELAXED));
    if (W.silent) {
        TG_LOG(H, TG_INFO, "power: warning beep %d/%d click %d at t=%lld wall=%lld.%03ld silent: %s", k + 1, warn_beeps(W.ms),
               second + 1, (long long)now, (long long)wall.tv_sec, wall.tv_nsec / 1000000, W.silent);
        return;
    }
    TG_LOG(H, TG_INFO, "power: warning beep %d/%d click %d at t=%lld wall=%lld.%03ld", k + 1, warn_beeps(W.ms), second + 1,
           (long long)now, (long long)wall.tv_sec, wall.tv_nsec / 1000000);
    W.played++;
}

static void warn_start(const char *what, int detector, int64_t now)
{
    const idle_params p = IDLE_PARAMS_DEFAULT;
    memset(&W, 0, sizeof W);
    W.on = 1;
    W.ms = p.warn_ms;
    W.start = now;
    W.what = what;
    W.detector = detector;
    TG_LOG(H, TG_INFO, "power: warning started (%s), %d s", what, W.ms / 1000);
}

static void warn_stop(const char *how)
{
    if (!W.on) {
        return;
    }
    TG_LOG(H, TG_INFO, "power: warning %s (%s)", how, W.what);
    W.on = 0;
}

/* 1 while it runs, 0 when it ran out this round */
static int warn_step(int64_t now)
{
    if (W.second) {
        click(W.next - 1, 1, now);
        W.second = 0;
    }
    const int64_t at = warn_beep_ms(W.next, W.ms);
    if (at >= 0 && now - W.start >= at) {
        click(W.next, 0, now);
        W.next++;
        W.second = 1;
    }
    return now - W.start < W.ms || W.second;
}

/* The detector's WARN ran out (idle.h expired, under g_mu): the power-off follows after the lock. A refused one is
 * not asked again, nor warned for, until the detector starts anew (the setting changes, or analog ends) */
static int g_off_due, g_off_refused;
static void expired(void *ctx)
{
    (void)ctx;
    g_off_due = 1;
}

static void power_off(int acts)
{
    if (!g_off_due) {
        return;
    }
    g_off_due = 0;
    if (!acts) {
        TG_LOG(H, TG_INFO, "power: the warning ran out: no power-off on these goggles");
        return;
    }
    if (g_off_refused) {
        return;
    }
    if (!W.detector || !W.played) {
        TG_LOG(H, TG_WARN, "power: no power-off: nobody could hear the warning (%s)", W.silent ? W.silent : "no click");
        g_off_refused = 1;
        return;
    }
    TG_LOG(H, TG_INFO, "power: the warning ran out: switching the goggles off");
    g_off_refused = POWER_OFF(H) != 0;
}

/* ---- every round ---- */
static void wake(const char *why)
{
    if (access(g_wake, F_OK) == 0) {
        return;                         /* the service has not taken the last one yet */
    }
    if (files_replace(g_wake, why, strlen(why)) != 0) {
        TG_LOG(H, TG_WARN, "power: %s: %s", g_wake, strerror(errno));
        return;
    }
    TG_LOG(H, TG_INFO, "power: park woken: %s", why);
}

/* What the detector asks of the service (power_switch.h words in the request file): park ddr from IDLE on */
static void ask(int bits)
{
    static int last;
    if (bits == last) {
        return;
    }
    if (!bits) {
        unlink(g_want);
        TG_LOG(H, TG_INFO, "power: the detector asks the service for nothing");
        last = bits;
        return;
    }
    static const char WORDS[] = "park ddr\n";
    static int failed;
    if (files_replace(g_want, WORDS, sizeof WORDS - 1) != 0) {
        if (!failed) {
            TG_LOG(H, TG_WARN, "power: %s: %s", g_want, strerror(errno));
        }
        failed = 1;
        return;
    }
    failed = 0;
    TG_LOG(H, TG_INFO, "power: the detector asks the service for park ddr");
    last = bits;
}

/* What should end a park now, NULL for nothing. Keys and moves since the last round */
static const char *wake_reason(unsigned new_keys, unsigned new_moves, int prox, int flying)
{
    if (flying) {
        return "an armed aircraft";
    }
    if (new_keys) {
        return "a key";
    }
    if (prox == IDLE_PROX_NEAR) {
        return "proximity near";
    }
    if (new_moves) {
        return "the head moved";
    }
    return NULL;
}

/* The test switch's warn: once per writing of the switch, cancelled like the real one, and nothing after it */
static void warn_switch(const power_switch_t *sw, int analog, const char *why, int64_t now)
{
    static power_switch_t used;
    if (W.on && W.detector) {
        return;
    }
    if (W.on && why) {
        char how[64];
        snprintf(how, sizeof how, "cancelled by %s", why);
        warn_stop(how);
        used = *sw;
        return;
    }
    if (W.on && !(sw->bits & POWER_WARN)) {
        warn_stop("released");
        return;
    }
    if (W.on) {
        if (!warn_step(now)) {
            warn_stop("ran out: no power off (test switch), it cancels itself");
            used = *sw;
        }
        return;
    }
    if (!analog || !(sw->bits & POWER_WARN) || power_switch_same(sw, &used)) {
        return;
    }
    warn_start("test switch", 0, now);
    warn_step(now);
}

static void detector_log(const idle_t *d, int prox, int64_t now)
{
    TG_LOG(H, TG_INFO, "power: %s (%s), proximity %s, desk %d, keys %u, moves %u, put on %u, locks %u",
           IDLE_STATE_NAME[d->state], d->why, prox_name(prox), idle_desk(d, now), d->keys, d->moves, d->near_edges,
           d->lock_edges);
}

static const char *on_off(int on)
{
    if (on) {
        return "on";
    }
    return "off";
}

/* The detector's state while a setting is on: started anew when one changes, one log line a change. park and off: what
 * the detector may do (neither on goggles without a sysmode client) */
static struct { save_t set; int park, off, last; unsigned moves_seen; } T = { .last = -1 };

static void detector_switch(save_t s, int64_t now)
{
    if (s.park == T.set.park && s.off == T.set.off) {
        return;
    }
    const int want = s.park || s.off;
    pthread_mutex_lock(&g_mu);
    const idle_params p = IDLE_PARAMS_DEFAULT;
    idle_init(&g_idle, &p, now);
    g_idle.expired = expired;
    pthread_mutex_unlock(&g_mu);
    __atomic_store_n(&g_detecting, want, __ATOMIC_RELAXED);
    const int client = POWER_WATCH_CLIENT != 0;
    T.park = s.park && client;
    T.off = s.off && client;
    TG_LOG(H, TG_INFO, "power: idle detector %s: park %d min, power-off %d min (0: Off)", on_off(want), s.park, s.off);
    if (want && POWER_WATCH_CLIENT == 0) {
        TG_LOG(H, TG_INFO, "power: no park or power-off on these goggles: the detector only logs");
    }
    if (W.detector) {
        warn_stop("ended: the setting changed");
    }
    T.set = s;
    g_off_refused = 0;
    T.last = -1;
    T.moves_seen = 0;
}

/* Under g_mu */
static void detector_said(int state, int prox, int64_t now)
{
    if (state == T.last) {
        return;
    }
    detector_log(&g_idle, prox, now);
    if (state == IDLE_WARN && T.off && g_off_refused) {
        TG_LOG(H, TG_INFO, "power: no warning: the last power-off was refused");
    }
    if (state == IDLE_WARN && T.off && !g_off_refused) {
        warn_start("detector", 1, now);
    }
    if (state == IDLE_WARN && !T.off) {
        TG_LOG(H, TG_INFO, "power: warning started (detector, log only: no beep)");
    }
    if (T.last == IDLE_WARN && state == IDLE_DEEP && W.detector) {
        warn_stop("ran out");
    }
    if (T.last == IDLE_WARN && state != IDLE_DEEP) {
        char how[64];
        snprintf(how, sizeof how, "cancelled: %s", g_idle.why);
        if (W.detector) {
            warn_stop(how);
        }
        TG_LOG(H, TG_INFO, "power: warning cancelled (detector: %s)", g_idle.why);
    }
    T.last = state;
}

static int lock_quiet(int64_t now)
{
    pthread_mutex_lock(&g_mu);
    const int quiet = idle_lock_quiet(&g_idle, now);
    pthread_mutex_unlock(&g_mu);
    return quiet;
}

/* One tick of the detector; the moves since the last one */
static unsigned detector_tick(const idle_inputs *in, unsigned new_keys)
{
    pthread_mutex_lock(&g_mu);
    if (new_keys) {
        idle_key(&g_idle, __atomic_load_n(&g_key_ms, __ATOMIC_RELAXED));
    }
    const int state = idle_tick(&g_idle, in);
    const unsigned moves = g_idle.moves - T.moves_seen;
    T.moves_seen = g_idle.moves;
    detector_said(state, in->prox, in->now_ms);
    pthread_mutex_unlock(&g_mu);
    return moves;
}

/* The detector's tiers from the settings, every round: the park after `park` min without use and without a lock, the
 * power-off `off` min after the last use, the warning its last minute; never DEEP within the park's lock memory.
 * The test switch's fast makes them 1 and 5 min. */
static void tiers(save_t s, int bits)
{
    const idle_params d = IDLE_PARAMS_DEFAULT;
    if (bits & POWER_FAST) {
        s.park = s.park ? POWER_FAST_PARK_MIN : 0;
        s.off = s.off ? POWER_FAST_OFF_MIN : 0;
    }
    int lock = d.lock_memory_ms;
    int deep = INT_MAX;
    if (s.off) {
        deep = (s.off * 60000) - d.warn_ms;
        lock = deep;
    }
    if (s.park) {
        lock = s.park * 60000;
    }
    const int idle = lock < d.idle_ms ? lock : d.idle_ms;
    const int still = idle / 2 < d.still_ms ? idle / 2 : d.still_ms;
    pthread_mutex_lock(&g_mu);
    g_idle.p.lock_memory_ms = lock;
    g_idle.p.deep_ms = deep;
    g_idle.p.idle_ms = idle;
    g_idle.p.still_ms = still;
    pthread_mutex_unlock(&g_mu);
}

/* The test switch's bench words, nohold (hold()) and fast (tiers()), said once when they come and go */
static void bench_words(int bits)
{
    static int last;
    const int now = bits & (POWER_NOHOLD | POWER_FAST);
    if (now == last) {
        return;
    }
    if ((now ^ last) & POWER_NOHOLD) {
        TG_LOG(H, TG_INFO, "power: test switch: DJI's own busy reasons %s", (now & POWER_NOHOLD) ? "ignored" : "count again");
    }
    if ((now ^ last) & POWER_FAST) {
        TG_LOG(H, TG_INFO, "power: test switch: %s", (now & POWER_FAST) ? "fast tiers, park after 1 min, power-off after 5" : "tiers as set");
    }
    last = now;
}

static void ui_levers(const power_switch_t *sw, int analog)
{
    static int last;
    const int ui = analog ? sw->bits & (POWER_IDLE | POWER_PANEL) : 0;
    if (ui != last) {
        TG_LOG(H, TG_INFO, "power: test switch: idle %s, panel %s", on_off(ui & POWER_IDLE), on_off(ui & POWER_PANEL));
        last = ui;
    }
    stock_ui_power(ui);
}

void power_watch_step(int analog, const char *status)
{
    static unsigned keys_seen;
    const int64_t now = POWER_WATCH_NOW();
    const power_switch_t sw = power_switch_read(POWER_WATCH_SWITCH);
    ui_levers(&sw, analog);
    const save_t set = saved(analog);
    const int want = set.park || set.off;
    /* Off is inert: keys and proximity only for the detector or a test switch (a park's wake) */
    const int watch = analog && (want || sw.bits);
    detector_switch(set, now);
    bench_words(sw.bits);
    if (want) {
        tiers(set, sw.bits);
    }
    __atomic_store_n(&g_keys_want, watch, __ATOMIC_RELAXED);
    if (POWER_WATCH_THREADS && watch) {
        start(keys, &g_keys_on);
    }
    if (POWER_WATCH_THREADS && want) {
        start(imu, &g_imu_on);
    }
    const unsigned keys_now = __atomic_load_n(&g_keys, __ATOMIC_ACQUIRE);
    const unsigned new_keys = keys_now - keys_seen;
    keys_seen = keys_now;
    const int prox = watch ? proximity() : IDLE_PROX_UNKNOWN;
    const int flying = stock_ui_flying();
    unsigned new_moves = 0;
    if (want) {
        const idle_inputs in = { .now_ms = now, .locked = locked(status), .prox = prox, .flying = flying,
                                 .recording = record_runs(), .hold = hold(sw.bits) };
        new_moves = detector_tick(&in, new_keys);
        power_off(T.off);
    }
    if (W.on && W.detector) {
        warn_step(now);
    }
    const char *why = wake_reason(new_keys, new_moves, prox, flying);
    if (!why && locked(status)) {
        why = "a signal";
    }
    warn_switch(&sw, analog, why, now);
    ask(T.park && want && T.last >= IDLE_IDLE && lock_quiet(now) ? POWER_PARK | POWER_DDR : 0);
    if (why && !strncmp(status, "state=parked\n", 13)) {
        wake(why);
    }
}

void power_watch_start(const tg_host *host, const char *analog_dir)
{
    H = host;
    snprintf(g_wake, sizeof g_wake, "%s/%s", analog_dir, TG_POWER_WAKE_FILE);
    snprintf(g_want, sizeof g_want, "%s/%s", analog_dir, TG_POWER_REQUEST_FILE);
    unlink(g_want);                     /* a request from a UI that died: this one's detector starts ACTIVE */
    tg_mod_changed(TG_CHANGED_CONFIG);
}

/* The loader's notice of new settings (its watcher thread): the power settings are read here, never in a round. A new
 * Warning volume plays one click as a preview. */
__attribute__((visibility("default"))) void tg_mod_changed(int what)
{
    if (!(what & TG_CHANGED_CONFIG) || !H) {
        return;
    }
    __atomic_store_n(&g_park_min, minutes("power_save"), __ATOMIC_RELAXED);
    __atomic_store_n(&g_off_min, minutes("power_off"), __ATOMIC_RELAXED);
    const int vol = volume();
    const int was = __atomic_exchange_n(&g_volume, vol, __ATOMIC_RELAXED);
    if (was < 0 || was == vol) {
        return;
    }
    const char *why = note(vol);
    if (why) {
        TG_LOG(H, TG_INFO, "power: Warning volume %d %%, no preview: %s", vol, why);
        return;
    }
    TG_LOG(H, TG_INFO, "power: Warning volume %d %%, one click as a preview", vol);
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
