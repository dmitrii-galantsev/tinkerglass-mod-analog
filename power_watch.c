// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "power_watch.h"

#include <dlfcn.h>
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
#include "power_off.h"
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
#define POWER_WATCH_NOHOLD TG_POWER_NOHOLD_FILE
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
#define SYM_TRIES 8                     /* then the getters are not in this UI */
#define KEY_POLL_MS 500

static const tg_host *H;
static char g_want[300];
static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;
static idle_t g_idle;                   /* under g_mu: the IMU thread and the worker */
static int g_detecting;                 /* atomic: the detector runs (a setting on while analog is on), and its threads */
static int g_park_min, g_off_min;       /* atomic: power_save and power_off in minutes, 0 for Off */
static int g_wear = 1;                  /* atomic: power_wear; 0 reads the proximity sensor as unknown */
static int g_volume = -1;               /* atomic: power_volume in % */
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

static void key_seen(int64_t t_ms)
{
    __atomic_store_n(&g_key_ms, t_ms, __ATOMIC_RELAXED);
    __atomic_add_fetch(&g_keys, 1, __ATOMIC_RELEASE);
}

static void imu_seen(const idle_sample *s)
{
    pthread_mutex_lock(&g_mu);
    idle_imu(&g_idle, s);
    pthread_mutex_unlock(&g_mu);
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
        if (ev[i].type == EV_KEY && ev[i].value == 1) {
            key_seen(mono_ms());
        }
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
            imu_seen(&s);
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
    if (!TG_CAPS_PROXIMITY) {
        return IDLE_PROX_UNKNOWN;
    }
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
typedef struct { int park, off; } save_t;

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
    save_t s = { 0, 0 };
    if (!analog) {
        return s;
    }
    s.park = __atomic_load_n(&g_park_min, __ATOMIC_RELAXED);
    s.off = __atomic_load_n(&g_off_min, __ATOMIC_RELAXED);
    return s;
}

/* ---- the warning (warn.h) ---- */
static struct {
    int on;
    int ms;                             /* its length */
    int64_t start;
    int next;                           /* the beep to come */
    int second;                         /* its second click is due this round */
    int played;                         /* clicks handed to the buzzer */
    const char *silent;                 /* why a click was not played, NULL while each one was */
} W;

#ifndef POWER_WATCH_AU_SYM
#define POWER_WATCH_AU_SYM(name) au_sym(name)
/* A symbol of libapp_util.so itself. The Sounds mod's gs_buzzer_playback, preloaded, answers tg_sym and every call
 * through libapp_util's own PLT; a lookup on libapp_util's handle starts at libapp_util. */
static void *au_sym(const char *name)
{
    void *h = dlopen("libapp_util.so", RTLD_NOW | RTLD_NOLOAD);
    void *f = h ? dlsym(h, name) : NULL;
    Dl_info i;
    if (h) {
        dlclose(h);
    }
    if (!f || !dladdr(f, &i) || !i.dli_fname) {
        return NULL;
    }
    const char *base = strrchr(i.dli_fname, '/');
    if (strcmp(base ? base + 1 : i.dli_fname, "libapp_util.so") != 0) {
        return NULL;
    }
    return f;
}
#endif

/* DJI's buzzer, looked up once. The warning's note goes straight to libapp_util's gs_buzzer_playback, past the Sounds
 * mod's wrapper and its volume, as BuzzerManager::playBack would pass it on (contract power.buzzer_*). Where the policy
 * object is not the one known, BuzzerManager::playBack instead, through the Sounds mod. The entry worker (the warning)
 * and the loader's watcher thread (the preview) play one note at a time. */
static pthread_mutex_t g_buzzer_mu = PTHREAD_MUTEX_INITIALIZER;
static struct {
    int looked;
    int said;                                   /* the path of the first note is in the log */
    void *(*instance)(void);                    /* BuzzerManager::getInstance() */
    int (*play_back)(void *, int, int, int);    /* BuzzerManager::playBack(hz, duty, ms): blocks for the note */
    int (*direct)(void *, int, int, int);       /* gs_buzzer_playback(context, hz, duty, ms): blocks for the note */
    const char *policy_vt;                      /* SoundWithBuzzerPolicy's vtable */
} B;

static void buzzer_look(void)
{
    B.looked = 1;
    *(void **)&B.instance = POWER_WATCH_SYM("_ZN13BuzzerManager11getInstanceEv");
    *(void **)&B.play_back = B.instance ? POWER_WATCH_SYM("_ZN13BuzzerManager8playBackEiii") : NULL;
    if (!TG_POWER_BUZZER_POLICY) {
        return;
    }
    *(void **)&B.direct = POWER_WATCH_AU_SYM("gs_buzzer_playback");
    B.policy_vt = POWER_WATCH_AU_SYM("_ZTV21SoundWithBuzzerPolicy");
}

/* The context gs_buzzer_playback takes, NULL where the policy object is not the known one. Its offsets hold for one
 * build; on any other, tg_mod_init (aircraft_switch.c, build_ok) starts nothing and no note is ever played. */
static void *buzzer_context(const char *mgr)
{
    if (!B.direct || !B.policy_vt) {
        return NULL;
    }
    char *policy = *(char *const *)(mgr + TG_POWER_BUZZER_POLICY);
    if (!policy || *(const char *const *)policy != B.policy_vt + 16) {      /* the vtable's address point */
        return NULL;
    }
    return policy + TG_POWER_BUZZER_CONTEXT;
}

#define REFUSED "the buzzer refused the note"
/* Under g_buzzer_mu: one click on this BuzzerManager; NULL when played, else why not */
static const char *play(const char *mgr, int vol)
{
    char v[16];
    if (!mgr || !B.play_back) {
        return "no BuzzerManager";
    }
    void *ctx = buzzer_context(mgr);
    if (!B.said) {
        B.said = 1;
        TG_LOG(H, TG_INFO, "power: notes go through %s", ctx ? "gs_buzzer_playback" : "BuzzerManager::playBack");
    }
    if (ctx && mgr[TG_POWER_BUZZER_MUTE]) {
        return "the buzzer is muted";
    }
    if (ctx) {
        return B.direct(ctx, WARN_HZ, warn_duty(vol), WARN_NOTE_MS) ? REFUSED : NULL;
    }
    if (H->cfg_get("sounds", "sound", v, sizeof v) > 0 && !strcmp(v, "Off")) {
        return "the Sounds mod is Off";
    }
    return B.play_back((void *)mgr, WARN_HZ, warn_duty(vol), WARN_NOTE_MS) ? REFUSED : NULL;
}

/* One click of the warning sound at this volume; NULL when played, else why not */
static const char *note(int vol)
{
    if (vol <= 0) {
        return "Warning volume 0";
    }
    pthread_mutex_lock(&g_buzzer_mu);
    if (!B.looked) {
        buzzer_look();
    }
    const char *why = play(B.instance ? B.instance() : NULL, vol);
    pthread_mutex_unlock(&g_buzzer_mu);
    return why;
}

static void click(int k, int second)
{
    const char *why = note(__atomic_load_n(&g_volume, __ATOMIC_RELAXED));
    if (why) {
        TG_LOG(H, TG_INFO, "power: warning beep %d/%d click %d silent: %s", k + 1, warn_beeps(W.ms), second + 1, why);
        W.silent = why;
        return;
    }
    TG_LOG(H, TG_INFO, "power: warning beep %d/%d click %d", k + 1, warn_beeps(W.ms), second + 1);
    W.played++;
}

static void warn_start(int64_t now)
{
    const idle_params p = IDLE_PARAMS_DEFAULT;
    memset(&W, 0, sizeof W);
    W.on = 1;
    W.ms = p.warn_ms;
    W.start = now;
    TG_LOG(H, TG_INFO, "power: warning started, %d s", W.ms / 1000);
}

static void warn_stop(const char *how)
{
    if (!W.on) {
        return;
    }
    TG_LOG(H, TG_INFO, "power: warning %s", how);
    W.on = 0;
}

static void warn_step(int64_t now)
{
    if (W.second) {
        click(W.next - 1, 1);
        W.second = 0;
    }
    const int64_t at = warn_beep_ms(W.next, W.ms);
    if (at >= 0 && now - W.start >= at) {
        click(W.next, 0);
        W.next++;
        W.second = 1;
    }
}

/* The detector's state while a setting is on, started anew when one changes; one log line a change of state */
static struct { save_t set; int last; } T = { .last = -1 };

/* due: a WARN ran out this round; the power-off follows after g_mu. One that DJI refused is not asked again, nor warned
 * for, until the detector starts anew (a setting changes, or analog ends); a warning that was not heard only skips this
 * one. */
static int g_off_due, g_off_refused;
static void power_off(void)
{
    if (!g_off_due || g_off_refused) {
        g_off_due = 0;
        return;
    }
    g_off_due = 0;
    if (__atomic_load_n(&g_off_min, __ATOMIC_RELAXED) != T.set.off) {   /* changed since this round read it */
        return;
    }
    if (__atomic_load_n(&g_volume, __ATOMIC_RELAXED) <= 0) {    /* set after the last click, which played */
        W.silent = "Warning volume 0";
    }
    if (W.silent || W.played < 2 * warn_beeps(W.ms)) {          /* fewer: this worker stalled over the end */
        TG_LOG(H, TG_WARN, "power: no power-off: the warning was not heard whole (%s)", W.silent ? W.silent : "clicks missing");
        return;
    }
    TG_LOG(H, TG_INFO, "power: the warning ran out: switching the goggles off");
    g_off_refused = POWER_OFF(H) != 0;
}

/* ---- every round ---- */
/* The request file asks the service for the park, with DDR lowered */
static int g_asked;                     /* what the file asks for: 1 the park */
static void ask(int park)
{
    static int failed;
    if (park == g_asked) {
        return;
    }
    const int rc = park ? files_replace(g_want, "", 0) : unlink(g_want);
    if (rc != 0 && (park || errno != ENOENT)) {         /* again in the next round */
        if (!failed) {
            TG_LOG(H, TG_WARN, "power: %s: %s", g_want, strerror(errno));
        }
        failed = 1;
        return;
    }
    failed = 0;
    TG_LOG(H, TG_INFO, "power: the detector asks the service for %s", park ? "the park" : "nothing");
    g_asked = park;
}

/* The detector's tiers from the settings: IDLE, and with it the park, `park` min after the last use and the last lock;
 * the power-off `off` min after the last use, the warning its last minute, and the warning never before the park */
static idle_params tiers(save_t s)
{
    idle_params p = IDLE_PARAMS_DEFAULT;
    p.deep_ms = INT_MAX;
    if (s.off) {
        p.deep_ms = (s.off * 60000) - p.warn_ms;
        p.lock_memory_ms = p.deep_ms;
        p.idle_ms = p.deep_ms < p.idle_ms ? p.deep_ms : p.idle_ms;
    }
    if (s.park) {
        p.lock_memory_ms = s.park * 60000;
        p.idle_ms = p.lock_memory_ms;
        p.deep_ms = p.deep_ms > p.idle_ms ? p.deep_ms : p.idle_ms;
    }
    p.still_ms = p.idle_ms / 2 < p.still_ms ? p.idle_ms / 2 : p.still_ms;
    return p;
}

static void detector_switch(save_t s, int64_t now)
{
    if (s.park == T.set.park && s.off == T.set.off) {
        return;
    }
    const int want = s.park || s.off;
    const idle_params p = tiers(s);
    pthread_mutex_lock(&g_mu);
    idle_init(&g_idle, &p, now);
    pthread_mutex_unlock(&g_mu);
    __atomic_store_n(&g_detecting, want, __ATOMIC_RELAXED);
    TG_LOG(H, TG_INFO, "power: idle detector %s: park %d min, power-off %d min (0: Off)", want ? "on" : "off", s.park, s.off);
    warn_stop("ended: the setting changed");
    T.set = s;
    g_off_refused = 0;
    T.last = -1;
}

/* Under g_mu */
static void detector_said(int state, int prox, int64_t now)
{
    if (state == T.last) {
        return;
    }
    const idle_t *d = &g_idle;
    TG_LOG(H, TG_INFO, "power: %s (%s), proximity %s, desk %d, keys %u, moves %u, put on %u, locks %u",
           IDLE_STATE_NAME[state], d->why, IDLE_PROX_NAME[prox], idle_desk(d, now), d->keys, d->moves, d->near_edges,
           d->lock_edges);
    if (state == IDLE_WARN && T.set.off && g_off_refused) {
        TG_LOG(H, TG_INFO, "power: no warning: the last power-off was refused");
    }
    if (state == IDLE_WARN && T.set.off && !g_off_refused) {
        warn_start(now);
    }
    if (T.last == IDLE_WARN && state == IDLE_DEEP) {
        warn_stop("ran out");
        g_off_due = T.set.off > 0;      /* Off is INT_MAX ms to the detector (tiers), which is 25 days, not never */
    }
    if (T.last == IDLE_WARN && state != IDLE_DEEP) {
        char how[64];
        snprintf(how, sizeof how, "cancelled: %s", d->why);
        warn_stop(how);
    }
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
    if (!set.park && !set.off) {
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
    const int prox = __atomic_load_n(&g_wear, __ATOMIC_RELAXED) ? proximity() : IDLE_PROX_UNKNOWN;
    const idle_inputs in = { .now_ms = now, .locked = locked(status), .prox = prox, .flying = stock_ui_flying(),
                             .recording = record_active(), .hold = hold() };
    detector_tick(&in, new_keys);
    power_off();
    if (W.on) {
        warn_step(now);
    }
    ask(set.park && T.last >= IDLE_IDLE);
}

/* The power settings are read here, at the start and on the loader's notice, never in a round. A new Warning volume
 * plays one click as a preview. */
static void settings_read(void)
{
    __atomic_store_n(&g_park_min, setting("power_save"), __ATOMIC_RELAXED);
    __atomic_store_n(&g_off_min, setting("power_off"), __ATOMIC_RELAXED);
    char v[4];
    const int wear = !(H->cfg_get(NULL, "power_wear", v, sizeof v) > 0 && v[0] == '0');
    if (__atomic_exchange_n(&g_wear, wear, __ATOMIC_RELAXED) != wear) {
        TG_LOG(H, TG_INFO, "power: Wear sensor %s", wear ? "used" : "ignored");
    }
    const int vol = setting("power_volume");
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

void power_watch_start(const tg_host *host, const char *analog_dir)
{
    H = host;
    snprintf(g_want, sizeof g_want, "%s/%s", analog_dir, TG_POWER_REQUEST_FILE);
    /* a request from a UI that died: this one's detector starts ACTIVE, and removes it later if this fails */
    g_asked = unlink(g_want) != 0 && errno != ENOENT;
    if (POWER_WATCH_CLIENT == 0) {
        TG_LOG(H, TG_INFO, "power: Power save and Power off after do nothing on these goggles");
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
