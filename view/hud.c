// SPDX-License-Identifier: AGPL-3.0-or-later
#include "hud.h"
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/eventfd.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>
#include "tg_contract.h"
#include "../dgram.h"

/* An antenna's bars. The picture falls apart from -82 to -88 dB (safety.md) */
static int level_bars(int db) { return db >= -55 ? 4 : db >= -65 ? 3 : db >= -75 ? 2 : db >= -85 ? 1 : 0; }

#define HUD_LOW 10              /* looks, 2 s */

static void settle(int *shown, int now, int by) { if (now > *shown + by || now < *shown - by) *shown = now; }

/* A report comes every 2 s. In logs of analog sessions (2026-12-08, 20 to 100 KB/s) the last 64 KB had one in only half
 * of the looks at worst, 256 KB in 97 %. */
#define HUD_BATTERY_TAIL (256 * 1024)

int hud_battery_read(const char *path, int *soc, int *charging, long *at) {
    FILE *f = path && *path ? fopen(path, "re") : NULL;
    if (!f) return 0;
    static char buf[HUD_BATTERY_TAIL + 1];
    size_t got = 0;
    long from = 0;
    if (fseek(f, 0, SEEK_END) == 0) {
        const long n = ftell(f), take = n > HUD_BATTERY_TAIL ? HUD_BATTERY_TAIL : n;
        from = n - take;
        if (take > 0 && fseek(f, from, SEEK_SET) == 0) got = fread(buf, 1, (size_t)take, f);
    }
    fclose(f);
    for (size_t i = 0; i < got; i++) if (!buf[i]) buf[i] = ' ';
    while (got && buf[got - 1] != '\n') got--;          /* a line still being written: 97 could read as 9 */
    buf[got] = 0;
    const char *last = NULL;
    for (const char *q = strstr(buf, "real_soc:"); q; q = strstr(q + 1, "real_soc:")) last = q;
    int v = 0, ch = 0;
    if (!last || sscanf(last, "real_soc:%d", &v) != 1 || v < 0 || v > 100) return 0;
    const char *c = strstr(last, "bat_on_charge:");
    *soc = v;
    *at = from + (last - buf);
    *charging = c && c < last + strcspn(last, "\n") && sscanf(c, "bat_on_charge:%d", &ch) == 1 && ch != 0;
    return 1;
}

void hud_battery_look(hud_battery_t *b, const char *path) {
    int pct, charging;
    long at;
    if (hud_battery_read(path, &pct, &charging, &at) && at != b->at) *b = (hud_battery_t){ pct, charging, 0, at };
    else if (b->missed < HUD_BATTERY_MISSED && ++b->missed == HUD_BATTERY_MISSED) b->pct = -1, b->charging = 0;
}

static int g_battery;                                   /* atomic: the card has a value */
int hud_battery_known(void) { return __atomic_load_n(&g_battery, __ATOMIC_RELAXED); }

void hud_params(const hud_in_t *in, const analog_settings_t *set, hud_shown_t *shown, g3h_params_t *out) {
    /* by mask bit; A2 and R0 are the left ones, which on the N3 come second */
    static const int ROW[4] = { [0 ^ TG_ANTS_HUD_SWAP] = G3H_R0, [1 ^ TG_ANTS_HUD_SWAP] = G3H_R1,
                                [2 ^ TG_ANTS_HUD_SWAP] = G3H_A2, [3 ^ TG_ANTS_HUD_SWAP] = G3H_A3 };
    memset(out, 0, sizeof *out);
    out->side = set->hud_side;
    out->vpos = set->hud_vpos;
    out->size = set->hud_size;
    out->is_4_3 = in->bars_beside;
    out->batt_pct = in->batt_pct;
    out->batt_charging = in->batt_charging ? 1 : 0;
    float max = 0;
    int best = 0;
    for (int a = 0; a < 4; a++) {
        if (in->ants >> a & 1u) out->used |= 1u << ROW[a];
        if (in->four && in->power[a] > max) max = in->power[a];
    }
    if (in->four) out->headband = in->headband & 3u;
    /* always rows for two: the pair in use, or the one in use and its neighbour */
    const unsigned u = out->used, a23 = 1u << G3H_A2 | 1u << G3H_A3, r01 = 1u << G3H_R0 | 1u << G3H_R1;
    out->shown = in->four ? a23 | r01 : u & (u - 1u) ? u : u & r01 ? r01 : a23;
    snprintf(out->channel, sizeof out->channel, "%.2s", in->channel ? in->channel : "");
    /* the colour from the lines on time: 98 % with a good picture, 80 to 95 at the edge of range, 55 to 73 where it tears */
    settle(&shown->sync, in->sync, 5);
    out->quality = shown->sync >= 80 ? 3 : shown->sync >= 60 ? 2 : 1;
    if (!(out->cvbs_ok = in->video)) {              /* NO SIG: no level, no bars */
        shown->low = shown->weak = 0;
        return;
    }
    settle(&shown->db, in->signal_db, 1);
    out->sig_db = shown->db;
    for (int a = 0; a < 4; a++) {
        if (!(in->ants >> a & 1u)) continue;
        /* with two only the stronger one's level is known: both get it */
        const float down = max > 0 ? 10 * log10f(in->power[a] > max * 1e-6f ? in->power[a] / max : 1e-6f) : 0;
        settle(&shown->ant[a], in->signal_db + (int)lrintf(down), 2);
        out->bars[ROW[a]] = level_bars(shown->ant[a]);
        if (out->bars[ROW[a]] > best) best = out->bars[ROW[a]];
    }
    /* Near the end of range the picture still holds (at -81 dB, 2026-12-13): amber by the level, when it has stayed down.
     * A fading signal crosses one bar many times a second. */
    if (best <= 1) shown->low += shown->low < HUD_LOW; else shown->low -= shown->low > 0;
    if (shown->low == HUD_LOW) shown->weak = 1; else if (!shown->low) shown->weak = 0;
    if (shown->weak && out->quality > 2) out->quality = 2;
}

static void hud_withdraw(hud_out_t *o) {
    if (unlink(o->path) == 0 || errno == ENOENT) {
        if (o->map) { munmap(o->map, o->len); o->map = NULL; }
    }
}

int hud_publish(hud_out_t *o, const g3h_cache_t *c) {
    if (!c->main_valid) {
        const int u = unlink(o->path);
        if (u < 0 && errno != ENOENT) return -1;                 /* the next call tries again */
        if (o->map) { munmap(o->map, o->len); o->map = NULL; return 1; }
        return u == 0 ? 1 : 0;
    }
    tg_popup_hdr *m = o->map;
    if (m && m->x == c->main_x && m->y == c->main_y && m->w == c->main_w && m->h == c->main_h)
        return tg_popup_write_card(m, c->main_px, c->main_w, 1);
    /* a new place or size: a new file, complete before it is renamed into place */
    char tmp[300];
    snprintf(tmp, sizeof tmp, "%s.new", o->path);
    const size_t len = sizeof(tg_popup_hdr) + (size_t)c->main_w * (size_t)c->main_h * 4;
    const int fd = open(tmp, O_RDWR | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        if (o->map && !c->last_main.cvbs_ok) hud_withdraw(o);    /* NO SIG: do not leave stale bars */
        return -1;
    }
    /* blocks reserved, not a sparse file: a full run directory fails here, not as SIGBUS on a write to the map */
    m = posix_fallocate(fd, 0, (off_t)len) == 0 ? mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0) : MAP_FAILED;
    close(fd);
    if (m == MAP_FAILED) {
        unlink(tmp);
        if (o->map && !c->last_main.cvbs_ok) hud_withdraw(o);
        return -1;
    }
    *m = (tg_popup_hdr){ .magic = TG_POPUP_MAGIC, .x = c->main_x, .y = c->main_y, .w = c->main_w, .h = c->main_h };
    tg_popup_write_card(m, c->main_px, c->main_w, 1);
    if (rename(tmp, o->path) < 0) {
        munmap(m, len);
        unlink(tmp);
        if (o->map && !c->last_main.cvbs_ok) hud_withdraw(o);
        return -1;
    }
    if (o->map) munmap(o->map, o->len);
    o->map = m;
    o->len = len;
    return 1;
}

static struct {
    pthread_t th;
    int on, lock;
    int quit;                       /* an eventfd: a stop does not wait for the next look */
    hud_sample_fn sample;
    const char *config;
} R = { .quit = -1, .lock = -1 };

static uint32_t g_tone;                 /* atomic; 0: nothing changed */
uint32_t hud_tone(void) { return __atomic_load_n(&g_tone, __ATOMIC_RELAXED); }
void hud_tone_set(uint32_t packed) { __atomic_store_n(&g_tone, packed, __ATOMIC_RELAXED); }

static long mono_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (long)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

/* 200 ms; 1 at once when the HUD is to stop. What the adjuster sends meanwhile (tone: its socket, or -1) counts at once */
static int wait_quit(int *tone) {
    const long until = mono_ms() + 200;
    for (long left; (left = until - mono_ms()) > 0;) {
        struct pollfd p[2] = { { R.quit, POLLIN, 0 }, { *tone, POLLIN, 0 } };      /* a negative one is not looked at */
        const int r = poll(p, 2, (int)left);
        if (r < 0 && errno != EINTR) { usleep((useconds_t)left * 1000); return 0; }     /* never a wait that does not wait */
        if (r <= 0) continue;
        if (p[0].revents) return 1;
        uint32_t w;
        ssize_t n;
        for (int i = 0; p[1].revents & POLLIN && i < 64 && (n = recv(*tone, &w, sizeof w, MSG_DONTWAIT | MSG_TRUNC)) >= 0; i++)
            if (n == sizeof w && w >> 24 == TONE_MAGIC) hud_tone_set(w);
        if (p[1].revents & (POLLERR | POLLHUP | POLLNVAL)) { close(*tone); *tone = -1; }
    }
    return 0;
}
static g3h_cache_t g_cache;                         /* 0.9 MB */

static void run_path(char *out, size_t n, const char *name) {
    const char *root = getenv("TG_RUN_ROOT");
    snprintf(out, n, "%s/%s", root && *root ? root : TG_PATH_RUN, name);
}

static void *run(void *arg) {
    (void)arg;
    const struct sched_param sp = { 0 };            /* not the viewer's real-time priority: last in line */
    pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
    setpriority(PRIO_PROCESS, 0, 10);
    hud_out_t out = { .map = NULL };
    int tone = -1;
    run_path(out.path, sizeof out.path, TG_FILE_OVERLAY);
    /* The lock is what core.display shows the card for; it goes with this process, also when it crashes. Taken here,
     * not on the viewer's way, and tried again: core.display's look holds it shared for a moment every 20 ms, and a
     * viewer that is restarting may still hold it. */
    for (int warned = 0; flock(R.lock, LOCK_EX | LOCK_NB) < 0; warned = 1) {
        if (!warned) fprintf(stderr, "hud: the overlay is taken, trying again\n");
        if (wait_quit(&tone)) return NULL;
    }
    if ((tone = dgram_listen(TONE_SOCKET)) < 0) fprintf(stderr, "hud: no socket for the picture's settings: %s\n", strerror(errno));
    unlink(out.path);                               /* a previous writer's, e.g. after a crash; core.display drops it */
    analog_settings_t set;
    hud_shown_t shown = { 0 };
    hud_battery_t batt = HUD_BATTERY_NONE;
    for (unsigned tick = 0;; tick++) {
        if (tick % 5 == 0) settings_read(R.config, &set);   /* live, as Settings changes them */
        if (tick % 10 == 0) hud_battery_look(&batt, TG_PATH_BLACKBOX_LOG);
        hud_in_t in;
        g3h_params_t p;
        R.sample(&in);
        in.batt_pct = batt.pct;
        in.batt_charging = batt.charging;
        hud_params(&in, &set, &shown, &p);
        g3h_update_cache(&g_cache, &p);
        const int published = hud_publish(&out, &g_cache) >= 0;       /* else the card may still say --% */
        __atomic_store_n(&g_battery, published && g_cache.main_valid && batt.pct >= 0, __ATOMIC_RELAXED);
        if (wait_quit(&tone)) break;
    }
    g_cache.main_valid = 0;
    hud_publish(&out, &g_cache);                    /* the card goes with the picture */
    if (tone >= 0) { close(tone); dgram_unlink(TONE_SOCKET); }      /* before the lock goes: the next viewer's is not touched */
    return NULL;
}

void hud_start(hud_sample_fn sample, const char *config) {
    char lock[300];
    run_path(lock, sizeof lock, TG_FILE_OVERLAY_LOCK);
    R.lock = open(lock, O_RDWR | O_CREAT | O_CLOEXEC, 0644);   /* locked by the thread */
    if (R.lock < 0) {
        fprintf(stderr, "hud: no overlay (no run directory)\n");
        return;
    }
    R.sample = sample;
    R.config = config;
    R.quit = eventfd(0, EFD_CLOEXEC);
    R.on = R.quit >= 0 && pthread_create(&R.th, NULL, run, NULL) == 0;
    if (!R.on) hud_stop();                          /* no writer: no lock kept either */
}

void hud_stop(void) {
    if (R.on) {
        eventfd_write(R.quit, 1);
        pthread_join(R.th, NULL);
        R.on = 0;
    }
    if (R.quit >= 0) close(R.quit);
    if (R.lock >= 0) close(R.lock);
    R.quit = R.lock = -1;
}
