// SPDX-License-Identifier: AGPL-3.0-or-later
/* The UI side of power saving on a clock of its own: the goggles on a desk, Power save and Power off after at Off or a
 * time, Warning volume, the bench's nohold file. Only a whole, heard WARN with Power off after set may reach the power-off. */
#include <fcntl.h>
#include <math.h>
#include <stdarg.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "tg.h"

static int64_t g_now;
static int g_offs, g_off_rc;
static int fake_off(const tg_host *h)
{
    (void)h;
    g_offs++;
    return g_off_rc;
}
static char g_nohold[96] = "/nonexistent";

/* DJI's buzzer and proximity getters, as the test sets them */
static int g_buzzer = 1, g_plays, g_duty, g_play_rc, g_prox_on, g_prox_away;
static const char *g_wear_set = "1";
/* libapp_util's own gs_buzzer_playback and a BuzzerManager laid out as on 01.00.1600, when g_direct is set */
static int g_direct, g_direct_plays, g_direct_duty, g_direct_rc;
static const void *g_direct_ctx;
static const void *g_vtable[8];                 /* _ZTV21SoundWithBuzzerPolicy: the address point is 2 words in */
static struct { const void *vptr; char context[48]; } g_policy = { .vptr = &g_vtable[2] };
static _Alignas(8) char g_bm[512];              /* the BuzzerManager */
static int fake_direct(void *ctx, int hz, int duty, int ms)
{
    (void)hz;
    (void)ms;
    g_direct_plays++;
    g_direct_duty = duty;
    g_direct_ctx = ctx;
    return g_direct_rc;
}
static void *fake_au(const char *name)
{
    if (!g_direct) {
        return NULL;
    }
    if (!strcmp(name, "gs_buzzer_playback")) {
        return (void *)fake_direct;
    }
    if (!strcmp(name, "_ZTV21SoundWithBuzzerPolicy")) {
        return (void *)g_vtable;
    }
    return NULL;
}
#define POWER_WATCH_AU_SYM(name) fake_au(name)
static int g_mgr, g_no_playback;
static void *fake_instance(void) { return g_direct ? (void *)g_bm : (void *)&g_mgr; }
static int fake_play_back(void *mgr, int hz, int duty, int ms)
{
    (void)mgr;
    (void)hz;
    (void)ms;
    g_plays++;
    g_duty = duty;
    return g_play_rc;
}
static int g_prox_reads, g_prox_missing, g_prox_syms;
static int fake_prox_enabled(void)
{
    g_prox_reads++;
    return g_prox_on;
}
static int fake_prox_away(void) { return g_prox_away; }
static void *fake_sym(const char *name)
{
    if (g_prox_missing && !strncmp(name, "gls_sysmode_", 12)) {
        g_prox_syms++;
        return NULL;
    }
    if (!strcmp(name, "_ZN13BuzzerManager11getInstanceEv") && g_buzzer) {
        return (void *)fake_instance;
    }
    if (!strcmp(name, "_ZN13BuzzerManager8playBackEiii") && g_buzzer && !g_no_playback) {
        return (void *)fake_play_back;
    }
    if (!strcmp(name, "gls_sysmode_get_proximity_enabled")) {
        return (void *)fake_prox_enabled;
    }
    if (!strcmp(name, "gls_sysmode_get_proximity")) {
        return (void *)fake_prox_away;
    }
    return NULL;
}
#define POWER_WATCH_SYM(name) fake_sym(name)
static char g_dir[64];                  /* the analog dir and the run dir */
#define POWER_WATCH_RUN g_dir
static unsigned g_client = 0x1c00;      /* contract power.sysmode_client: 0 on the Goggles N3 */
#define POWER_WATCH_CLIENT g_client
#define POWER_WATCH_NOW() g_now
#define POWER_OFF(h) fake_off(h)
#define POWER_WATCH_NOHOLD g_nohold
#define POWER_WATCH_THREADS 0
#include "../power_watch.c"
#include "../idle.c"

static int g_busy, g_fly, g_rec;
int stock_ui_flying(void) { return g_fly; }
static const char *g_off_mid_round;     /* a Power off after that arrives once the round has read the old one */
static void set_mid_round(void);
int stock_ui_dji_busy(void)
{
    set_mid_round();
    return g_busy;
}
int record_active(void) { return g_rec; }

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static char g_log[1 << 20];
static size_t g_log_n;
static const char *g_park = "Off", *g_off = "Off";
static int g_vol = 50;

static void fake_log(char level, const char *component, const char *fmt, ...)
{
    (void)level;
    (void)component;
    va_list a;
    va_start(a, fmt);
    const int k = vsnprintf(g_log + g_log_n, sizeof g_log - g_log_n, fmt, a);
    va_end(a);
    if (k > 0 && g_log_n + (size_t)k + 1 < sizeof g_log) {
        g_log_n += (size_t)k;
        g_log[g_log_n++] = '\n';
        g_log[g_log_n] = 0;
    }
}

static const char *g_sound = "Wood", *g_sounds_all = "1";
static int g_sounds_vol = 10;
static int fake_cfg(const char *mod, const char *key, char *out, int outlen)
{
    const size_t n = (size_t)outlen;
    if (mod && !strcmp(mod, "sounds") && !strcmp(key, "sound")) {
        return snprintf(out, n, "%s", g_sound);
    }
    if (mod && !strcmp(mod, "sounds") && !strcmp(key, "all")) {
        return snprintf(out, n, "%s", g_sounds_all);
    }
    if (mod && !strcmp(mod, "sounds") && !strcmp(key, "volume")) {
        return snprintf(out, n, "%d", g_sounds_vol);
    }
    if (mod) {
        return -1;
    }
    if (!strcmp(key, "power_save")) {
        return snprintf(out, n, "%s", g_park);
    }
    if (!strcmp(key, "power_off")) {
        return snprintf(out, n, "%s", g_off);
    }
    if (!strcmp(key, "power_wear")) {
        return snprintf(out, n, "%s", g_wear_set);
    }
    if (!strcmp(key, "power_volume")) {
        return snprintf(out, n, "%d", g_vol);
    }
    return -1;
}

static void clear_log(void)
{
    g_log_n = 0;
    g_log[0] = 0;
}

static int count(const char *what)
{
    int n = 0;
    for (const char *p = strstr(g_log, what); p; p = strstr(p + 1, what)) {
        n++;
    }
    return n;
}

static int64_t g_t0;

#define NO_VIDEO "state=viewing\nlink=0\nvideo=0\n"
#define LOCKED "state=viewing\nlink=1\nvideo=1\n"
#define PARKED "state=parked\nlink=0\n"
static const char *g_status = NO_VIDEO;

static int requested(void)
{
    char p[128];
    snprintf(p, sizeof p, "%s/%s", g_dir, TG_POWER_REQUEST_FILE);
    return access(p, F_OK) == 0;
}

static float g_yaw;                     /* radians: a turn of the goggles on the desk */

static int g_stalled;                   /* the entry worker makes no round; the attitude thread goes on */

/* `seconds` more on a desk, 100 Hz attitude and a 250 ms round; a key at key_s (0: none) */
static void desk(double seconds, double key_s)
{
    const int64_t end = g_now + (int64_t)(seconds * 1000);
    while (g_now < end) {
        g_now += 10;
        const idle_sample s = { .t_ms = g_now, .q = { .w = cosf(g_yaw / 2), .z = sinf(g_yaw / 2) } };
        imu_seen(&s);
        if (key_s > 0 && g_now - g_t0 == (int64_t)(key_s * 1000)) {
            key_seen(g_now);
        }
        if (g_now % 250 == 0 && !g_stalled) {
            power_watch_step(1, g_status);
        }
    }
}

#define ON "10 min", "10 min"
#define OFF "Off", "Off"
#define PARK "10 min", "Off"

/* The settings as the goggles' menu would store them, and the loader's notice */
static void set(const char *park, const char *off)
{
    g_park = park;
    g_off = off;
    tg_mod_changed(TG_CHANGED_CONFIG);
}

static void set_mid_round(void)
{
    if (g_off_mid_round && W.on && W.played == 2 * warn_beeps(W.ms) && g_now - W.start >= W.ms) {
        set(g_park, g_off_mid_round);
        g_off_mid_round = NULL;
    }
}

static void volume(int v)
{
    g_vol = v;
    tg_mod_changed(TG_CHANGED_CONFIG);
}

static void begin(const char *park, const char *off)
{
    set(park, off);
    g_offs = 0;
    clear_log();
    power_watch_step(1, "");            /* the detector starts with the setting */
    g_t0 = g_now;
}

static void end(void)
{
    set(OFF);
    power_watch_step(0, "");
    g_now += 1000;
}

static void touch(const char *path)
{
    FILE *f = fopen(path, "w");
    if (f) {
        fclose(f);
    }
}

/* Both settings on and an input that is use all the while: past both times, no park and no power-off */
static void held(const char *what)
{
    begin(ON);
    desk(700, 0);
    CHECK(!requested() && g_offs == 0, "%s: in use", what);
    end();
}

/* Each input the detector's rules stand on, fed from where power_watch.c reads it */
static void inputs(void)
{
    char p[128];
    /* a picture with a lock: in use for 30 min, with proximity near or unknown */
    g_status = LOCKED;
    for (int near = 0; near < 2; near++) {
        g_prox_on = near;
        g_prox_away = 0;
        begin(ON);
        desk(1800, 0);
        CHECK(count("power: still") == 0 && !requested() && g_offs == 0, "a lock, proximity %s: active",
              near ? "near" : "unknown");
        end();
    }
    g_status = NO_VIDEO;

    /* the proximity getters: off is unknown whatever it says, on maps away and near */
    g_prox_on = 0;
    g_prox_away = 1;
    begin(PARK);
    desk(130, 0);
    CHECK(count("proximity unknown") >= 1 && count("proximity away") == 0, "a sensor that is off says nothing");
    end();
    g_prox_on = 1;
    begin(PARK);
    desk(130, 0);
    CHECK(count("proximity away") >= 1 || !TG_CAPS_PROXIMITY, "away read as away");
    end();
    g_prox_away = 0;
    begin(PARK);
    desk(130, 0);
    if (TG_CAPS_PROXIMITY) CHECK(count("power: idle (") == 0 && count("proximity near") >= 1, "near: worn, never IDLE");
    else CHECK(count("proximity near") == 0 && count("proximity unknown") >= 1, "no sensor: what DJI's getter says does not count");
    end();
    g_prox_on = 0;

    /* each hold, recording and flying stop the park */
    snprintf(p, sizeof p, "%s/display", g_dir);
    mkdir(p, 0755);
    snprintf(p, sizeof p, "%s/%s", g_dir, TG_FILE_UI_BUSY);
    touch(p);
    held("the UI busy");
    unlink(p);
    snprintf(p, sizeof p, "%s/%s", g_dir, TG_FILE_POPUP_LOCK);
    const int fd = open(p, O_RDWR | O_CREAT, 0644);
    flock(fd, LOCK_EX);
    held("a popup open");
    close(fd);
    g_rec = 1;
    held("recording");
    g_rec = 0;
    g_fly = 1;
    begin(ON);
    desk(700, 0);
    CHECK(!requested() && g_offs == 0 && count("power: still") == 0, "flying: active");
    end();
    g_fly = 0;

    /* while parked, a move and proximity near each take the request back */
    g_status = PARKED;
    begin("1 min", "Off");
    desk(62, 0);
    CHECK(requested(), "parked after 1 min");
    g_yaw = 0.2F;
    desk(1, 0);
    CHECK(!requested(), "a move ends the park");
    desk(62, 0);
    CHECK(requested(), "parked again 1 min after the move");
    g_prox_on = 1;
    desk(1, 0);
    CHECK(requested() == !TG_CAPS_PROXIMITY, "proximity near ends the park, where there is a sensor");
    g_prox_on = 0;
    g_yaw = 0;
    end();
    g_status = NO_VIDEO;

    /* Off with analog on: no proximity read; a dead key reader counts as use */
    g_prox_reads = 0;
    begin(OFF);
    desk(60, 0);
    CHECK(g_prox_reads == 0 && !g_detecting && !g_keys_on && count("idle detector on") == 0, "Off: no detector, no proximity read (%d)",
          g_prox_reads);
    end();
    g_keys_dead = 1;
    held("no key reader");
    g_keys_dead = 0;

    /* analog off: no detector whatever the setting */
    set(ON);
    clear_log();
    power_watch_step(0, "");
    CHECK(count("idle detector on") == 0, "analog off: the setting does not start the detector");
    set(OFF);
}

/* Each setting drives its tier; the volume is ours */
static void settings(void)
{
    static const struct { const char *park; int at; } P[] = { { "1 min", 60 }, { "5 min", 300 }, { "10 min", 600 } };
    for (size_t i = 0; i < sizeof P / sizeof P[0]; i++) {
        begin(P[i].park, "Off");
        desk(P[i].at - 1, 0);
        CHECK(!requested(), "park %s: none before %d s", P[i].park, P[i].at);
        desk(3, 0);
        CHECK(requested(), "park %s: at %d s", P[i].park, P[i].at);
        end();
    }
    static const struct { const char *off; int at; } O[] = { { "5 min", 300 }, { "15 min", 900 }, { "30 min", 1800 } };
    for (size_t i = 0; i < sizeof O / sizeof O[0]; i++) {
        begin("Off", O[i].off);
        desk(O[i].at - 1, 0);
        CHECK(g_offs == 0, "off %s: nothing before %d s", O[i].off, O[i].at);
        desk(3, 0);
        CHECK(g_offs == 1, "off %s: off at %d s (offs %d)", O[i].off, O[i].at, g_offs);
        end();
    }
    /* the time counts from the last use: a key at 570 s puts the park at 1170 s; STILL comes at half the time */
    begin("10 min", "Off");
    desk(1169, 570);
    CHECK(!requested(), "10 min, a key at 570 s: no park before 1170 s");
    desk(2, 0);
    CHECK(requested(), "10 min, a key at 570 s: the park at 1170 s");
    end();
    begin("1 min", "Off");
    desk(29, 0);
    CHECK(count("power: still") == 0, "1 min: no STILL before 30 s");
    desk(2, 0);
    CHECK(count("power: still") == 1, "1 min: STILL at 30 s");
    /* setting it Off takes the request back */
    desk(40, 0);
    CHECK(requested(), "1 min: parked");
    set(OFF);
    power_watch_step(1, g_status);
    CHECK(!requested(), "Off: the request is gone");
    end();

    /* never before the park and a whole warning after it */
    begin("10 min", "5 min");
    desk(659, 0);
    CHECK(g_offs == 0 && requested(), "park 10, off 5: parked, not yet off");
    desk(2, 0);
    CHECK(g_offs == 1, "park 10, off 5: off at 11 min (offs %d)", g_offs);
    end();

    /* Warning volume through BuzzerManager::playBack: DJI's click (duty 8) at 100 % */
    volume(100);
    CHECK(g_duty == 8 && count("Warning volume 100 %, one click as a preview") == 1, "a new volume: one click at duty 8, got %d", g_duty);
    const int plays = g_plays;
    set(OFF);
    CHECK(g_plays == plays, "the same volume: no preview");
    volume(50);
    CHECK(g_duty == 4, "50 %%: duty 4, got %d", g_duty);
    volume(0);
    CHECK(count("Warning volume 0 %, no preview: Warning volume 0") == 1, "volume 0: no preview");
    g_plays = 0;
    begin(ON);
    desk(700, 0);
    CHECK(g_offs == 0 && g_plays == 0 && count("the warning was not heard whole (Warning volume 0)") == 1, "volume 0: silent, no power-off (offs %d)",
          g_offs);
    end();
    /* volume 0 in the middle of the warning: the rest is silent, and nothing is switched off */
    volume(50);
    begin(ON);
    desk(605, 0);
    volume(0);
    desk(100, 0);
    CHECK(g_offs == 0 && count("not heard whole (Warning volume 0)") == 1, "volume 0 within the warning: no power-off (offs %d)", g_offs);
    end();

    /* and after its last click, at 58.25 s of 60 */
    volume(50);
    begin("Off", "10 min");
    desk(599, 0);
    CHECK(count("click 2 silent") == 0 && count("beep 10/10 click 2") == 1, "every click has played");
    volume(0);
    desk(2, 0);
    CHECK(g_offs == 0 && count("not heard whole (Warning volume 0)") == 1, "volume 0 after the last click: no power-off (offs %d)", g_offs);
    end();
    /* a setting that changes within the warning ends it */
    volume(50);
    begin(ON);
    desk(605, 0);
    const int before = g_plays;
    set("10 min", "15 min");
    desk(30, 0);
    CHECK(count("warning ended: the setting changed") == 1 && g_plays == before, "a new setting ends the warning (%d clicks after)",
          g_plays - before);
    end();
}

/* Wear sensor off: a covered sensor (near) no longer keeps a desk awake, the sensor is not read, and a lock still does */
static void wear_ignored(void)
{
    g_prox_on = 1;
    g_prox_away = 0;
    begin(PARK);
    desk(900, 0);
    CHECK(!requested(), "a covered sensor, used: worn, no park");
    end();
    g_wear_set = "0";
    clear_log();
    tg_mod_changed(TG_CHANGED_CONFIG);
    CHECK(count("Wear sensor ignored") == 1, "the switch is said once");
    g_prox_reads = 0;
    begin(PARK);
    desk(599, 0);
    CHECK(!requested(), "ignored: no park before its time");
    desk(3, 0);
    CHECK(requested() && g_prox_reads == 0, "ignored: parked at 10 min, no read (%d)",
          g_prox_reads);
    end();
    g_status = LOCKED;
    g_prox_away = 1;                    /* it would say off the face: ignored, the lock keeps the picture */
    begin(PARK);
    desk(1500, 0);
    CHECK(!requested(), "ignored: a lock is never parked");
    end();
    g_status = NO_VIDEO;
    g_wear_set = "1";
    g_prox_on = 0;
    g_prox_away = 0;
    set("Off", "Off");
}

/* Getters missing from the UI: looked for a few times, not every 4 s for good. Last: they stay unresolved after it. */
static void missing_getters(void)
{
    g_prox_missing = 1;
    X.away = NULL;
    X.enabled = NULL;
    begin(PARK);
    desk(600, 0);
    CHECK((g_prox_syms > 0) == TG_CAPS_PROXIMITY && g_prox_syms <= SYM_TRIES, "a few lookups, got %d", g_prox_syms);
    end();
    g_prox_missing = 0;
}

/* libapp_util's own gs_buzzer_playback past the Sounds mod: its context, a mute byte or a refused note that is a
 * warning not heard, a policy that is not the known one, and neither the Sounds mod's volume nor its Off */
static void direct(void)
{
    g_direct = 1;
    B.looked = 0;
    B.said = 0;
    clear_log();
    *(const void **)(g_bm + TG_POWER_BUZZER_POLICY) = &g_policy;
    g_sound = "Off";
    g_sounds_vol = 10;
    volume(50);
    g_plays = 0;
    volume(100);
    CHECK(g_direct_plays == 1 && g_plays == 0 && g_direct_duty == 8 && g_direct_ctx == (char *)&g_policy + TG_POWER_BUZZER_CONTEXT,
          "the preview goes to libapp_util's gs_buzzer_playback with the policy's context, duty 8 (%d, %d)", g_direct_plays, g_direct_duty);
    volume(200);
    CHECK(count("power: notes go through gs_buzzer_playback") == 1 && count("notes go through") == 1, "the path is said once");
    CHECK(g_direct_duty == 17, "200 %%: duty 17, whatever the Sounds mod's volume, got %d", g_direct_duty);
    g_direct_plays = 0;
    begin("Off", "5 min");
    desk(310, 0);
    CHECK(g_offs == 1 && g_direct_plays == 20, "the Sounds mod Off and at 10 %%: the warning plays and switches off (offs %d, %d)", g_offs,
          g_direct_plays);
    end();
    g_bm[TG_POWER_BUZZER_MUTE] = 1;
    g_direct_plays = 0;
    begin("Off", "5 min");
    desk(310, 0);
    CHECK(g_offs == 0 && g_direct_plays == 0 && g_plays == 0 && count("not heard whole (the buzzer is muted)") == 1,
          "a muted buzzer: nothing played, no power-off (offs %d)", g_offs);
    end();
    g_bm[TG_POWER_BUZZER_MUTE] = 0;
    g_direct_rc = -1001;                /* its answer to a value it does not take */
    begin("Off", "5 min");
    desk(310, 0);
    CHECK(g_offs == 0 && g_direct_plays == 20 && g_plays == 0 && count("not heard whole (the buzzer refused the note)") == 1,
          "every note refused: no power-off (offs %d, %d)", g_offs, g_direct_plays);
    end();
    g_direct_rc = 0;
    B.said = 0;
    g_policy.vptr = &g_vtable[1];
    g_sound = "Wood";
    g_direct_plays = 0;
    volume(150);
    CHECK(count("power: notes go through BuzzerManager::playBack") == 1, "the fallback is said");
    CHECK(g_direct_plays == 0 && g_plays == 1, "another policy: BuzzerManager::playBack instead (%d, %d)", g_direct_plays, g_plays);
    g_play_rc = -1001;
    begin("Off", "5 min");
    desk(310, 0);
    CHECK(g_offs == 0 && count("not heard whole (the buzzer refused the note)") == 1, "playBack refuses: no power-off (offs %d)", g_offs);
    end();
    g_play_rc = 0;
    g_policy.vptr = &g_vtable[2];
    g_direct = 0;
    g_no_playback = 1;                  /* a BuzzerManager without playBack: nothing called */
    B.looked = 0;
    volume(50);
    CHECK(count("Warning volume 50 %, no preview: no BuzzerManager") == 1, "no playBack: no preview");
    g_no_playback = 0;
    B.looked = 0;
}

static void stall(double seconds)
{
    g_stalled = 1;
    desk(seconds, 0);
    g_stalled = 0;
}

/* The entry worker stalls within the warning: a click a round late still counts, one that never came does not */
static void late_worker(void)
{
    begin("Off", "5 min");
    desk(250, 0);                       /* 10 s into the warning: a beep's first click */
    stall(1);                           /* its second one comes late */
    desk(60, 0);
    CHECK(g_offs == 1 && count("power: warning beep ") == 20, "a short stall: every click, and off (offs %d)", g_offs);
    end();
    begin("Off", "5 min");
    desk(296.5, 0);
    stall(5);                           /* until after its end: the last beep never sounds */
    desk(10, 0);
    CHECK(g_offs == 0 && count("not heard whole (clicks missing)") == 1, "a stall over the last beep: no power-off (offs %d, clicks %d)",
          g_offs, count("power: warning beep "));
    end();
    begin("Off", "5 min");
    desk(298.1, 0);
    stall(3);                           /* only the last beep's second click is lost */
    desk(10, 0);
    CHECK(g_offs == 0 && count("power: warning beep ") == 19, "one click missing: no power-off (offs %d, clicks %d)", g_offs,
          count("power: warning beep "));
    end();
}

/* 25 days without use end the detector's INT_MAX wait: Off still switches nothing off, a whole warning before or not */
static void off_for_weeks(void)
{
    begin("Off", "5 min");
    desk(310, 0);
    CHECK(g_offs == 1, "a whole warning, and off");
    g_offs = 0;
    set("1 min", "Off");
    desk(120, 0);
    clear_log();
    pthread_mutex_lock(&g_mu);
    g_idle.last_use -= INT_MAX;
    g_idle.last_lock -= INT_MAX;
    pthread_mutex_unlock(&g_mu);
    desk(70, 0);
    CHECK(g_offs == 0 && count("power: deep (") == 1, "Power off after Off: never (offs %d)", g_offs);
    end();
}

/* Off set while the round that ends the warning runs: that round does not switch off either */
static void off_in_the_last_round(void)
{
    begin("Off", "5 min");
    g_off_mid_round = "Off";
    desk(310, 0);
    CHECK(!g_off_mid_round && count("power: warning ran out") == 1, "Off came within the last round");
    CHECK(g_offs == 0, "Off in the last round: no power-off (offs %d)", g_offs);
    end();
}

/* A request left by a UI that died, which the start cannot remove: gone once it can be, and a later one by hand stays */
static void leftover_request(void)
{
    const tg_host *host = H;
    char dir[96], inside[128];
    snprintf(dir, sizeof dir, "%s/%s", g_dir, TG_POWER_REQUEST_FILE);
    snprintf(inside, sizeof inside, "%s/x", dir);
    mkdir(dir, 0700);                   /* unlink refuses a directory */
    touch(inside);
    set(OFF);
    power_watch_start(host, g_dir);
    power_watch_step(1, NO_VIDEO);
    CHECK(requested(), "still there");
    unlink(inside);
    rmdir(dir);
    touch(dir);
    power_watch_step(1, NO_VIDEO);
    CHECK(!requested(), "the next round removes it");
    touch(dir);
    power_watch_step(1, NO_VIDEO);
    CHECK(requested(), "both Off: a request by hand stays");
    unlink(dir);
}

/* A request file that cannot be removed: asked again every round, said once, and gone once it can be */
static void stuck_request(void)
{
    char want[sizeof g_want];
    begin("1 min", "Off");
    desk(62, 0);
    CHECK(requested(), "parked");
    snprintf(want, sizeof want, "%s", g_want);
    snprintf(g_want, sizeof g_want, "%s", g_dir);       /* unlink refuses a directory */
    key_seen(g_now);
    desk(2, 0);
    char failed[96];
    snprintf(failed, sizeof failed, "power: %s: ", g_dir);
    CHECK(requested() && count(failed) == 1 && count("asks the service for nothing") == 0, "the removal failed: said once, and not as done");
    snprintf(g_want, sizeof g_want, "%s", want);
    desk(1, 0);
    CHECK(!requested(), "the next round removes it");
    desk(62, 0);
    unlink(g_want);                     /* by hand: nothing left to remove */
    key_seen(g_now);
    desk(1, 0);
    CHECK(count("asks the service for nothing") == 2, "a request file that is gone already is no failure");
    end();
}

/* The nohold file ignores DJI's own busy reasons only */
static void bench(void)
{
    g_busy = 1;
    g_plays = 0;
    touch(g_nohold);
    begin(ON);
    desk(599, 0);
    CHECK(!requested() && count("DJI's own busy reasons ignored") == 1, "nohold: said once, no park yet");
    desk(70, 0);
    CHECK(requested() && g_offs == 1 && g_plays == 20, "nohold: park, warning, power-off (offs %d)", g_offs);
    end();
    g_rec = 1;
    held("nohold, a recording");
    g_rec = 0;
    unlink(g_nohold);
    begin(ON);
    desk(700, 0);
    CHECK(!requested() && g_offs == 0 && count("DJI's own busy reasons count again") == 1,
          "nohold removed: DJI busy holds again");
    end();
    g_busy = 0;
}

int main(void)
{
    static const tg_host host = { .mod_id = "analog", .log = fake_log, .cfg_get = fake_cfg };
    g_now = 1000000;
    snprintf(g_dir, sizeof g_dir, "/tmp/tg-power-watch-XXXXXX");
    if (!mkdtemp(g_dir)) {
        return 1;
    }
    char stale[128];
    snprintf(stale, sizeof stale, "%s/%s", g_dir, TG_POWER_REQUEST_FILE);
    touch(stale);
    tg_mod_changed(TG_CHANGED_CONFIG);
    CHECK(!B.looked, "a notice before the start (never on an unknown build) does not look for the buzzer");
    power_watch_start(&host, g_dir);
    CHECK(!requested(), "a request a dead UI left is gone at the start");
    CHECK(g_plays == 0 && count("preview") == 0, "no preview click at the start");
    inputs();

    /* IDLE, and with it the park, 10 min after the start (which counts as a use and a lock); a key takes it back */
    begin(ON);
    desk(599, 0);
    CHECK(!requested() && count("power: idle (") == 0, "On: no IDLE and no park before 600 s");
    desk(2, 0);
    CHECK(requested() && count("power: idle (") == 1, "On: IDLE asks the service for the park at 600 s");
    g_status = PARKED;
    desk(10, 610);
    CHECK(!requested(), "a key takes the request back");
    g_status = NO_VIDEO;
    end();
    /* a power-off that was refused is not warned for and asked again in the next idle period */
    g_off_rc = -1;
    g_plays = 0;
    begin(ON);
    desk(700, 0);
    CHECK(g_offs == 1 && g_plays == 20, "the first power-off asked, after a played warning (offs %d)", g_offs);
    desk(800, 701);
    CHECK(g_offs == 1 && g_plays == 20 && count("no warning: the last power-off was refused") == 1,
          "refused: no second warning, no second ask (offs %d, plays %d)", g_offs, g_plays);
    end();
    g_off_rc = 0;

    /* no sysmode client known (Goggles N3): nothing starts */
    g_client = 0;
    g_offs = 0;
    clear_log();
    g_prox_reads = 0;
    power_watch_start(&host, g_dir);
    set(ON);
    power_watch_step(1, "");
    desk(700, 0);
    CHECK(!requested() && g_offs == 0 && g_prox_reads == 0 && count("do nothing on these goggles") == 1 && count("idle detector") == 0,
          "client 0: nothing (offs %d)", g_offs);
    g_client = 0x1c00;
    power_watch_start(&host, g_dir);
    end();

    /* a warning nobody can hear switches nothing off: no buzzer, or the Sounds mod Off */
    g_buzzer = 0;
    B.looked = 0;
    B.play_back = NULL;
    B.instance = NULL;
    begin(ON);
    desk(700, 0);
    CHECK(g_offs == 0 && count("no power-off: the warning was not heard whole (no BuzzerManager)") == 1, "no buzzer: refused (offs %d)", g_offs);
    end();
    g_buzzer = 1;
    B.looked = 0;                       /* looked up once a UI, as a new UI would */
    g_sound = "Off";
    begin(ON);
    desk(700, 0);
    CHECK(g_offs == 0 && count("the warning was not heard whole (the Sounds mod is Off)") == 1, "Sounds Off: refused (offs %d)", g_offs);
    end();
    g_sound = "Wood";

    /* a warning that was not heard skips only its own power-off: heard again, the next idle period switches off */
    for (int k = 0; k < 2; k++) {
        g_vol = k == 0 ? 0 : 50;
        g_sound = k == 1 ? "Off" : "Wood";
        begin("Off", "5 min");
        desk(310, 0);
        CHECK(g_offs == 0 && count("not heard whole") == 1, "%s: no power-off (offs %d)", k == 0 ? "volume 0" : "Sounds Off", g_offs);
        g_vol = 50;
        g_sound = "Wood";
        tg_mod_changed(TG_CHANGED_CONFIG);
        key_seen(g_now);
        g_plays = 0;
        desk(310, 0);
        CHECK(g_offs == 1 && g_plays == 20, "%s, then heard: the next warning switches off (offs %d, plays %d)",
              k == 0 ? "volume 0" : "Sounds Off", g_offs, g_plays);
        end();
    }
    g_plays = 0;

    /* a lock lost at 300 s, a recording or DJI busy that ends at 300 s: the park 600 s after the end */
    static const char *const ENDS[] = { "a lock", "a recording", "DJI busy" };
    for (int k = 0; k < 3; k++) {
        begin(ON);
        if (k == 0) {
            g_status = LOCKED;
            g_prox_on = 1;              /* off the face: the lock alone keeps them from IDLE */
            g_prox_away = 1;
        }
        g_rec = k == 1;
        g_busy = k == 2;
        desk(300, 0);
        g_status = NO_VIDEO;
        g_rec = 0;
        g_busy = 0;
        desk(598, 0);
        g_prox_on = 0;
        g_prox_away = 0;
        CHECK(!requested(), "%s ending at 300 s: no park before 900 s", ENDS[k]);
        desk(4, 0);
        CHECK(requested(), "%s ending at 300 s: the park at 900 s", ENDS[k]);
        end();
    }

    /* DJI busy for a reason of its own (a PC on USB): in use, never parked, never switched off */
    g_busy = 1;
    begin(ON);
    desk(1500, 0);
    CHECK(!requested() && g_offs == 0 && count("warning started") == 0,
          "DJI busy: no park, no warning, no power-off (offs %d)", g_offs);
    g_busy = 0;
    end();

    /* Power off after alone: no park, the warning in its last minute */
    g_plays = 0;
    begin("Off", "10 min");
    desk(539, 0);
    CHECK(count("warning started") == 0, "off 10 min: no warning before 9 min");
    desk(2, 0);
    CHECK(count("warning started") == 1, "off 10 min: the warning at 9 min");
    desk(57, 0);
    CHECK(g_offs == 0, "off 10 min: no power-off before 10 min");
    desk(3, 0);
    CHECK(g_offs == 1 && g_plays == 20 && !requested(), "off 10 min: off at 10 min, no park (offs %d)", g_offs);
    end();

    g_plays = 0;
    begin(ON);
    desk(659, 0);
    CHECK(g_offs == 0 && count("warning started") == 1, "On: a warning, no power-off before it is whole (offs %d)", g_offs);
    CHECK(count("power: warning beep ") == 20 && g_plays == 20, "ten beeps of two clicks, played, got %d %d", count("power: warning beep "),
          g_plays);
    desk(2, 0);
    CHECK(g_offs == 1 && count("switching the goggles off") == 1, "On: the warning ran out, one power-off, got %d", g_offs);
    desk(300, 0);
    CHECK(g_offs == 1, "and only one");
    if (getenv("POWER_WATCH_LOG")) {
        fputs(g_log, stdout);
    }
    end();

    /* Power save alone: the park, never a warning or a power-off */
    begin(PARK);
    desk(1900, 0);
    CHECK(requested() && g_offs == 0 && count("warning") == 0, "park only: parked, no warning (offs %d)",
          g_offs);
    end();
    settings();

    begin(ON);
    desk(700, 630);
    CHECK(g_offs == 0 && count("warning cancelled") >= 1, "On: a key in the warning cancels it, no power-off (offs %d)", g_offs);
    end();

    begin(OFF);
    desk(700, 0);
    CHECK(g_offs == 0 && count("warning") == 0, "Off: nothing");
    end();

    snprintf(g_nohold, sizeof g_nohold, "%s/nohold", g_dir);
    bench();
    direct();
    late_worker();
    off_for_weeks();
    off_in_the_last_round();
    leftover_request();
    stuck_request();
    wear_ignored();
    missing_getters();

    char c[96];
    snprintf(c, sizeof c, "rm -rf %s", g_dir);
    if (system(c) != 0) {
        g_fail++;
    }
    printf("%s: %d checks, %d failed\n", g_fail ? "FAIL" : "ok", g_checks, g_fail);
    return g_fail != 0;
}
