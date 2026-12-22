// SPDX-License-Identifier: AGPL-3.0-or-later
/* The UI side of power saving on a clock of its own: the goggles on a desk, Power save at Off or a time, the test
 * nohold file. */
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
static char g_nohold[96] = "/nonexistent";

/* DJI's proximity getters, as the test sets them */
static int g_prox_on, g_prox_away;
static int g_prox_reads, g_syms, g_prox_missing, g_prox_syms;
static int fake_prox_enabled(void)
{
    g_prox_reads++;
    return g_prox_on;
}
static int fake_prox_away(void) { return g_prox_away; }
static void *fake_sym(const char *name)
{
    g_syms++;
    if (g_prox_missing && !strncmp(name, "gls_sysmode_", 12)) {
        g_prox_syms++;
        return NULL;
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
#define TG_ANALOG_TEST 1
#define POWER_WATCH_NOW() g_now
#define POWER_WATCH_NOHOLD g_nohold
#define POWER_WATCH_THREADS 0
#include "../power_watch.c"
#include "../idle.c"

static int g_busy, g_fly, g_rec;
int stock_ui_flying(void) { return g_fly; }
int stock_ui_dji_busy(void) { return g_busy; }
int record_runs(void) { return g_rec; }

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static char g_log[1 << 20];
static size_t g_log_n;
static const char *g_park = "Off";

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

static int fake_cfg(const char *mod, const char *key, char *out, int outlen)
{
    if (!mod && !strcmp(key, "power_save")) {
        return snprintf(out, (size_t)outlen, "%s", g_park);
    }
    return -1;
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

static char g_status[64] = "state=viewing\nlink=0\nvideo=0\n";

static int requested(void)
{
    char p[128];
    snprintf(p, sizeof p, "%s/%s", g_dir, TG_POWER_REQUEST_FILE);
    return access(p, F_OK) == 0;
}

static float g_yaw;                     /* radians: a turn of the goggles on the desk */

/* `seconds` more on a desk, 100 Hz attitude and a 250 ms round; a key at key_s (0: none) */
static void desk(double seconds, double key_s)
{
    const int64_t end = g_now + (int64_t)(seconds * 1000);
    while (g_now < end) {
        g_now += 10;
        const idle_sample s = { .t_ms = g_now, .q = { .w = cosf(g_yaw / 2), .z = sinf(g_yaw / 2) } };
        power_watch_test_imu(&s);
        if (key_s > 0 && g_now - g_t0 == (int64_t)(key_s * 1000)) {
            power_watch_test_key(g_now);
        }
        if (g_now % 250 == 0) {
            power_watch_step(1, g_status);
        }
    }
}

/* The setting as the goggles' menu would store it, and the loader's notice */
static void set(const char *park)
{
    g_park = park;
    tg_mod_changed(TG_CHANGED_CONFIG);
}

static void begin(const char *park)
{
    set(park);
    g_log_n = 0;
    g_log[0] = 0;
    power_watch_step(1, "");            /* the detector starts with the setting */
    g_t0 = g_now;
}

static void end(void)
{
    set("Off");
    power_watch_step(0, "");
    g_now += 1000;
}

/* Each input the detector's rules stand on, fed from where power_watch.c reads it */
static void inputs(void)
{
    char p[128];
    /* a picture with a lock: in use for 30 min, with proximity near or unknown */
    snprintf(g_status, sizeof g_status, "state=viewing\nlink=1\nvideo=1\n");
    for (int near = 0; near < 2; near++) {
        g_prox_on = near;
        g_prox_away = 0;
        begin("10 min");
        desk(1800, 0);
        CHECK(count("power: still") == 0 && !requested(), "a lock, proximity %s: active", near ? "near" : "unknown");
        end();
    }
    snprintf(g_status, sizeof g_status, "state=viewing\nlink=0\nvideo=0\n");

    /* the proximity getters: off is unknown whatever it says, on maps away and near */
    g_prox_on = 0;
    g_prox_away = 1;
    begin("10 min");
    desk(130, 0);
    CHECK(count("proximity unknown") >= 1 && count("proximity away") == 0, "a sensor that is off says nothing");
    end();
    g_prox_on = 1;
    begin("10 min");
    desk(130, 0);
    CHECK(count("proximity away") >= 1, "away read as away");
    end();
    g_prox_away = 0;
    begin("10 min");
    desk(130, 0);
    CHECK(count("power: idle (") == 0 && count("proximity near") >= 1, "near: worn, never IDLE");
    end();
    g_prox_on = 0;

    /* each hold, recording and flying stop the park */
    snprintf(p, sizeof p, "%s/display", g_dir);
    mkdir(p, 0755);
    snprintf(p, sizeof p, "%s/%s", g_dir, TG_FILE_UI_BUSY);
    FILE *f = fopen(p, "w");
    if (f) {
        fclose(f);
    }
    begin("10 min");
    desk(700, 0);
    CHECK(!requested(), "the UI busy: held");
    end();
    unlink(p);
    snprintf(p, sizeof p, "%s/%s", g_dir, TG_FILE_POPUP_LOCK);
    const int fd = open(p, O_RDWR | O_CREAT, 0644);
    flock(fd, LOCK_EX);
    begin("10 min");
    desk(700, 0);
    CHECK(!requested(), "a popup open: held");
    end();
    close(fd);
    g_rec = 1;
    begin("10 min");
    desk(700, 0);
    CHECK(!requested(), "recording: held");
    end();
    g_rec = 0;
    g_fly = 1;
    begin("10 min");
    desk(700, 0);
    CHECK(!requested() && count("power: still") == 0, "flying: active");
    end();
    g_fly = 0;

    /* while parked, a move and proximity near each take the request back */
    snprintf(g_status, sizeof g_status, "state=parked\nlink=0\n");
    begin("1 min");
    desk(62, 0);
    CHECK(requested(), "parked after 1 min");
    g_yaw = 0.2F;
    desk(1, 0);
    CHECK(!requested(), "a move ends the park");
    desk(62, 0);
    CHECK(requested(), "parked again 1 min after the move");
    g_prox_on = 1;
    desk(1, 0);
    CHECK(!requested(), "proximity near ends the park");
    g_prox_on = 0;
    g_yaw = 0;
    end();
    snprintf(g_status, sizeof g_status, "state=viewing\nlink=0\nvideo=0\n");

    /* Off with analog on: no proximity read; a dead key reader counts as use */
    g_prox_reads = 0;
    begin("Off");
    desk(60, 0);
    CHECK(g_prox_reads == 0 && !g_detecting && !g_keys_on && count("idle detector on") == 0, "Off: no detector, no proximity read (%d)",
          g_prox_reads);
    end();
    g_keys_dead = 1;
    begin("10 min");
    desk(700, 0);
    CHECK(!requested(), "no key reader: in use");
    end();
    g_keys_dead = 0;

    /* analog off: no detector whatever the setting */
    set("10 min");
    g_log_n = 0;
    g_log[0] = 0;
    power_watch_step(0, "");
    CHECK(count("idle detector on") == 0, "analog off: the setting does not start the detector");
    set("Off");
}

/* Each choice is its own time */
static void settings(void)
{
    static const struct { const char *park; int at; } P[] = { { "1 min", 60 }, { "5 min", 300 }, { "10 min", 600 } };
    for (size_t i = 0; i < sizeof P / sizeof P[0]; i++) {
        begin(P[i].park);
        desk(P[i].at - 1, 0);
        CHECK(!requested(), "park %s: none before %d s", P[i].park, P[i].at);
        desk(3, 0);
        CHECK(requested(), "park %s: at %d s", P[i].park, P[i].at);
        end();
    }
    /* the time counts from the last use: a key at 570 s puts the park at 1170 s; STILL comes at half the time */
    begin("10 min");
    desk(1169, 570);
    CHECK(!requested(), "10 min, a key at 570 s: no park before 1170 s");
    desk(2, 0);
    CHECK(requested(), "10 min, a key at 570 s: the park at 1170 s");
    end();
    begin("1 min");
    desk(29, 0);
    CHECK(count("power: still") == 0, "1 min: no STILL before 30 s");
    desk(2, 0);
    CHECK(count("power: still") == 1, "1 min: STILL at 30 s");
    /* setting it Off takes the request back */
    desk(40, 0);
    CHECK(requested(), "1 min: parked");
    set("Off");
    power_watch_step(1, g_status);
    CHECK(!requested(), "Off: the request is gone");
    end();
}

/* Getters missing from the UI: looked for a few times, not every 4 s for good. Last: they stay unresolved after it. */
static void missing_getters(void)
{
    g_prox_missing = 1;
    X.away = NULL;
    X.enabled = NULL;
    begin("10 min");
    desk(600, 0);
    CHECK(g_prox_syms > 0 && g_prox_syms <= SYM_TRIES, "a few lookups, got %d", g_prox_syms);
    end();
    g_prox_missing = 0;
}

static void nohold(int on)
{
    if (!on) {
        unlink(g_nohold);
        return;
    }
    FILE *f = fopen(g_nohold, "w");
    if (f) {
        fclose(f);
    }
}

/* The nohold file ignores DJI's own busy reasons only */
static void bench(void)
{
    g_busy = 1;
    nohold(1);
    begin("10 min");
    desk(599, 0);
    CHECK(!requested() && count("DJI's own busy reasons ignored") == 1, "nohold: said once, no park yet");
    desk(3, 0);
    CHECK(requested(), "nohold: parked");
    end();
    g_rec = 1;
    begin("10 min");
    desk(700, 0);
    CHECK(!requested(), "nohold: a recording still holds");
    end();
    g_rec = 0;
    nohold(0);
    begin("10 min");
    desk(700, 0);
    CHECK(!requested() && count("DJI's own busy reasons count again") == 1, "nohold removed: DJI busy holds again");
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
    FILE *sf = fopen(stale, "w");
    if (sf) {
        fputs("park ddr\n", sf);
        fclose(sf);
    }
    power_watch_start(&host, g_dir);
    CHECK(!requested(), "a request a dead UI left is gone at the start");
    inputs();

    /* IDLE, and with it the park, 10 min after the start (which counts as a use and a lock); a key takes it back */
    begin("10 min");
    desk(599, 0);
    CHECK(!requested() && count("power: idle (") == 0, "no IDLE and no park before 600 s");
    desk(2, 0);
    CHECK(requested() && count("power: idle (") == 1, "IDLE asks the service for the park at 600 s");
    snprintf(g_status, sizeof g_status, "state=parked\nlink=0\n");
    desk(10, 610);
    CHECK(!requested(), "a key takes the request back");
    snprintf(g_status, sizeof g_status, "state=viewing\nlink=0\nvideo=0\n");
    end();

    /* no sysmode client known (Goggles N3): nothing starts */
    g_client = 0;
    g_log_n = 0;
    g_prox_reads = 0;
    power_watch_start(&host, g_dir);
    set("10 min");
    power_watch_step(1, "");
    desk(700, 0);
    CHECK(!requested() && g_prox_reads == 0 && count("does nothing on these goggles") == 1 && count("idle detector") == 0, "client 0: nothing");
    g_client = 0x1c00;
    power_watch_start(&host, g_dir);
    end();

    /* a lock lost at 300 s, a recording or DJI busy that ends at 300 s: the park 600 s after the end */
    static const char *const ENDS[] = { "a lock", "a recording", "DJI busy" };
    for (int k = 0; k < 3; k++) {
        begin("10 min");
        if (k == 0) {
            snprintf(g_status, sizeof g_status, "state=viewing\nlink=1\nvideo=1\n");
            g_prox_on = 1;              /* off the face: the lock alone keeps them from IDLE */
            g_prox_away = 1;
        }
        g_rec = k == 1;
        g_busy = k == 2;
        desk(300, 0);
        snprintf(g_status, sizeof g_status, "state=viewing\nlink=0\nvideo=0\n");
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

    /* DJI busy for a reason of its own (a PC on USB): in use, never parked */
    g_busy = 1;
    begin("10 min");
    desk(1500, 0);
    CHECK(!requested(), "DJI busy: no park");
    g_busy = 0;
    end();

    /* parked for good on a desk, and never deeper than IDLE */
    begin("10 min");
    desk(1900, 0);
    CHECK(requested() && count("power: warn") == 0 && count("power: deep") == 0, "parked, no deeper");
    end();
    settings();

    begin("Off");
    desk(700, 0);
    CHECK(!requested() && count("power: idle") == 0, "Off: nothing");
    end();

    snprintf(g_nohold, sizeof g_nohold, "%s/nohold", g_dir);
    bench();
    missing_getters();

    char c[96];
    snprintf(c, sizeof c, "rm -rf %s", g_dir);
    if (system(c) != 0) {
        g_fail++;
    }
    printf("%s: %d checks, %d failed\n", g_fail ? "FAIL" : "ok", g_checks, g_fail);
    return g_fail != 0;
}
