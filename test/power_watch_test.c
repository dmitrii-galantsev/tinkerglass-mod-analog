// SPDX-License-Identifier: AGPL-3.0-or-later
/* The UI side of power saving on a clock of its own: the goggles on a desk, Power save and Power off after at Off or a
 * time, Warning volume, the test switch. Only a whole, heard WARN with Power off after set may reach the power-off. */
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
static char g_switch[64] = "/nonexistent";

/* DJI's buzzer and proximity getters, as the test sets them */
static int g_buzzer = 1, g_plays, g_duty, g_prox_on, g_prox_away, g_wraps;
static int g_mgr;
static void *fake_instance(void) { return &g_mgr; }
static int fake_play_back(void *mgr, int hz, int duty, int ms)
{
    (void)mgr;
    (void)hz;
    (void)ms;
    g_plays++;
    g_duty = duty;
    return 0;
}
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
    if (!strcmp(name, "_ZN13BuzzerManager11getInstanceEv") && g_buzzer) {
        return (void *)fake_instance;
    }
    if (!strcmp(name, "_ZN13BuzzerManager8playBackEiii") && g_buzzer) {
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
#define POWER_WATCH_SOUNDS_WRAPS() g_wraps
static char g_dir[64];                  /* the analog dir and the run dir */
#define POWER_WATCH_RUN g_dir
static unsigned g_client = 0x1c00;      /* contract power.sysmode_client: 0 on the Goggles N3 */
#define POWER_WATCH_CLIENT g_client
#define TG_ANALOG_TEST 1
#define POWER_WATCH_NOW() g_now
#define POWER_OFF(h) fake_off(h)
#define POWER_WATCH_SWITCH g_switch
#define POWER_WATCH_THREADS 0
#include "../power_watch.c"
#include "../idle.c"

static int g_busy, g_fly, g_rec;
int stock_ui_flying(void) { return g_fly; }
int stock_ui_dji_busy(void) { return g_busy; }
void stock_ui_power(int bits) { (void)bits; }
int record_runs(void) { return g_rec; }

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
static int g_sounds_vol = 50;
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
    if (!strcmp(key, "power_volume")) {
        return snprintf(out, n, "%d", g_vol);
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

static int file_has(const char *name, const char *text)
{
    char p[128];
    char b[256];
    snprintf(p, sizeof p, "%s/%s", g_dir, name);
    FILE *f = fopen(p, "r");
    if (!f) {
        return 0;
    }
    const size_t n = fread(b, 1, sizeof b - 1, f);
    fclose(f);
    b[n] = 0;
    return strstr(b, text) != NULL;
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

static void begin(const char *park, const char *off)
{
    set(park, off);
    g_offs = 0;
    g_log_n = 0;
    g_log[0] = 0;
    power_watch_step(1, "");            /* the detector starts with the setting */
    g_t0 = g_now;
}

static void end(void)
{
    set(OFF);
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
        begin(ON);
        desk(1800, 0);
        CHECK(count("power: still") == 0 && !file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0, "a lock, proximity %s: active",
              near ? "near" : "unknown");
        end();
    }
    snprintf(g_status, sizeof g_status, "state=viewing\nlink=0\nvideo=0\n");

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
    CHECK(count("proximity away") >= 1, "away read as away");
    end();
    g_prox_away = 0;
    begin(PARK);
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
    begin(ON);
    desk(700, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0, "the UI busy: held");
    end();
    unlink(p);
    snprintf(p, sizeof p, "%s/%s", g_dir, TG_FILE_POPUP_LOCK);
    const int fd = open(p, O_RDWR | O_CREAT, 0644);
    flock(fd, LOCK_EX);
    begin(ON);
    desk(700, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0, "a popup open: held");
    end();
    close(fd);
    g_rec = 1;
    begin(ON);
    desk(700, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0, "recording: held");
    end();
    g_rec = 0;
    g_fly = 1;
    begin(ON);
    desk(700, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0 && count("power: still") == 0, "flying: active");
    end();
    g_fly = 0;

    /* while parked, a move and proximity near each wake the service */
    snprintf(g_status, sizeof g_status, "state=parked\nlink=0\n");
    snprintf(p, sizeof p, "%s/%s", g_dir, TG_POWER_WAKE_FILE);
    begin(PARK);
    desk(5, 0);
    unlink(p);
    g_yaw = 0.2F;
    desk(1, 0);
    CHECK(file_has(TG_POWER_WAKE_FILE, "the head moved"), "a move wakes");
    unlink(p);
    g_prox_on = 1;
    desk(1, 0);
    CHECK(file_has(TG_POWER_WAKE_FILE, "proximity near"), "proximity near wakes");
    unlink(p);
    g_prox_on = 0;
    g_yaw = 0;
    end();
    snprintf(g_status, sizeof g_status, "state=viewing\nlink=0\nvideo=0\n");

    /* Off with analog on: no proximity read; a dead key reader counts as use */
    g_prox_reads = 0;
    begin(OFF);
    desk(60, 0);
    CHECK(g_prox_reads == 0, "Off reads no proximity, got %d", g_prox_reads);
    end();
    g_keys_dead = 1;
    begin(ON);
    desk(700, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0, "no key reader: in use");
    end();
    g_keys_dead = 0;

    /* getters missing from the UI (Goggles N3): looked for a few times, not every 4 s for good */
    g_prox_missing = 1;
    X.away = NULL;
    X.enabled = NULL;
    begin(PARK);
    desk(600, 0);
    CHECK(g_prox_syms > 0 && g_prox_syms <= SYM_TRIES, "a few lookups, got %d", g_prox_syms);
    end();
    g_prox_missing = 0;

    /* analog off: no detector whatever the setting */
    set(ON);
    g_log_n = 0;
    g_log[0] = 0;
    power_watch_step(0, "");
    CHECK(count("idle detector on") == 0, "analog off: the setting does not start the detector");
    set(OFF);
}

/* Each setting drives its tier; the volume is ours; an old stored value is Off */
static void settings(void)
{
    static const struct { const char *park; int at; } P[] = { { "1 min", 60 }, { "5 min", 300 }, { "10 min", 600 } };
    for (size_t i = 0; i < sizeof P / sizeof P[0]; i++) {
        begin(P[i].park, "Off");
        desk(P[i].at - 1, 0);
        CHECK(!file_has(TG_POWER_REQUEST_FILE, "park"), "park %s: none before %d s", P[i].park, P[i].at);
        desk(3, 0);
        CHECK(file_has(TG_POWER_REQUEST_FILE, "park ddr"), "park %s: at %d s", P[i].park, P[i].at);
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
    /* never before the park and a whole warning after it */
    begin("10 min", "5 min");
    desk(659, 0);
    CHECK(g_offs == 0 && file_has(TG_POWER_REQUEST_FILE, "park ddr"), "park 10, off 5: parked, not yet off");
    desk(2, 0);
    CHECK(g_offs == 1, "park 10, off 5: off at 11 min (offs %d)", g_offs);
    end();

    /* the values the old setting had read as Off: inert */
    g_prox_reads = 0;
    begin("On", "Off");
    desk(700, 0);
    CHECK(count("idle detector on") == 0 && g_prox_reads == 0 && !g_keys_want && !g_detecting && !file_has(TG_POWER_REQUEST_FILE, "park"),
          "an old power_save On: Off");
    end();
    begin("Log", "Off");
    desk(10, 0);
    CHECK(count("idle detector on") == 0 && g_prox_reads == 0, "an old power_save Log: Off");
    end();

    /* Warning volume: DJI's click (duty 8) at 100 %, scaled; through the Sounds mod's wrapper its volume taken out */
    g_vol = 100;
    set(OFF);
    CHECK(g_duty == 8 && count("Warning volume 100 %, one click as a preview") == 1, "a new volume: one click at duty 8, got %d", g_duty);
    const int plays = g_plays;
    set(OFF);
    CHECK(g_plays == plays, "the same volume: no preview");
    g_vol = 50;
    set(OFF);
    CHECK(g_duty == 4, "50 %%: duty 4, got %d", g_duty);
    g_wraps = 1;
    g_vol = 40;
    set(OFF);
    CHECK(g_duty == 6, "40 %% under the Sounds mod at 50 %%: duty 6 (it plays 3, as 40 %% of 8 is), got %d", g_duty);
    g_sounds_all = "0";
    g_vol = 30;
    set(OFF);
    CHECK(g_duty == 2, "Apply to all sounds off: our volume alone, duty 2, got %d", g_duty);
    g_sounds_all = "1";
    g_wraps = 0;
    g_vol = 0;
    set(OFF);
    CHECK(count("Warning volume 0 %, no preview: Warning volume 0") == 1, "volume 0: no preview");
    g_plays = 0;
    begin(ON);
    desk(700, 0);
    CHECK(g_offs == 0 && g_plays == 0 && count("nobody could hear the warning (Warning volume 0)") == 1, "volume 0: silent, no power-off (offs %d)",
          g_offs);
    end();
    g_vol = 50;
    set(OFF);
}

static void words(const char *w)
{
    if (!w) {
        unlink(g_switch);
        return;
    }
    FILE *f = fopen(g_switch, "w");
    if (f) {
        fputs(w, f);
        fclose(f);
    }
}

/* The bench words: nohold ignores DJI's own busy only, fast shortens the tiers but not the warning */
static void bench(void)
{
    /* DJI busy (the bench's PC): with nohold the detector goes on as off the PC */
    g_busy = 1;
    g_plays = 0;
    words("nohold\n");
    begin(ON);
    desk(599, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && count("DJI's own busy reasons ignored") == 1, "nohold: said once, no park yet");
    desk(70, 0);
    CHECK(file_has(TG_POWER_REQUEST_FILE, "park ddr") && g_offs == 1 && g_plays == 20, "nohold: park, warning, power-off (offs %d)", g_offs);
    end();
    g_rec = 1;
    begin(ON);
    desk(700, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0, "nohold: a recording still holds");
    end();
    g_rec = 0;

    /* fast: park at 1 min, warning at 4 min, its 60 s and 20 clicks, power-off at 5 min */
    g_plays = 0;
    words("nohold fast\n");
    begin(ON);
    desk(59, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && count("fast tiers") == 1, "fast: said, no park before 1 min");
    desk(3, 0);
    CHECK(file_has(TG_POWER_REQUEST_FILE, "park ddr"), "fast: the park at 1 min");
    desk(177, 0);
    CHECK(count("warning started (detector)") == 0, "fast: no warning before 4 min");
    desk(2, 0);
    CHECK(count("warning started (detector)") == 1, "fast: the warning at 4 min");
    desk(58, 0);
    CHECK(g_offs == 0, "fast: the warning keeps its 60 s");
    desk(3, 0);
    CHECK(g_offs == 1 && g_plays == 20, "fast: power-off at 5 min after 20 clicks (offs %d, plays %d)", g_offs, g_plays);
    end();

    /* fast alone: DJI's busy still counts */
    words("fast\n");
    begin(ON);
    desk(400, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0, "fast without nohold: DJI busy holds");
    end();
    words(NULL);
    g_busy = 0;

    /* fast taken away: the built tiers again */
    words("fast\n");
    begin(ON);
    desk(30, 0);
    words(NULL);
    desk(400, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && count("tiers as set") == 1, "fast removed: no park before 600 s");
    end();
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
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park"), "a request a dead UI left is gone at the start");
    inputs();

    /* IDLE asks for the park and DDR once the lock memory has passed (the start counts as a lock), a key takes it back,
     * and a key while parked wakes the service */
    begin(ON);
    desk(599, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && count("power: idle (") == 1, "On: IDLE at 120 s, but no park before 600 s");
    desk(2, 0);
    CHECK(file_has(TG_POWER_REQUEST_FILE, "park ddr"), "On: IDLE asks the service for park ddr after the lock memory");
    snprintf(g_status, sizeof g_status, "state=parked\nlink=0\n");
    desk(10, 610);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && file_has(TG_POWER_WAKE_FILE, "a key"), "a key: no request, and a wake for the service");
    snprintf(g_status, sizeof g_status, "state=viewing\nlink=0\nvideo=0\n");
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

    /* no sysmode client known (Goggles N3): the detector only logs: no park, no warning, no power-off */
    g_client = 0;
    begin(ON);
    desk(700, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0 && count("power: warning beep") == 0 &&
          count("the detector only logs") == 1 && count("no power-off on these goggles") == 1,
          "client 0: logs only (offs %d)", g_offs);
    end();
    g_client = 0x1c00;

    /* a warning nobody can hear switches nothing off: no buzzer, or the Sounds mod Off */
    g_buzzer = 0;
    X.play_back = NULL;
    X.instance = NULL;
    begin(ON);
    desk(700, 0);
    CHECK(g_offs == 0 && count("no power-off: nobody could hear the warning (no BuzzerManager)") == 1, "no buzzer: refused (offs %d)", g_offs);
    end();
    g_buzzer = 1;
    g_sound = "Off";
    begin(ON);
    desk(700, 0);
    CHECK(g_offs == 0 && count("nobody could hear the warning (the Sounds mod is Off)") == 1, "Sounds Off: refused (offs %d)", g_offs);
    end();
    g_sound = "Wood";
    g_plays = 0;

    /* a lock lost at 300 s: IDLE at 420 s, the park only 600 s after the lock, when a signal can no longer be missed */
    begin(ON);
    snprintf(g_status, sizeof g_status, "state=viewing\nlink=1\nvideo=1\n");
    desk(300, 0);
    snprintf(g_status, sizeof g_status, "state=viewing\nlink=0\nvideo=0\n");
    desk(598, 0);
    CHECK(count("power: idle (") == 1 && !file_has(TG_POWER_REQUEST_FILE, "park"), "lock lost: IDLE, no park before 600 s after it");
    desk(4, 0);
    CHECK(file_has(TG_POWER_REQUEST_FILE, "park ddr"), "lock lost: the park 600 s after it");
    end();

    /* DJI busy for a reason of its own (a PC on USB): in use, never parked, never switched off */
    g_busy = 1;
    begin(ON);
    desk(1500, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0 && count("warning started") == 0,
          "DJI busy: no park, no warning, no power-off (offs %d)", g_offs);
    g_busy = 0;
    end();

    /* Power off after alone: no park, the warning in its last minute */
    g_plays = 0;
    begin("Off", "10 min");
    desk(539, 0);
    CHECK(count("warning started (detector)") == 0, "off 10 min: no warning before 9 min");
    desk(2, 0);
    CHECK(count("warning started (detector)") == 1, "off 10 min: the warning at 9 min");
    desk(57, 0);
    CHECK(g_offs == 0, "off 10 min: no power-off before 10 min");
    desk(3, 0);
    CHECK(g_offs == 1 && g_plays == 20 && !file_has(TG_POWER_REQUEST_FILE, "park"), "off 10 min: off at 10 min, no park (offs %d)", g_offs);
    end();

    g_plays = 0;
    begin(ON);
    desk(659, 0);
    CHECK(g_offs == 0 && count("warning started (detector)") == 1, "On: a warning, no power-off before it is whole (offs %d)", g_offs);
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
    CHECK(file_has(TG_POWER_REQUEST_FILE, "park ddr") && g_offs == 0 && count("warning") == 0, "park only: parked, no warning (offs %d)",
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

    snprintf(g_switch, sizeof g_switch, "/tmp/tg-power-watch-%d", (int)getpid());
    FILE *f = fopen(g_switch, "w");
    if (f) {
        fputs("warn\n", f);
        fclose(f);
    }
    begin(ON);
    desk(100, 0);
    CHECK(g_offs == 0 && count("warning started (test switch)") == 1 && count("cancels itself") == 1,
          "the test switch's warning plays, ends by itself, and switches nothing off (offs %d)", g_offs);
    unlink(g_switch);
    end();
    bench();

    char c[96];
    snprintf(c, sizeof c, "rm -rf %s", g_dir);
    if (system(c) != 0) {
        g_fail++;
    }
    printf("%s: %d checks, %d failed\n", g_fail ? "FAIL" : "ok", g_checks, g_fail);
    return g_fail != 0;
}
