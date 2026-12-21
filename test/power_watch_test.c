// SPDX-License-Identifier: AGPL-3.0-or-later
/* The UI side of power saving on a clock of its own: the goggles on a desk, power_save Off, Log or On, the test
 * switch's warn. Only a whole WARN with power_save On may reach the power-off. */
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
static int g_buzzer = 1, g_plays, g_prox_on, g_prox_away;
static int fake_play(unsigned int id, const char *wav, _Bool sync, unsigned int n)
{
    (void)id;
    (void)wav;
    (void)sync;
    (void)n;
    g_plays++;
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
    if (!strcmp(name, "buzzer_play") && g_buzzer) {
        return (void *)fake_play;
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
static const char *g_mode = "Off";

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

static const char *g_sound = "Wood";
static int fake_cfg(const char *mod, const char *key, char *out, int outlen)
{
    if (mod && !strcmp(mod, "sounds") && !strcmp(key, "sound")) {
        return snprintf(out, (size_t)outlen, "%s", g_sound);
    }
    if (mod || strcmp(key, "power_save") != 0) {
        return -1;
    }
    return snprintf(out, (size_t)outlen, "%s", g_mode);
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

static void begin(const char *mode)
{
    g_mode = mode;
    g_offs = 0;
    g_log_n = 0;
    g_log[0] = 0;
    power_watch_step(1, "");            /* the detector starts with the setting */
    g_t0 = g_now;
}

static void end(void)
{
    g_mode = "Off";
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
        begin("On");
        desk(1800, 0);
        CHECK(count("power: still") == 0 && !file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0, "a lock, proximity %s: active",
              near ? "near" : "unknown");
        end();
    }
    snprintf(g_status, sizeof g_status, "state=viewing\nlink=0\nvideo=0\n");

    /* the proximity getters: off is unknown whatever it says, on maps away and near */
    g_prox_on = 0;
    g_prox_away = 1;
    begin("Log");
    desk(130, 0);
    CHECK(count("proximity unknown") >= 1 && count("proximity away") == 0, "a sensor that is off says nothing");
    end();
    g_prox_on = 1;
    begin("Log");
    desk(130, 0);
    CHECK(count("proximity away") >= 1, "away read as away");
    end();
    g_prox_away = 0;
    begin("Log");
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
    begin("On");
    desk(700, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0, "the UI busy: held");
    end();
    unlink(p);
    snprintf(p, sizeof p, "%s/%s", g_dir, TG_FILE_POPUP_LOCK);
    const int fd = open(p, O_RDWR | O_CREAT, 0644);
    flock(fd, LOCK_EX);
    begin("On");
    desk(700, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0, "a popup open: held");
    end();
    close(fd);
    g_rec = 1;
    begin("On");
    desk(700, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0, "recording: held");
    end();
    g_rec = 0;
    g_fly = 1;
    begin("On");
    desk(700, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0 && count("power: still") == 0, "flying: active");
    end();
    g_fly = 0;

    /* while parked, a move and proximity near each wake the service */
    snprintf(g_status, sizeof g_status, "state=parked\nlink=0\n");
    snprintf(p, sizeof p, "%s/%s", g_dir, TG_POWER_WAKE_FILE);
    begin("Log");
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
    begin("Off");
    desk(60, 0);
    CHECK(g_prox_reads == 0, "Off reads no proximity, got %d", g_prox_reads);
    end();
    g_keys_dead = 1;
    begin("On");
    desk(700, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0, "no key reader: in use");
    end();
    g_keys_dead = 0;

    /* getters missing from the UI (Goggles N3): looked for a few times, not every 4 s for good */
    g_prox_missing = 1;
    X.away = NULL;
    X.enabled = NULL;
    begin("Log");
    desk(600, 0);
    CHECK(g_prox_syms > 0 && g_prox_syms <= SYM_TRIES, "a few lookups, got %d", g_prox_syms);
    end();
    g_prox_missing = 0;

    /* analog off: no detector whatever the setting */
    g_mode = "On";
    g_log_n = 0;
    g_log[0] = 0;
    power_watch_step(0, "");
    CHECK(count("idle detector on") == 0, "analog off: the setting does not start the detector");
    g_mode = "Off";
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
    begin("On");
    desk(599, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && count("DJI's own busy reasons ignored") == 1, "nohold: said once, no park yet");
    desk(70, 0);
    CHECK(file_has(TG_POWER_REQUEST_FILE, "park ddr") && g_offs == 1 && g_plays == 20, "nohold: park, warning, power-off (offs %d)", g_offs);
    end();
    g_rec = 1;
    begin("On");
    desk(700, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0, "nohold: a recording still holds");
    end();
    g_rec = 0;

    /* fast: park at IDLE (lock memory 1 min), warning at 4 min, its 60 s and 20 clicks, power-off at 5 min */
    g_plays = 0;
    words("nohold fast\n");
    begin("On");
    desk(119, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && count("fast tiers") == 1, "fast: said, nothing before IDLE");
    desk(2, 0);
    CHECK(file_has(TG_POWER_REQUEST_FILE, "park ddr"), "fast: the park at IDLE, 2 min");
    desk(118, 0);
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
    begin("On");
    desk(400, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0, "fast without nohold: DJI busy holds");
    end();
    words(NULL);
    g_busy = 0;

    /* fast taken away: the built tiers again */
    words("fast\n");
    begin("On");
    desk(30, 0);
    words(NULL);
    desk(400, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && count("tiers as built") == 1, "fast removed: no park before 600 s");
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
    begin("On");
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
    begin("On");
    desk(700, 0);
    CHECK(g_offs == 1 && g_plays == 20, "the first power-off asked, after a played warning (offs %d)", g_offs);
    desk(800, 701);
    CHECK(g_offs == 1 && g_plays == 20 && count("no warning: the last power-off was refused") == 1,
          "refused: no second warning, no second ask (offs %d, plays %d)", g_offs, g_plays);
    end();
    g_off_rc = 0;

    /* no sysmode client known (Goggles N3): On is Log, no park, no warning, no power-off */
    g_client = 0;
    begin("On");
    desk(700, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0 && count("power: warning beep") == 0 &&
          count("power_save On logs only") == 1 && count("power_save On would switch the goggles off now") == 1,
          "client 0: On acts as Log (offs %d)", g_offs);
    end();
    g_client = 0x1c00;

    /* a warning nobody can hear switches nothing off: no buzzer, or the Sounds mod Off */
    g_buzzer = 0;
    X.play = NULL;
    begin("On");
    desk(700, 0);
    CHECK(g_offs == 0 && count("no power-off: nobody could hear the warning (no buzzer_play)") == 1, "no buzzer: refused (offs %d)", g_offs);
    end();
    g_buzzer = 1;
    g_sound = "Off";
    begin("On");
    desk(700, 0);
    CHECK(g_offs == 0 && count("nobody could hear the warning (the Sounds mod is Off)") == 1, "Sounds Off: refused (offs %d)", g_offs);
    end();
    g_sound = "Wood";
    g_plays = 0;

    /* a lock lost at 300 s: IDLE at 420 s, the park only 600 s after the lock, when a signal can no longer be missed */
    begin("On");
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
    begin("On");
    desk(1500, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park") && g_offs == 0 && count("warning started") == 0,
          "DJI busy: no park, no warning, no power-off (offs %d)", g_offs);
    g_busy = 0;
    end();

    begin("Log");
    desk(300, 0);
    CHECK(!file_has(TG_POWER_REQUEST_FILE, "park"), "Log asks nothing of the service");
    end();

    g_plays = 0;
    begin("On");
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

    begin("Log");
    desk(700, 0);
    CHECK(g_offs == 0 && count("power_save On would switch the goggles off now") == 1 && count("power: warning beep ") == 0,
          "Log: no beep, no power-off, only the line (offs %d)", g_offs);
    end();

    begin("On");
    desk(700, 630);
    CHECK(g_offs == 0 && count("warning cancelled") >= 1, "On: a key in the warning cancels it, no power-off (offs %d)", g_offs);
    end();

    begin("Off");
    desk(700, 0);
    CHECK(g_offs == 0 && count("warning") == 0, "Off: nothing");
    end();

    snprintf(g_switch, sizeof g_switch, "/tmp/tg-power-watch-%d", (int)getpid());
    FILE *f = fopen(g_switch, "w");
    if (f) {
        fputs("warn\n", f);
        fclose(f);
    }
    begin("On");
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
