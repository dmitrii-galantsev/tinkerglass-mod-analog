/*
 * entry — what a press on ANALOG in Select Aircraft does.
 *
 * The press itself (aircraft_switch.c) only writes two files in the analog
 * dir: analog-enter ("the user chose ANALOG", ignored when older than 5 s)
 * and menu.cmd. A late thread here consumes them and decides, per the
 * plan's entry table:
 *
 *   an armed O4 aircraft   nothing (refused, logged)
 *   already analog         the channel list, through the menu's launch
 *                          request, exactly as a tap starts an app
 *   a channel remembered   tune it at once: one set-mode line, no UI
 *   nothing remembered     open the channel matrix right away (no forced scan)
 *
 * The analog radio is a separate process (view/service.c): everything here is
 * its command files, the same protocol channels.c shows (see that file for the
 * formats). It runs only while analog is wanted, so the same thread starts it:
 * when there is a command and no service, when the last session was analog,
 * and when a service was killed and left the radio to be put back.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "files_lock.h"
#include "tg.h"
#include "tg_analog_contract.h"
#include "tg_request.h"
#include "tg_status.h"
#include "entry.h"
#include "power_watch.h"
#include "record.h"
#include "see_through.h"
#include "stock_ui.h"
#include "tg_analog_contract.h"

#define ENTER_FRESH_MS 5000
#define POLL_MS 250
#define START_AFTER_S 5
/* Analog that was on last waits this long past START_AFTER_S for the UI to have its aircraft type
 * (stock_ui_type_known): taken before it asked, the radio leaves the UI without one, and OK opens no menu. */
#define TYPE_WAIT_S 15

/* 1: take the radio now, after `waited` rounds past START_AFTER_S */
static int resume_due(int waited, int type_known)
{
    return type_known || waited >= TYPE_WAIT_S * 1000 / POLL_MS;
}

/* Standard 5.8 GHz band letters (channels.c has the full table). */
static const char *const BANDS[11] = { "A","B","E","F","R","L","D","U","O","H","X" };

/* ---- the decision, over the files' contents (host-tested) --------------- */

typedef enum { E_NOTHING = 0, E_TUNE, E_LIST } entry_act_t;

typedef struct { int mode, locked, band, channel, freq, scan_bands; } econf_t;

static const char *kv_find(const char *text, const char *key)
{
    size_t n = strlen(key);
    for (const char *p = text; p && *p; ) {
        const char *eol = strchr(p, '\n');
        size_t len = eol ? (size_t)(eol - p) : strlen(p);
        if (len > n && !memcmp(p, key, n) && p[n] == '=') return p + n + 1;
        p = eol ? eol + 1 : NULL;
    }
    return NULL;
}

static int kv_int(const char *text, const char *key, int dflt)
{
    const char *v = kv_find(text, key);
    return v ? atoi(v) : dflt;
}

static void conf_load(econf_t *c, const char *text)
{
    memset(c, 0, sizeof *c);
    c->band = -1;
    const char *b = kv_find(text, "band");
    if (b) for (int i = 0; i < 11; i++) if (BANDS[i][0] == *b) { c->band = i; break; }
    c->mode = kv_int(text, "mode", 0);
    c->locked = kv_int(text, "locked", 0);
    c->channel = kv_int(text, "channel", 0);
    c->freq = kv_int(text, "freq_mhz", 0);
    c->scan_bands = kv_int(text, "scan_bands", 0);
    if (c->channel < 0 || c->channel > 7) c->channel = 0;
    if (c->band < 0) c->band = 4;   /* R */
}

/* The tune command for the remembered channel (ch on the wire is 1-based). */
static void tune_cmd(char *out, size_t n, const econf_t *c)
{
    snprintf(out, n, "set-mode analog band %s ch %d freq %d",
             BANDS[c->band], c->channel + 1, c->freq);
}

/* An armed O4 aircraft first. "Already analog" is the conf's mode: the radio's status has
 * no mode key, so
 * the conf is the UI's own record of what it switched. A remembered
 * channel on a digital conf is tuned at once. */
static entry_act_t decide(const char *conf, int flying, long enter_age_ms)
{
    if (enter_age_ms < 0 || enter_age_ms > ENTER_FRESH_MS) return E_NOTHING;
    if (flying) return E_NOTHING;
    econf_t c;
    conf_load(&c, conf);
    if (c.mode) return E_LIST;
    if (c.locked) return E_TUNE;
    return E_LIST;
}

/* What the service is needed for, when none runs. `last`: the last command
 * waiting (or ""), `ours`: a service took the radio in this boot and is gone. */
typedef enum { S_NOTHING = 0, S_START, S_DROP, S_RESUME } service_act_t;

static service_act_t decide_service(const char *last, int ours, int flying, const char *conf)
{
    if (ours && flying) return last[0] ? S_DROP : S_NOTHING;        /* a load failed and an aircraft has the radio: later */
    econf_t c;
    conf_load(&c, conf);
    if (!strncmp(last, "set-mode digital", 16) && !ours) return S_DROP;   /* it is digital */
    if (last[0]) return S_START;
    if (!ours) return S_NOTHING;
    return c.mode && c.locked ? S_RESUME : S_START;   /* without a command it puts the radio back */
}

/* The service will want the screen: for a picture, or a search that ends in one. Not to put the radio back */
static int wants_screen(service_act_t act, const char *last)
{
    return act == S_RESUME || (act == S_START && last[0] && strncmp(last, "set-mode digital", 16));
}

static void last_line(const char *text, char *out, size_t n)
{
    out[0] = 0;
    for (const char *p = text; p && *p; ) {
        const char *eol = strchr(p, '\n');
        size_t len = eol ? (size_t)(eol - p) : strlen(p);
        if (len) snprintf(out, n, "%.*s", (int)len, p);
        p = eol ? eol + 1 : NULL;
    }
}

static int home_line(char *out, size_t n, const char *self, const char *tone, const char *value, const char *detail,
                     const char *shortv)
{
    const int k = snprintf(out, n, "%stone=%s\nvalue=%s\ndetail=%s\nshort=%s\npill=picture %s -\n", self, tone, value, detail,
                           shortv, tone);
    return k > 0 && (size_t)k < n ? k : -1;
}

/* Home's row and card, the LIVE footer and the pill (mod.json home, tg_status.h), from what the worker reads anyway.
 * self: the writer's lines (tg_status_self); running: the service holds its lock; coming: analog was on last and
 * the service is not up yet; failed: the service this UI saw gave up. */
static int home_text(char *out, size_t n, const char *self, const char *conf, const char *status, int running, int coming,
                     int flying, int failed)
{
    static const char *const tones[] = { "grey", "green", "amber", "red", "blue" };
    enum { GREY, GREEN, AMBER, RED, BLUE };
    econf_t c;
    conf_load(&c, conf);
    char chan[40], tuned[40], name[8], detail[48];
    if (c.freq) snprintf(chan, sizeof chan, "%s%d  \xc2\xb7  %d MHz", BANDS[c.band], c.channel + 1, c.freq);
    else snprintf(chan, sizeof chan, "No channel yet");
    snprintf(name, sizeof name, "%s%d", BANDS[c.band], c.channel + 1);
    const char *ch = kv_find(status, "channel");
    const int mhz = kv_int(status, "freq_mhz", 0);
    if (ch && mhz) {
        snprintf(name, sizeof name, "%.*s", (int)strcspn(ch, "\n"), ch);
        snprintf(tuned, sizeof tuned, "%s  \xc2\xb7  %d MHz", name, mhz);
    } else snprintf(tuned, sizeof tuned, "%s", chan);
    int tone = GREY;
    const char *value = "Off", *shortv = "Off";
    snprintf(detail, sizeof detail, "%s", flying ? "O4 armed" : chan);
    if (running && !strncmp(status, "state=parked\n", 13)) {
        return home_line(out, n, self, tones[BLUE], "Radio parked", tuned, "Parked");
    }
    if (!running && !coming) {
        if (failed) { tone = RED; value = "Failed"; shortv = "Failed"; snprintf(detail, sizeof detail, "Back to O4"); }
    } else if (!running || !strncmp(status, "state=starting\n", 15)) {
        tone = AMBER; value = "Starting\xe2\x80\xa6"; shortv = "Starting";
        snprintf(detail, sizeof detail, "%s", chan);
    } else if (!strncmp(status, "state=searching\n", 16)) {
        tone = AMBER; value = "Searching"; shortv = "Search";
        snprintf(detail, sizeof detail, "%s", c.scan_bands ? "Common bands" : "All channels");
    } else if (!strncmp(status, "state=live\n", 11)) {
        tone = AMBER; value = "Live Spectrum"; shortv = "Live";
        snprintf(detail, sizeof detail, "%s", c.scan_bands ? "Common bands" : "All channels");
    } else if (!strncmp(status, "state=searched\n", 15)) {
        tone = BLUE; value = "Pick a channel"; shortv = "Pick";
        snprintf(detail, sizeof detail, "Search done");
    } else if (!strncmp(status, "state=audience\n", 15)) {
        tone = BLUE; value = "Audience"; shortv = "Audience";
        snprintf(detail, sizeof detail, "Several channels");
    } else if (!strncmp(status, "state=paused\n", 13)) {
        tone = BLUE; value = chan; shortv = name;
        snprintf(detail, sizeof detail, "Paused");
    } else if (!strncmp(status, "state=viewing\n", 14)) {
        value = tuned; shortv = name;
        if (kv_int(status, "video", 1)) {
            const char *std = kv_find(status, "standard");
            tone = GREEN;
            snprintf(detail, sizeof detail, "%.*s  \xc2\xb7  %d dB", std ? (int)strcspn(std, "\n") : 0, std ? std : "",
                     kv_int(status, "signal_db", 0));
        } else {
            tone = AMBER;
            snprintf(detail, sizeof detail, "No video");
        }
    } else {
        tone = AMBER; value = "Stopping\xe2\x80\xa6"; shortv = "Stopping";
        snprintf(detail, sizeof detail, "Back to O4");
    }
    return home_line(out, n, self, tones[tone], value, detail, shortv);
}

/* ---- the file side ------------------------------------------------------- */

static long read_file(const char *path, char *buf, size_t n)
{
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    ssize_t r = read(fd, buf, n - 1);
    close(fd);
    if (r < 0) return -1;
    buf[r] = 0;
    return r;
}

/* mode=<value> in a key=value file, every other line passed through. All or nothing. */
static int conf_set_mode(const char *path, const char *value)
{
    const int lock = files_lock(path);
    if (lock < 0) return -1;
    int rc = files_mode_locked(path, value[0] == '1', 1);
    close(lock);
    return rc;
}

/* The menu's launch request (core.menu, tg_request.h): "<mod> [args…]", picked up by the
 * UI's launch thread within ~100 ms. One file per request, published by rename. */
static int launch_app(const char *prefix, const char *args)
{
    char line[128], path[TG_REQUEST_PATH];
    int len = snprintf(line, sizeof line, "analog%s%s\n", args ? " " : "", args ? args : "");
    return len > 0 && (size_t)len < sizeof line && tg_request_put(prefix, "analog", line, (size_t)len, path, sizeof path) == 0 ? 0 : -1;
}

static int64_t wall_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static const tg_host *H;
static char g_dir[96], g_cmd[192], g_conf[192], g_status[192];
static char g_enter[192], g_menu[192], g_launch[192], g_leave[192];
static char g_flying[192], g_rec[192], g_rec_taken[200], g_press[192];
static char g_lock[192], g_radio[192], g_view[300], g_hook[300], g_out[300], g_home[300];

/* One consumed press. Returns 0 on a clean decision, -1 when nothing should
 * happen (the files are consumed either way: a press is a press). */
static int entry_step(void)
{
    static char menu[64], conf[8192];
    long n;
    int fd = open(g_menu, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return 1;                       /* no press pending */
    n = read(fd, menu, sizeof menu - 1);
    close(fd);
    menu[n > 0 ? n : 0] = 0;

    /* the age first: the flag is consumed together with the command below */
    struct stat st;
    long age = stat(g_enter, &st) == 0 ? (long)(wall_ms() - (int64_t)st.st_mtime * 1000) : -1;
    unlink(g_menu);
    unlink(g_enter);

    n = read_file(g_conf, conf, sizeof conf);
    if (n < 0) conf[0] = 0;
    const int flying = stock_ui_flying();
    econf_t c;
    conf_load(&c, conf);
    char line[64];
    switch (decide(conf, flying, age)) {
    case E_NOTHING:
        if (age >= 0 && age <= ENTER_FRESH_MS && flying)
            TG_LOG(H, TG_INFO, "entry refused: armed");
        else
            TG_LOG(H, TG_INFO, "entry ignored: analog-enter %s",
                   age >= 0 ? "stale" : "missing");
        return -1;
    case E_TUNE:
        tune_cmd(line, sizeof line, &c);
        if (cmd_append(g_cmd, line) == 0 && conf_set_mode(g_conf, "1") == 0) {
            TG_LOG(H, TG_INFO, "entry: tuned %s%d %d MHz at once",
                   BANDS[c.band], c.channel + 1, c.freq);
            return 0;
        }
        TG_LOG(H, TG_WARN, "entry: the tune command could not be written");
        return -1;
    case E_LIST:
        if (launch_app(g_launch, NULL) == 0) {
            TG_LOG(H, TG_INFO, "entry: %s, the channel list", c.mode ? "already analog" : "first entry");
            return 0;
        }
        TG_LOG(H, TG_WARN, "entry: the launch request could not be written");
        return -1;
    }
    return -1;
}

/* An aircraft was chosen in Select Aircraft while analog ran: the radio goes
 * digital (the marker is written by the press hook). Unconditional on
 * purpose — a digital radio treats the command as a no-op, and the conf
 * refresh keeps the UI's own record straight. */
static void leave_step(void)
{
    if (access(g_leave, F_OK) != 0) return;
    unlink(g_leave);
    if (cmd_append(g_cmd, "set-mode digital") == 0 && conf_set_mode(g_conf, "0") == 0)
        TG_LOG(H, TG_INFO, "an aircraft was chosen: the radio goes digital");
    else
        TG_LOG(H, TG_WARN, "the leave command could not be written");
}

static int service_runs(void)
{
    int fd = open(g_lock, O_RDWR | O_CLOEXEC);
    if (fd < 0) return 0;
    int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    close(fd);
    return held;
}

/* As the menu starts an app: not our child, its own session, and without our
 * preloads. Its messages go to a file that starts anew with it; O_APPEND so that no writer's own offset can overwrite. */
static void service_start(void)
{
    extern char **environ;
    static char *env[256];
    int n = 0;
    for (int i = 0; environ[i] && n < 255; i++)
        if (strncmp(environ[i], "LD_PRELOAD=", 11) &&
            (strncmp(environ[i], "TG_", 3) || !strncmp(environ[i], "TG_CURRENT_DIR=", 15))) env[n++] = environ[i];
    env[n] = NULL;
    char *argv[] = { g_view, (char *)"serve", g_hook, NULL };
    pid_t pid = fork();
    if (pid == 0) {
        if (fork() != 0) _exit(0);
        setsid();
        int nul = open("/dev/null", O_RDWR), out = open(g_out, O_WRONLY | O_CREAT | O_APPEND, 0644);
        if (nul >= 0) dup2(nul, 0);
        if (out < 0) out = nul;
        if (out >= 0) { dup2(out, 1); dup2(out, 2); }
        for (int fd = 3; fd < 1024; fd++) close(fd);   /* the UI's devices */
        execve(g_view, argv, env);
        _exit(127);
    }
    if (pid > 0) waitpid(pid, NULL, 0);
}

/* The camera view stays on: the command goes, and a radio still ours goes back to stock (that needs no screen) */
static void refuse_start(const char *last, int ours)
{
    static char text[65536];
    char now[96];
    const int lock = files_lock(g_cmd);
    if (lock < 0) return;
    last_line(read_file(g_cmd, text, sizeof text) > 0 ? text : "", now, sizeof now);
    if (!strcmp(now, last)) unlink(g_cmd);              /* else there is a newer one */
    if (files_missing(g_cmd)) files_mode_locked(g_conf, 0, 0);
    close(lock);
    if (ours && cmd_append(g_cmd, "set-mode digital") != 0) TG_LOG(H, TG_WARN, "the radio could not be sent back to digital");
    stock_ui_refuse_later("Close the camera view (double tap), then select Analog again");
}

/* Starts in a row without a picture or a search: something kills it at once, and the rest is left to a power cycle */
#define STARTS_MAX 20
static int works(const char *status)
{
    return !strncmp(status, "state=viewing\n", 14) || !strncmp(status, "state=searched\n", 15)
        || !strncmp(status, "state=live\n", 11) || !strncmp(status, "state=parked\n", 13);
}

static int status_changed(const char *path, const struct stat *before)
{
    struct stat now;
    if (stat(path, &now) != 0) return 0;
    return now.st_ino != before->st_ino || now.st_size != before->st_size ||
           now.st_mtim.tv_sec != before->st_mtim.tv_sec || now.st_mtim.tv_nsec != before->st_mtim.tv_nsec;
}

static int clean_exit_ack(const char *status, int changed)
{
    return changed && (works(status) || !strncmp(status, "state=digital\n", 14));
}

static void service_step(void)
{
    static char text[65536], conf[8192], status[512];
    static int quiet, starts, have_st;
    static struct stat started_st;
    char last[96], boot[64], mark[64], line[64];
    if (quiet > 0) { quiet--; return; }
    if (starts && !service_runs() && have_st && status_changed(g_status, &started_st) &&
        read_file(g_status, status, sizeof status) > 0 && clean_exit_ack(status, 1)) {
        starts = 0;
        have_st = 0;
    }
    int cmd = read_file(g_cmd, text, sizeof text) > 0;
    int ours = read_file(g_radio, mark, sizeof mark) > 0 &&
               read_file("/proc/sys/kernel/random/boot_id", boot, sizeof boot) > 0 && !strcmp(mark, boot);
    if (!cmd && !ours) return;
    if (service_runs()) {
        if (starts && read_file(g_status, status, sizeof status) > 0 && works(status)) {
            starts = 0;
            have_st = 0;
        }
        return;
    }
    last_line(cmd ? text : "", last, sizeof last);
    if (read_file(g_conf, conf, sizeof conf) < 0) conf[0] = 0;
    service_act_t act = decide_service(last, ours, stock_ui_flying(), conf);
    if (act == S_DROP) {
        const int lock = files_lock(g_cmd);
        if (lock < 0) return;
        char now[96];
        last_line(read_file(g_cmd, text, sizeof text) > 0 ? text : "", now, sizeof now);
        if (!strcmp(now, last)) unlink(g_cmd);          /* else there is a newer one */
        close(lock);
        return;
    }
    if (act == S_NOTHING) return;
    /* DJI's camera view has the planes the picture needs (see_through.c) */
    const int clear = wants_screen(act, last) ? see_through_clear() : SEE_THROUGH_GO;
    if (clear == SEE_THROUGH_WAIT) return;
    if (clear == SEE_THROUGH_REFUSE) {
        refuse_start(last, ours);
        return;
    }
    if (act == S_RESUME) {
        econf_t c;
        conf_load(&c, conf);
        tune_cmd(line, sizeof line, &c);
        TG_LOG(H, TG_WARN, "the radio's service was killed: starting it again");
        if (cmd_append(g_cmd, line) != 0) return;
    }
    if (++starts > STARTS_MAX) {
        if (starts == STARTS_MAX + 1) TG_LOG(H, TG_ERROR, "the radio's service does not stay; no more starts");
        return;
    }
    if (stat(g_status, &started_st) != 0) memset(&started_st, 0, sizeof started_st);
    have_st = 1;
    TG_LOG(H, TG_INFO, "starting the radio's service");
    service_start();
    quiet = 8;             /* 2 s: until it holds its lock */
}

/* What to tell the pilot about the picture; "" when there is one, or when none is meant to be shown */
static void no_signal(const char *status, char *out, size_t n)
{
    const char *ch = kv_find(status, "channel");
    out[0] = 0;
    if (strncmp(status, "state=viewing\n", 14) || kv_int(status, "video", 1)) return;
    snprintf(out, n, "No video signal on %.*s (%d MHz). Check the video transmitter or select another channel in " ANALOG_PAGE,
             ch ? (int)strcspn(ch, "\n") : 0, ch ? ch : "", kv_int(status, "freq_mhz", 0));
}

/* Analog was on last: the UI starts as analog instead of looking for O4 until the service runs. Rounds
 * left, in case it never does. */
static int g_coming;

/* Another mod's request file, consumed; anything but "on" and "off" asks nothing */
static int rec_request(void)
{
    char v[8];
    /* taken before it is read: one that replaces it meanwhile is the next round's */
    if (rename(g_rec, g_rec_taken)) return REC_ASK_NONE;
    const long n = read_file(g_rec_taken, v, sizeof v);
    remove(g_rec_taken);        /* a directory too: it would stop the next one */
    return n == 2 && !memcmp(v, "on", 2) ? REC_ASK_START : n == 3 && !memcmp(v, "off", 3) ? REC_ASK_STOP : REC_ASK_NONE;
}

static void press_record(void *arg) { (void)arg; record_press(RECORD_BY_QUICK_BAR, 0); }

/* Back pushed twice (view/quickkey.c) */
static void press_step(int analog)
{
    if (!unlink(g_press) && analog && stock_ui_post(press_record, NULL) < 0) TG_LOG(H, TG_WARN, "recording: Back twice: the UI takes nothing now");
}

static int auto_rec(void)
{
    char v[8];
    return H->cfg_get(NULL, "auto_rec", v, sizeof v) > 0 && v[0] == '1';
}

static void stock_ui_step(void)
{
    char status[512], msg[STOCK_UI_MESSAGE] = "";
    int on = service_runs(), connecting = !on, have = 0, battery = 0;
    if (on) g_coming = 0;
    if (on && read_file(g_status, status, sizeof status) > 0) {
        no_signal(status, msg, sizeof msg);
        connecting = !strncmp(status, "state=starting\n", 15);
        battery = kv_int(status, "hud_battery", 0);
        have = 1;
    }
    if (g_coming > 0) g_coming--;
    stock_ui_set(on || g_coming > 0, connecting, battery, msg);
    press_step(on);
    record_request(rec_request());
    record_auto(on && auto_rec(), have ? status : NULL);
    record_step(on, have ? status : NULL);
    power_watch_step(on, have ? status : "");
}

static void home_step(void)
{
    static char conf[8192], status[512], last[TG_HOME_STATUS_MAX], self[64];
    static int seen, failed;
    char text[TG_HOME_STATUS_MAX];
    if (!*g_home) return;
    if (!*self) tg_status_self(self, sizeof self);
    const int running = service_runs();
    if (read_file(g_conf, conf, sizeof conf) < 0) conf[0] = 0;
    if (read_file(g_status, status, sizeof status) < 0) status[0] = 0;
    if (running) { seen = 1; failed = 0; }
    else if (seen) { seen = 0; failed = !strncmp(status, "state=failed\n", 13); }
    if (home_text(text, sizeof text, self, conf, running ? status : "", running, g_coming > 0,
                  stock_ui_flying(), failed) < 0 || !strcmp(text, last)) return;
    if (tg_status_store(g_home, text) == 0) snprintf(last, sizeof last, "%s", text);
}

static int was_analog(econf_t *c)
{
    static char conf[8192];
    if (read_file(g_conf, conf, sizeof conf) < 0) conf[0] = 0;
    conf_load(c, conf);
    return c->mode && c->locked && c->freq;
}

/* Commands from before this UI are stale unless a service still works on them;
 * the goggles come up analog again when that is how they were left. */
static void service_resume(void)
{
    char line[64];
    econf_t c;
    if (service_runs()) return;
    unlink(g_cmd);
    if (!was_analog(&c)) return;
    tune_cmd(line, sizeof line, &c);
    if (cmd_append(g_cmd, line) == 0) TG_LOG(H, TG_INFO, "analog was on last: %s", line);
}

/* For the channel list and the service, which are other processes */
static void flying_step(void)
{
    static int was;
    const int now = stock_ui_flying();
    if (now == was) return;
    if (now) {
        const int fd = open(g_flying, O_WRONLY | O_CREAT | O_CLOEXEC, 0644);
        if (fd < 0) return;         /* again in the next round */
        close(fd);
    } else unlink(g_flying);
    TG_LOG(H, TG_INFO, "the O4 aircraft is %s", now ? "armed: analog is refused" : "disarmed");
    was = now;
}

static void *worker(void *arg)
{
    econf_t c;
    (void)arg;
    const int resume = was_analog(&c);
    if (resume) g_coming = (START_AFTER_S + TYPE_WAIT_S + 5) * 1000 / POLL_MS;
    /* The stock service starts the radio itself at this time; taking it away
     * in the middle only costs another start, but there is no hurry either. */
    for (int i = 0; i < START_AFTER_S * 4; i++) {
        stock_ui_step();    /* the service outlives a restart of the UI */
        flying_step();
        home_step();
        usleep(POLL_MS * 1000);
    }
    int waited = 0;
    for (; resume && !resume_due(waited, stock_ui_type_known()); waited++) {
        stock_ui_step();
        flying_step();
        home_step();
        usleep(POLL_MS * 1000);
    }
    if (resume) {               /* the rounds it did not wait no longer hold the UI as analog */
        g_coming -= TYPE_WAIT_S * 1000 / POLL_MS - waited;
        if (g_coming < 0) g_coming = 0;
    }
    if (resume && !stock_ui_type_known()) TG_LOG(H, TG_WARN, "the UI has no aircraft type after %d s: analog takes the radio all the same", START_AFTER_S + TYPE_WAIT_S);
    else if (waited) TG_LOG(H, TG_INFO, "waited %d ms for the UI's aircraft type", waited * POLL_MS);
    service_resume();
    for (;;) {
        flying_step();
        leave_step();
        entry_step();
        service_step();
        stock_ui_step();
        home_step();
        usleep(POLL_MS * 1000);
    }
    return NULL;
}

static void entry_run_paths(const tg_host *host, const char *fallback)
{
    char run[200];
    const int have_run = host->path(TG_PATH_KIND_RUN, NULL, run, sizeof run) > 0;
    if (have_run) snprintf(g_home, sizeof g_home, "%s/" TG_HOME_STATUS, run);
    snprintf(g_out, sizeof g_out, "%s/" TG_SERVICE_LOG_FILE, have_run ? run : fallback);
}

int analog_entry_start(const tg_host *host)
{
    H = host;
    snprintf(g_dir, sizeof g_dir, "%s", TG_PATH_ANALOG_DIR);
    snprintf(g_cmd, sizeof g_cmd, "%s/analog.cmd", g_dir);
    snprintf(g_conf, sizeof g_conf, "%s/analog.conf", g_dir);
    snprintf(g_status, sizeof g_status, "%s/analog.status", g_dir);
    snprintf(g_enter, sizeof g_enter, "%s/analog-enter", g_dir);
    snprintf(g_menu, sizeof g_menu, "%s/menu.cmd", g_dir);
    snprintf(g_leave, sizeof g_leave, "%s/analog-leave", g_dir);
    snprintf(g_launch, sizeof g_launch, "%s/%s", TG_PATH_RUN, TG_FILE_LAUNCH);
    snprintf(g_lock, sizeof g_lock, "%s/service.lock", g_dir);      /* view/service.h */
    snprintf(g_radio, sizeof g_radio, "%s/radio", g_dir);
    entry_run_paths(H, g_dir);
    power_watch_start(H, g_dir);
    char files[200];
    H->path(TG_PATH_KIND_FILES, NULL, files, sizeof files);
    if (TG_PATHS_VIEW_BIN[0] == '/') snprintf(g_view, sizeof g_view, "%s", TG_PATHS_VIEW_BIN);
    else snprintf(g_view, sizeof g_view, "%s/%s", files, TG_PATHS_VIEW_BIN);
    snprintf(g_hook, sizeof g_hook, "%s/assets/radio_hook.bin", files);
    snprintf(g_flying, sizeof g_flying, "%s/" FILES_FLYING, g_dir);
    unlink(g_flying);
    unlink(g_leave);      /* a marker from a UI that died unclaimed is stale */
    snprintf(g_rec, sizeof g_rec, "%s/" TG_RECORD_REQUEST_FILE, g_dir);
    snprintf(g_rec_taken, sizeof g_rec_taken, "%s.taken", g_rec);
    unlink(g_rec);        /* so is a request */
    snprintf(g_press, sizeof g_press, "%s/" TG_RECORD_PRESS_FILE, g_dir);
    unlink(g_press);
    pthread_t th;
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
    int r = pthread_create(&th, &a, worker, NULL);
    pthread_attr_destroy(&a);
    return r == 0 ? 0 : -1;
}

#ifdef TG_ANALOG_TEST
/* The host test drives decide() and the formatting helpers directly. */
void test_no_signal(const char *status, char *out, size_t n) { no_signal(status, out, n); }
entry_act_t test_decide(const char *conf, int flying, long age) { return decide(conf, flying, age); }
service_act_t test_service(const char *cmds, int ours, int flying, const char *conf) { char l[96]; last_line(cmds, l, sizeof l); return decide_service(l, ours, flying, conf); }
int test_wants_screen(const char *cmds, int ours, const char *conf) { char l[96]; last_line(cmds, l, sizeof l); return wants_screen(decide_service(l, ours, 0, conf), l); }
int test_works(const char *status) { return works(status); }
int test_clean_exit_ack(const char *status, int changed) { return clean_exit_ack(status, changed); }
int test_set_mode(const char *path, const char *value) { return conf_set_mode(path, value); }
void test_tune_cmd(char *out, size_t n, const char *conf) { econf_t c; conf_load(&c, conf); tune_cmd(out, n, &c); }
int test_resume_due(int waited, int type_known) { return resume_due(waited, type_known); }
int test_home(char *out, size_t n, const char *conf, const char *status, int running, int coming, int flying, int failed) { return home_text(out, n, "pid=7\nstart=9\n", conf, status, running, coming, flying, failed); }
#endif
