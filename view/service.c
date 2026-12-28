// SPDX-License-Identifier: AGPL-3.0-or-later
#include "service.h"
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/prctl.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include "../capture.h"
#include "../files_lock.h"
#include "../gen/tg_analog_contract.h"
#include "ddr.h"
#include "gfsk.h"
#include "load.h"
#include "logstamp.h"
#include "radio.h"
#include "scan.h"
#include "settings.h"
#include "trim.h"
#include "tg_contract.h"

#ifndef SERVICE_MS                      /* the host test runs on a faster clock */
#define SERVICE_MS(x) (x)
#endif
#ifndef SERVICE_UP_MS
#define SERVICE_UP_MS() mono_ms()
#endif
#ifndef SERVICE_SETTINGS
#define SERVICE_SETTINGS TG_PATH_CONFIG "/" SETTINGS_FILE
#endif
#ifndef SERVICE_DDR
#define SERVICE_DDR TG_POWER_DDR_DEVFREQ
#endif
#define POLL_MS     SERVICE_MS(100)
#define QUIT_MS     SERVICE_MS(900)     /* for a child to stop by itself; tgd gives us 3 s in all */
#define PANEL_MS    SERVICE_MS(700)     /* for the child that puts the panel's mode back (panel_back) */
#define STALE_MS    SERVICE_MS(6000)    /* the picture writes its status every 3 s at least; the audience touches it each second its hop loop moves */
#define STEADY_MS   SERVICE_MS(30000)   /* ran this long: earlier failures don't count */
#define MAX_FAILS   4
#ifndef SAVE_MS
#define SAVE_MS     TG_GFSK_SAVE_MS
#endif
#ifndef WAKE_MS
#define WAKE_MS     3000                /* the module is up in ~2 s; asked to sleep before that it may not confirm, and lose its clock */
#endif
#ifndef CALM_MS
#define CALM_MS     60000               /* no signal this long: nobody flies */
#endif
#define SET_MS      2000                /* a step of the clock, from one look to the next; slewing moves it by less than 1 ms */
#ifndef CLOCK_MS                        /* the wall clock against the time since the start, which nobody sets */
#define CLOCK_MS() clock_ms()
static int64_t clock_ms(void) {
    struct timespec r, b;
    clock_gettime(CLOCK_REALTIME, &r);
    clock_gettime(CLOCK_BOOTTIME, &b);
    return ((int64_t)r.tv_sec - b.tv_sec) * 1000 + (r.tv_nsec - b.tv_nsec) / 1000000;
}
#endif

typedef enum { W_NOTHING, W_DIGITAL, W_VIEW, W_SCAN, W_AUDIENCE, W_AUDIENCE_STOP } what_t;
typedef struct { what_t what; int mhz, common, live; uint64_t req_id; char name[8]; } want_t;

static struct { char dir[300], cmd[300], status[300], scan[300], conf[300], radio[300], flying[300], lock[300], list[300], want[300], ddr[300]; } F;

static int64_t mono_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static void say(const char *f, ...) {
    char b[512];
    va_list a;
    va_start(a, f);
    int k = snprintf(b, sizeof b, "service: t=%lld ", (long long)mono_ms());
    k += vsnprintf(b + k, sizeof b - (size_t)k, f, a);
    va_end(a);
    if (k >= (int)sizeof b - 1) k = (int)sizeof b - 2;
    b[k++] = '\n';
    (void)!write(STDERR_FILENO, b, (size_t)k);       /* one write: a line another process prints cannot land inside it */
}

static int put(const char *path, const char *text) {
    return files_replace(path, text, strlen(text));
}

static ssize_t get(const char *path, char *b, size_t n) {
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    ssize_t k = fd >= 0 ? read(fd, b, n - 1) : -1;
    if (fd >= 0) close(fd);
    b[k > 0 ? k : 0] = 0;
    return k;
}

static void state(const char *s) {
    char t[64];
    snprintf(t, sizeof t, "state=%s\nlink=0\n", s);
    put(F.status, t);
}

/* ---- commands ---- */
static want_t parse(const char *line) {
    want_t w = { .what = W_NOTHING };
    char band;
    int ch, mhz;
    if (!strncmp(line, "set-mode digital", 16)) w.what = W_DIGITAL;
    else if (!strncmp(line, "search live ", 12)) {
        char scope[16];
        unsigned long long id = 0;
        const int n = sscanf(line + 12, "%15s %llx", scope, &id);
        if (n >= 1 && (!strcmp(scope, "common") || !strcmp(scope, "all"))) {
            w.what = W_SCAN;
            w.live = 1;
            w.common = !strcmp(scope, "common");
            w.req_id = n >= 2 ? (uint64_t)id : 0;
        }
    }
    else if (!strcmp(line, "audience start")) w.what = W_AUDIENCE;
    else if (!strcmp(line, "audience stop")) w.what = W_AUDIENCE_STOP;
    else if (!strncmp(line, "search ", 7)) { w.what = W_SCAN; w.common = !strncmp(line + 7, "common", 6); }
    else if (sscanf(line, "set-mode analog band %c ch %d freq %d", &band, &ch, &mhz) == 3 && mhz >= 5470 && mhz <= 5969 && ch >= 1 && ch <= 8) {
        w.what = W_VIEW;
        w.mhz = mhz;
        snprintf(w.name, sizeof w.name, "%c%d", band, ch);
    }
    return w;
}

/* analog.conf's `key=` at a line's start, else 0 */
static const char *conf_find(const char *text, const char *key) {
    const size_t n = strlen(key);
    for (const char *p = text; p && *p; p = (p = strchr(p, '\n')) ? p + 1 : NULL)
        if (!strncmp(p, key, n) && p[n] == '=') return p + n + 1;
    return NULL;
}

/* The channel the picture returns to after the audience: the one shown last, else the one analog.conf remembers (what
 * the channel list wrote). Nothing known: a search, as when analog is entered without one. */
static want_t resume(const want_t *seen) {
    if (seen->what == W_VIEW) return *seen;
    char b[1024];
    want_t w = { .what = W_SCAN, .common = 1 };
    if (get(F.conf, b, sizeof b) < 0) return w;
    const char *band = conf_find(b, "band"), *ch = conf_find(b, "channel"), *mhz = conf_find(b, "freq_mhz");
    if (!band || !ch || !mhz) return w;
    const int n = atoi(ch) + 1, f = atoi(mhz);                  /* channel is 0-based in the file, 1-based on the wire */
    if (f < 5470 || f > 5969 || n < 1 || n > 8 || *band < 'A' || *band > 'Z') return w;
    w.what = W_VIEW;
    w.mhz = f;
    snprintf(w.name, sizeof w.name, "%c%c", *band, (char)('0' + n));
    return w;
}

/* Audience takes the radio from the picture the pilot is on: only while analog is on, and never with an O4 aircraft
 * armed. A refusal leaves the picture as it is. */
static int audience_allowed(void) {
    char b[1024];
    if (access(F.flying, F_OK) == 0) { say("audience refused: an O4 aircraft is armed"); return 0; }
    const char *mode;
    if (get(F.conf, b, sizeof b) < 0 || !(mode = conf_find(b, "mode")) || atoi(mode) != 1) {
        say("audience refused: analog is not on");
        return 0;
    }
    return 1;
}

/* The last command counts. `seen` is the last picture asked for: audience stop goes back to it. */
static int take(want_t *w, want_t *seen) {
    static char b[65536];
    struct stat st;
    int got = 0;
    if (stat(F.cmd, &st) != 0) return 0;
    const int lock = files_lock(F.cmd);
    if (lock < 0) return 0;                     /* in the next round */
    if (st.st_size >= (off_t)sizeof b) say("a long command file, only its beginning is read");
    get(F.cmd, b, sizeof b);
    unlink(F.cmd);
    close(lock);
    for (char *save = NULL, *l = strtok_r(b, "\r\n", &save); l; l = strtok_r(NULL, "\r\n", &save)) {
        want_t n = parse(l);
        if (n.what == W_NOTHING) say("not understood: %.60s", l);
        else if (n.what == W_AUDIENCE && !audience_allowed()) continue;
        else if (n.what == W_AUDIENCE_STOP) {
            if (w->what != W_AUDIENCE) { say("audience stop: no audience"); continue; }
            *w = resume(seen);
            got = 1;
        } else {
            if (n.what == W_VIEW) *seen = n;
            *w = n;
            got = 1;
        }
    }
    return got;
}

/* ---- the child ---- */
/* What we and our children print goes to one file, opened by the UI; DJI's display library adds a line a second. In the
 * running service it reaches the file through logstamp.c, which keeps the file small itself; here stderr is the file
 * where the tests give it one. */
static void log_cap(int fd, off_t max) {
    struct stat s;
    if (fstat(fd, &s) == 0 && S_ISREG(s.st_mode) && s.st_size > max && ftruncate(fd, 0) == 0) lseek(fd, 0, SEEK_SET);
}

static pid_t spawn(const char *self, const want_t *w) {
    char mhz[16], req[24], exe[300];
    const ssize_t k = readlink(self, exe, sizeof exe - 1);      /* by its real name, for ps */
    if (k > 0) { exe[k] = 0; self = exe; }
    snprintf(mhz, sizeof mhz, "%d", w->mhz);
    snprintf(req, sizeof req, "%llx", (unsigned long long)w->req_id);
    const char *view[] = { self, "-f", mhz, "-s", F.status, "-n", w->name, NULL };
    const char *root = getenv("TG_RUN_ROOT");
    char run[300];
    snprintf(run, sizeof run, "%s/analog", root && *root ? root : TG_PATH_RUN);
    const char *aud[] = { self, "audience", F.dir, run, NULL };
    const char *scan[] = { self, "scan", w->live ? F.status : F.scan, w->common ? "common" : "all",
                           w->live ? "live" : NULL, w->live && w->req_id ? req : NULL, NULL };
    const pid_t us = getpid(), p = fork();
    if (p == 0) {
        prctl(PR_SET_PDEATHSIG, SIGTERM);       /* a killed service takes the picture with it */
        if (getppid() != us) _exit(127);        /* it was killed before that */
        logstamp_child();
        execv(self, (char *const *)(w->what == W_VIEW ? view : w->what == W_AUDIENCE ? aud : scan));
        _exit(127);
    }
    return p;
}

/* The panel's clock to its own rate, for a picture that could not do it. Where that fails it stays within the range
 * it is moved in until the next picture starts or the goggles do: no reason to keep the radio, so it is only said. */
static void clock_back(void) {
    if (trim_back() == -2) say("the panel's clock could not be put back: it stays as the picture left it");
}

/* A picture that was killed left the panel's clock as it had it and, in PAL on the Goggles N3, in DJI's 50 Hz mode. A child puts
 * the mode back: DJI's display library belongs in no process that has to go on. */
static const char *g_self;
static void panel_back(void) {
    if (TG_PANEL_FIXED) {
        const pid_t p = fork();
        if (p == 0) {
            logstamp_child();
            execl(g_self, g_self, "panel", (char *)NULL);
            _exit(127);
        }
        int st = -1;
        for (int64_t end = mono_ms() + PANEL_MS; p > 0 && waitpid(p, &st, WNOHANG) != p; usleep(10000))
            if (mono_ms() > end) { kill(p, SIGKILL); waitpid(p, &st, 0); break; }
        if (st) say("the panel's mode may not be what it was (%d)", st);
    }
    clock_back();
}

/* A picture that ends like this has put the panel back itself */
static int ended_well(int st) { return WIFEXITED(st) && (WEXITSTATUS(st) == 0 || WEXITSTATUS(st) == VIEW_RESTART); }

static void finish(pid_t p, int picture) {
    if (p <= 0) return;
    kill(p, SIGTERM);
    for (int64_t end = mono_ms() + QUIT_MS; mono_ms() < end; usleep(10000)) {
        int st;
        if (waitpid(p, &st, WNOHANG) != p) continue;
        if (picture && !ended_well(st)) panel_back();      /* it died on its way out */
        return;
    }
    say("pid %d does not stop; killing it", (int)p);
    kill(p, SIGKILL);
    waitpid(p, NULL, 0);
    if (picture) panel_back();
}

/* ---- the radio's park (load.c radio_hold, ddr.h) ---- */
/* DDR back, then whatever handled the crash before (the platform's crash dump, or the default), with the fault's own
 * siginfo */
static const int CRASH_SIGS[] = { SIGSEGV, SIGBUS, SIGILL, SIGFPE, SIGABRT };
static struct sigaction g_crash_old[sizeof CRASH_SIGS / sizeof *CRASH_SIGS];

static void on_crash(int sig, siginfo_t *info, void *uc) {
    ddr_back_crash();
    for (unsigned i = 0; i < sizeof CRASH_SIGS / sizeof *CRASH_SIGS; i++) {
        if (CRASH_SIGS[i] != sig) {
            continue;
        }
        const struct sigaction old = g_crash_old[i];
        sigaction(sig, &old, NULL);
        if (old.sa_flags & SA_SIGINFO) {
            old.sa_sigaction(sig, info, uc);
            return;
        }
        if (old.sa_handler != SIG_DFL && old.sa_handler != SIG_IGN) {
            old.sa_handler(sig);
            return;
        }
    }
    raise(sig);
}

static void crash_path(void) {
    struct sigaction a = { .sa_sigaction = on_crash, .sa_flags = SA_SIGINFO | SA_NODEFER };
    for (unsigned i = 0; i < sizeof CRASH_SIGS / sizeof *CRASH_SIGS; i++) {
        sigaction(CRASH_SIGS[i], &a, &g_crash_old[i]);
    }
}

/* DDR down, with the crash handler that puts it back installed the first time */
static void ddr_lower(void) {
    static int crash_set;
    if (!crash_set) {
        crash_path();
        crash_set = 1;
    }
    ddr_down();
}

typedef struct {
    int parked;                         /* the radio is held in reset (radio_hold) */
    int refused;                        /* radio_hold failed: no park until it is no longer asked for */
    want_t on;                          /* the channel in the parked status; W_NOTHING until a park's first round */
} park_t;
enum { PARK_HELD = 1, PARK_MOVED = 2 };

/* One round of the park: asked for by the request file, on a picture, with no O4 aircraft armed. ours: the radio is
 * ours and its last load did not fail (DJI's service may run otherwise). picture: the child is one (finish).
 * PARK_MOVED: the park began or ended, and the picture with it; PARK_HELD: parked, nothing more this round. */
static int park_step(park_t *k, int ours, const want_t *w, pid_t *child, int picture) {
    const int asked = access(F.want, F_OK) == 0;
    if (!asked) {
        k->refused = 0;
    }
    const int park = asked && ours && !k->refused && w->what == W_VIEW && access(F.flying, F_OK) != 0;
    int r = 0;
    if (park && !k->parked) {
        say("park: the picture ends, the radio is held in reset");
        finish(*child, picture);
        *child = 0;
        r = PARK_MOVED;
        if (access(F.flying, F_OK) == 0) {      /* armed while the picture ended */
            say("park: an O4 aircraft is armed, the picture starts again");
            return r;
        }
        k->parked = radio_hold() == 0;
        k->refused = !k->parked;
        if (k->refused) {
            say("park: the radio could not be held in reset, the picture starts again");
            return r;
        }
        ddr_lower();
    }
    if (k->parked && !park) {
        say("park: released, the radio starts again for the picture");
        k->parked = 0;
        r = PARK_MOVED;
    }
    if (!k->parked) {
        ddr_back();
        k->on.what = W_NOTHING;
        return r;
    }
    if (k->on.mhz != w->mhz || strcmp(k->on.name, w->name) != 0 || k->on.what != W_VIEW) {
        char t[128];
        snprintf(t, sizeof t, "state=parked\nlink=0\nvideo=0\nchannel=%s\nfreq_mhz=%d\n", w->name, w->mhz);
        if (put(F.status, t) == 0) {
            k->on = *w;                 /* else again in the next round */
        }
    }
    return r | PARK_HELD;
}

/* ms since the child wrote it, or since it started. By when we saw the file change, not by its time: the goggles' clock
 * jumps when they learn the time. */
static int64_t status_age(int64_t since) {
    static struct timespec was;
    static int64_t at;
    struct stat st;
    if (stat(F.status, &st) == 0 && (st.st_mtim.tv_sec != was.tv_sec || st.st_mtim.tv_nsec != was.tv_nsec)) {
        was = st.st_mtim;
        at = mono_ms();
    }
    return mono_ms() - (at > since ? at : since);
}

/* What the picture says of its channel. Between a clear yes and a clear no it is not known, nor without a picture. */
typedef enum { SIGNAL_UNKNOWN, SIGNAL_NONE, SIGNAL_THERE } signal_t;
static signal_t signal_now(int viewing, int64_t since) {
    char b[512];
    if (!viewing || status_age(since) > STALE_MS || get(F.status, b, sizeof b) <= 0) return SIGNAL_UNKNOWN;
    if (strncmp(b, "state=viewing\n", 14) != 0) return SIGNAL_UNKNOWN;
    if (strstr(b, "\nlink=1\n")) return SIGNAL_THERE;
    return strstr(b, "\nlink=0\nvideo=0\n") ? SIGNAL_NONE : SIGNAL_UNKNOWN;
}

/* DJI's 2.4 GHz module: quiet while analog is on. It also keeps the time the goggles start with, and a newly set one gets
 * there only through its agent, which DJI's service asks every 3 s until it runs (measured). So a set brings the module
 * back for a moment, but not while someone may be flying. */
typedef struct {
    int64_t clock;      /* CLOCK_MS at the last look */
    int64_t on;         /* back on since, 0: quiet */
    int64_t none;       /* no signal since, 0: there is one, or it is not known */
    int seen;           /* there was a signal since analog started */
    int refused;        /* it could not be made quiet and stays on */
    enum { SAVED, MAYBE, SET } time;    /* maybe: a set just before analog. The first quiet waits for it, nothing is woken */
} module_t;

static void module_step(module_t *m, int ready, signal_t signal) {
    const int64_t now = mono_ms(), clock = CLOCK_MS(), step = clock - m->clock;
    m->clock = clock;
    if (step >= SET_MS || step <= -SET_MS) {
        say("the clock was set");
        m->time = SET;
        if (m->on) m->on = now;
    }
    if (signal == SIGNAL_THERE) m->seen = 1;
    if (signal != SIGNAL_NONE) m->none = 0;
    else if (!m->none) m->none = now;
    if (!ready || m->refused) return;

    if (!m->on) {
        if (m->time != SET || !m->none || (m->seen && now - m->none < CALM_MS)) return;
        say("the 2.4 GHz module is back on for the new time");
        gfsk_back();
        m->on = now;
        return;
    }
    if (now - m->on < (signal == SIGNAL_THERE ? WAKE_MS : SAVE_MS) && m->time != SAVED) return;
    if (SERVICE_UP_MS() < TG_GFSK_UP_MS) return;
    if (now - m->on >= SAVE_MS && gfsk_agent_runs()) m->time = SAVED;     /* another mod may have stopped it before analog */
    m->refused = gfsk_quiet() != 0;
    m->on = 0;
    say(m->refused ? "the 2.4 GHz module stays on" : "the 2.4 GHz module is quiet");
}

/* Gave up: the next start of the goggles should not try again by itself */
static void forget_mode(void) {
    const int lock = files_lock(F.conf);
    if (lock < 0) return;
    if (files_missing(F.cmd)) files_mode_locked(F.conf, 0, 0);
    close(lock);
}

static int same_boot(void) {
    char a[64], b[64];
    return get("/proc/sys/kernel/random/boot_id", a, sizeof a) > 0 && get(F.radio, b, sizeof b) > 0 && !strcmp(a, b);
}

static int ours(void) {                 /* before the radio is touched */
    char a[64];
    get("/proc/sys/kernel/random/boot_id", a, sizeof a);
    return put(F.radio, a);
}

static int list_open(void) {
    const int fd = open(F.list, O_RDWR | O_CLOEXEC);
    if (fd < 0) return 0;
    const int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    close(fd);
    return held;
}

int service(const char *dir, const char *self, const char *hook, volatile int *stop) {
    want_t want = { .what = W_NOTHING }, now = want, seen = want;
    pid_t child = 0;
    int picture = 0;                    /* a command clears now.what before the old child is stopped */
    int fails = 0, rc = 0, paused = 0, taken, unfit = 0, deaf = 0;   /* unfit: the last load failed; deaf: an audience got no samples */
    int live_had_list = 0, live_lost = 0;
    park_t pk = { .on = { .what = W_NOTHING } };
    /* spent: since its load the radio streamed 20 MHz, or gave a search nothing. A 10 MHz stream then gets no samples
     * until the radio is loaded again. */
    int spent;
    int64_t since = 0;
    struct { char *p; const char *n; } names[] = { { F.cmd, "analog.cmd" }, { F.status, "analog.status" },
        { F.scan, "scan-results.txt" }, { F.conf, "analog.conf" }, { F.radio, SERVICE_RADIO }, { F.flying, FILES_FLYING }, { F.lock, SERVICE_LOCK }, { F.list, SERVICE_LIST },
        { F.want, TG_POWER_REQUEST_FILE }, { F.ddr, TG_POWER_DDR_SAVED } };
    snprintf(F.dir, sizeof F.dir, "%s", dir);
    g_self = self;
    for (unsigned i = 0; i < sizeof names / sizeof *names; i++) snprintf(names[i].p, sizeof F.cmd, "%s/%s", dir, names[i].n);

    const int lock = open(F.lock, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    int held = -1;                      /* who only looks whether a service runs holds it for a moment too */
    for (int i = 0; lock >= 0 && i < 20 && (held = flock(lock, LOCK_EX | LOCK_NB)) < 0; i++) usleep(10000);
    if (held < 0) {
        if (lock >= 0) close(lock);
        return 0;
    }
    logstamp_start(lock);               /* only the admitted service may reset the logs */
    ddr_init(SERVICE_DDR, F.ddr, "/proc/sys/kernel/random/boot_id", TG_POWER_DDR_HZ);
    ddr_recover();
    taken = same_boot();                /* by a service that was killed: its child may still be there */
    if (!taken) unlink(F.radio);
    spent = taken;                      /* how a killed service's child streamed is not known */

    module_t module = { .clock = CLOCK_MS(), .on = mono_ms(), .seen = taken, .time = MAYBE };
    while (!*stop) {
        int moved = 0;
        log_cap(STDERR_FILENO, TG_LIMIT_LOG_BYTES);
        if (take(&want, &seen)) { fails = 0; say("asked for %s", want.what == W_VIEW ? want.name : want.what == W_SCAN ? (want.live ? "live spectrum" : "a search") : want.what == W_AUDIENCE ? "the audience" : "digital"); now.what = W_NOTHING; }
        if (want.what == W_DIGITAL || want.what == W_NOTHING) break;
        module_step(&module, taken && !unfit, signal_now(child && now.what == W_VIEW, since));

        const int parking = park_step(&pk, taken && !unfit, &want, &child, picture);
        if (parking & PARK_MOVED) {
            now.what = W_NOTHING;
            paused = 0;                 /* a list still open on release pauses anew */
        }
        if (parking & PARK_HELD) {
            usleep(POLL_MS * 1000);
            continue;
        }

        if (want.what == W_VIEW && list_open()) {
            if (child || !paused) { finish(child, picture); child = 0; now.what = W_NOTHING; state("paused"); }
            paused = 1;
            usleep(POLL_MS * 1000);
            continue;
        }
        paused = 0;
        if (now.what == W_NOTHING) {
            finish(child, picture);
            child = 0;
            state("starting");
            const int stock = !taken;
            /* the last gate, whoever asked; after a failed load too, which may have left DJI's service running */
            if ((stock || unfit) && access(F.flying, F_OK) == 0) {
                say("an O4 aircraft is armed: the radio stays with it");
                forget_mode();
                break;
            }
            if (ours() < 0) { say("%s: %s", F.radio, strerror(errno)); rc = 1; break; }
            taken = 1;
            analog_settings_t set;
            settings_read(SERVICE_SETTINGS, &set);
            const int wide = (want.what == W_VIEW || want.what == W_AUDIENCE) && set.wide;   /* a search is always 10 MHz (radio.h); the audience streams the picture's bandwidth */
            if (stock || unfit || fails >= 2 || !radio_hooked() || (spent && !wide) || deaf) {
                say(spent && !wide ? "loading the radio again for 10 MHz" : "loading the radio");
                if ((unfit = radio_load(hook, stop) < 0)) {
                    if (*stop) break;
                    if (++fails >= MAX_FAILS) { rc = 1; break; }
                    continue;
                }
                spent = deaf = 0;
            }
            if (want.what == W_SCAN) state("searching");
            else if (want.what == W_AUDIENCE) state("audience");
            if ((child = spawn(self, &want)) < 0) { child = 0; rc = 1; break; }
            picture = want.what == W_VIEW;
            spent |= wide;
            now = want;
            live_had_list = want.what == W_SCAN && want.live && list_open();
            live_lost = 0;
            since = mono_ms();
        }
        int st;
        if (child && waitpid(child, &st, WNOHANG) == child) {
            child = 0;
            moved = 1;
            if (now.what == W_VIEW && !ended_well(st)) panel_back();    /* it died */
            if (now.what == W_SCAN && WIFEXITED(st) && WEXITSTATUS(st) == 0) state("searched");     /* and wait for the choice */
            else if (now.what == W_SCAN && now.live && WIFEXITED(st) && WEXITSTATUS(st) == SCAN_NO_IPC) {
                /* Spectrum snapshot IPC failure is not a radio fault; keep saved analog mode intact. */
                say("live spectrum output unavailable");
                put(F.status, "state=searched\nlive_error=1\nlink=0\n");
            } else if (now.what == W_AUDIENCE && WIFEXITED(st) && WEXITSTATUS(st) == 0) {
                say("the audience ended: back to the picture");
                want = resume(&seen);       /* a pick is in analog.cmd already and takes over next round */
                now.what = W_NOTHING;
            } else if (now.what == W_VIEW && WIFEXITED(st) && WEXITSTATUS(st) == VIEW_RESTART) {
                say("a setting changed: the picture starts again");
                now.what = W_NOTHING;
            } else {
                if (mono_ms() - since > STEADY_MS) fails = 0;
                fails++;
                if ((now.what == W_SCAN || now.what == W_AUDIENCE) && WIFEXITED(st) && WEXITSTATUS(st) == SCAN_DEAF) { spent = 1; deaf = now.what == W_AUDIENCE; }
                const char *kind = now.what == W_VIEW ? "picture" : now.what == W_AUDIENCE ? "audience" : "search";
                if (WIFSIGNALED(st)) say("the %s died of signal %d (%d)", kind, WTERMSIG(st), fails);
                else say("the %s ended with %d (%d)", kind, WEXITSTATUS(st), fails);
                if (fails >= MAX_FAILS) {
                    if (now.what != W_AUDIENCE) { rc = 1; break; }
                    say("the audience keeps failing: back to the picture");     /* a spectator's view is not worth analog */
                    want = resume(&seen);
                    fails = 0;
                }
                now.what = W_NOTHING;
            }
        } else if (child && now.what == W_SCAN && now.live && (now.req_id != 0 || live_had_list)) {
            if (!list_open()) {
                if (++live_lost >= 2) {
                    say("live spectrum requester gone: stopping sweep");
                    finish(child, 0);
                    child = 0;
                    state("searched");
                }
            } else {
                live_lost = 0;
            }
        } else if (child && (now.what == W_VIEW || now.what == W_AUDIENCE) && status_age(since) > STALE_MS) {
            say(now.what == W_VIEW ? "the picture hangs" : "the audience hangs");
            kill(child, SIGKILL);       /* seen as died in the next round */
        }
        if (!moved) usleep((now.what == W_AUDIENCE ? SERVICE_MS(20) : POLL_MS) * 1000);
    }
    if (taken) gfsk_back();             /* first: it takes no time, and tgd may not leave us any */
    ddr_back();
    if (capture_full(0) == CAPTURE_CHANGED) say("DJI's screen capture is as it was");      /* the UI ended while recording */
    finish(child, picture);
    if (taken) clock_back();            /* digital gets the panel's clock as it was, whatever became of the picture */
    if (taken && unfit && access(F.flying, F_OK) == 0) say("the radio is put back once the aircraft is disarmed");    /* entry.c sees to it */
    else if (taken) {
        say(rc ? "giving up, back to digital" : "back to digital");
        if (radio_stock(!*stop) == 0) unlink(F.radio);
        else rc = 1;
    }
    capture_full(0);                    /* again: until here the UI could start another, and the first may have failed */
    if (rc) forget_mode();
    state(rc ? "failed" : "digital");
    logstamp_stop();
    close(lock);
    return rc;
}
