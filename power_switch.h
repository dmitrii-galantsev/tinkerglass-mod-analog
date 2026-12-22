// SPDX-License-Identifier: AGPL-3.0-or-later
/* The power test switch (contract power.test_switch, README.md "Power test switch"): words in a RAM file that force
 * levers for the bench, without the idle detector. The same words in the request file (contract power.request_file)
 * are what the idle detector asks of the service. The service (view/service.c) reads park and ddr, the UI's entry
 * worker (power_watch.c) idle, panel, warn, nohold and fast. */
#ifndef ANALOG_POWER_SWITCH_H
#define ANALOG_POWER_SWITCH_H
#include <fcntl.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#define POWER_FAST_PARK_MIN 1
#define POWER_FAST_OFF_MIN  5

enum {
    POWER_PARK = 1,             /* the picture ends and the radio is held in reset (load.c radio_hold) */
    POWER_DDR = 2,              /* DDR's clock down while parked */
    POWER_IDLE = 4,             /* L4: DJI's own idle states (screensaver, away) may run */
    POWER_PANEL = 8,            /* L5: panels off through DJI's backlight control (stock_ui.c) */
    POWER_WARN = 16,            /* the warning before a power-off, played once and then cancelled (warn.h) */
    POWER_NOHOLD = 32,          /* the detector ignores DJI's own busy reasons (a PC on USB): the bench's goggles live there */
    POWER_FAST = 64,            /* the bench's tiers: the settings that are on act as park 1 min, power-off 5 min */
    POWER_UNKNOWN = 1 << 30     /* a word nobody knows */
};

static inline int power_word(const char *w, size_t n)
{
    static const struct { const char *name; int bit; } WORDS[] = {
        { "park", POWER_PARK }, { "ddr", POWER_DDR }, { "idle", POWER_IDLE }, { "panel", POWER_PANEL }, { "warn", POWER_WARN },
        { "nohold", POWER_NOHOLD }, { "fast", POWER_FAST },
    };
    for (size_t i = 0; i < sizeof WORDS / sizeof *WORDS; i++) {
        if (strlen(WORDS[i].name) == n && !strncmp(WORDS[i].name, w, n)) return WORDS[i].bit;
    }
    return POWER_UNKNOWN;
}

/* Words separated by spaces, tabs, commas or new lines */
static inline int power_parse(const char *text)
{
    static const char GAP[] = " \t\r\n,";
    int bits = 0;
    const char *p = text;
    while (*p) {
        if (strchr(GAP, *p)) {
            p++;
            continue;
        }
        size_t n = 0;
        while (p[n] && !strchr(GAP, p[n])) {
            n++;
        }
        bits |= power_word(p, n);
        p += n;
    }
    return bits;
}

typedef struct { int bits; dev_t dev; ino_t ino; struct timespec mtime; } power_switch_t;

/* The switch as it is now; no file is no lever. `at` tells one writing of the file from the next. */
static inline power_switch_t power_switch_read(const char *path)
{
    power_switch_t s = { 0 };
    char b[128];
    struct stat st;
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return s;
    if (fstat(fd, &st) == 0) {
        s.dev = st.st_dev;
        s.ino = st.st_ino;
        s.mtime = st.st_mtim;
    }
    const ssize_t k = read(fd, b, sizeof b - 1);
    close(fd);
    b[k > 0 ? k : 0] = 0;
    s.bits = power_parse(b);
    return s;
}

/* The same writing of the file */
static inline int power_switch_same(const power_switch_t *a, const power_switch_t *b)
{
    return a->dev == b->dev && a->ino == b->ino && a->mtime.tv_sec == b->mtime.tv_sec && a->mtime.tv_nsec == b->mtime.tv_nsec;
}
/* L4 (stock_ui.c): DJI's suspend timeout as DeviceDebugSuspendTimeout_OnGetValue gives it, in ms. DJI sets the
 * IdleManager's timer from it in ms (its default 180000, UserSettings suspend_timeout); the menu's choices are 1 to
 * 600 s, so a value up to 600 is taken as seconds. -1: neither. */
static inline long power_suspend_ms(long raw)
{
    if (raw >= 1000 && raw <= 600000) {
        return raw;
    }
    if (raw >= 1 && raw <= 600) {
        return raw * 1000;
    }
    return -1;
}

/* L5 (stock_ui.c) released: whether the panels go back on. DJI keeps them off while it says away (its proximity), as
 * its own IdleManager does; away not known (`away` < 0): on, as before the lever. */
static inline int power_panels_back_on(int away)
{
    return away <= 0;
}

#define POWER_IDLE_HOLD_MAX_MS 150000
#define POWER_IDLE_MARGIN_MS   30000

/* How long one of DJI's idle states may last under analog, 0: the lever must stay off */
static inline long power_idle_hold_ms(long suspend_ms)
{
    if (suspend_ms <= POWER_IDLE_MARGIN_MS) {
        return 0;
    }
    const long hold = suspend_ms - POWER_IDLE_MARGIN_MS;
    return hold < POWER_IDLE_HOLD_MAX_MS ? hold : POWER_IDLE_HOLD_MAX_MS;
}
#endif
