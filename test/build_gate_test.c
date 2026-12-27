// SPDX-License-Identifier: AGPL-3.0-or-later
/* The mod's start (tg_mod_init) on another firmware build: nothing starts, so no code that knows offsets into DJI's
 * objects (power_watch.c's buzzer, stock_ui.c, ...) ever runs. */
#define _GNU_SOURCE
#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static const char *g_prop;              /* what /system/build.prop says; NULL: it cannot be read */
static int fake_open(const char *path, int flags, ...)
{
    (void)flags;
    int p[2];
    if (strcmp(path, "/system/build.prop") != 0 || !g_prop || pipe(p) != 0) return -1;
    const ssize_t n = write(p[1], g_prop, strlen(g_prop));
    close(p[1]);
    return n < 0 ? -1 : p[0];
}
#define open fake_open
#define mkdir(path, mode) ((void)0)
#include "../aircraft_switch.c"
#undef open
#undef mkdir

static int entries;
int analog_entry_start(const tg_host *host) { (void)host; entries++; return 0; }
void record_start(const tg_host *host) { (void)host; }
void playback_start(const tg_host *host, const char *dir) { (void)host; (void)dir; }
void see_through_start(const tg_host *host) { (void)host; }
void clip_poll_start(const tg_host *host) { (void)host; }
void stock_ui_start(const tg_host *host) { (void)host; }
void stock_ui_no_lookup(void) {}
int stock_ui_analog(void) { return 0; }
void stock_ui_row(int row) { (void)row; }
int stock_ui_flying(void) { return 0; }
void stock_ui_refuse(void) {}
void *stock_ui_icon(void) { return NULL; }

static void quiet(char level, const char *component, const char *fmt, ...) { (void)level; (void)component; (void)fmt; }

static int starts(const char *prop)
{
    static const tg_host host = { .mod_id = "analog", .log = quiet };
    g_prop = prop;
    entries = 0;
    return tg_mod_init(&host) == 0 ? entries : -1;
}

int main(void)
{
    int fails = 0;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL: %s\n", msg); fails++; } } while (0)
    CHECK(starts("ro.product.name=x\nro.build.version.incremental=" TG_STOCK_MENU_BUILD "\n") == 1, "the known build starts");
    CHECK(starts("ro.build.version.incremental=99999\n") == 0, "another build starts nothing");
    CHECK(starts("") == 0 && starts(NULL) == 0, "an empty or unreadable build.prop starts nothing");
    if (!fails) puts("ok");
    return fails != 0;
}
