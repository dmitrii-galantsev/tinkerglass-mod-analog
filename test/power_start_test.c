// SPDX-License-Identifier: AGPL-3.0-or-later
/* The power settings are read at the UI's start although other modules export tg_mod_changed too (core.display, the
 * Sounds mod): the loader dlopens every module RTLD_GLOBAL, so a call of analog's own exported tg_mod_changed from inside
 * analog would reach the one loaded first. Built three times (power_watch.test.ts): OTHER, that first module; MOD,
 * power_watch.c built as the build builds analog.so (-fPIC -fvisibility=hidden); and the program, which loads both as
 * the loader does and sends the loader's notices to MOD's own tg_mod_changed. */
#if defined(POWER_START_OTHER)

__attribute__((visibility("default"))) void tg_mod_changed(int what) { (void)what; }

#elif defined(POWER_START_MOD)

#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "tg.h"

static void *no_sym(const char *name)
{
    (void)name;
    return NULL;
}
static int no_off(const tg_host *h)
{
    (void)h;
    return -1;
}
static char g_dir[64];
#define POWER_WATCH_SYM(name) no_sym(name)
#define POWER_WATCH_AU_SYM(name) no_sym(name)
#define POWER_WATCH_RUN g_dir
#define POWER_WATCH_NOW() 0
#define POWER_OFF(h) no_off(h)
#define POWER_WATCH_NOHOLD "/nonexistent"
#define POWER_WATCH_THREADS 0
#include "../power_watch.c"
#include "../idle.c"

int stock_ui_flying(void) { return 0; }
int stock_ui_dji_busy(void) { return 0; }
int record_runs(void) { return 0; }

static char g_log[4096];
static size_t g_log_n;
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

static int fake_cfg(const char *mod, const char *key, char *out, int outlen)
{
    if (mod) {
        return -1;
    }
    if (!strcmp(key, "power_save")) {
        return snprintf(out, (size_t)outlen, "10 min");
    }
    if (!strcmp(key, "power_volume")) {
        return snprintf(out, (size_t)outlen, "%d", g_vol);
    }
    return snprintf(out, (size_t)outlen, "Off");
}

/* The UI's start with Power save stored as 10 min, and its first round; the log so far */
__attribute__((visibility("default"))) const char *probe_start(void)
{
    static const tg_host host = { .mod_id = "analog", .log = fake_log, .cfg_get = fake_cfg };
    snprintf(g_dir, sizeof g_dir, "/tmp/tg-power-start-XXXXXX");
    if (!mkdtemp(g_dir)) {
        return "";
    }
    power_watch_start(&host, g_dir);
    power_watch_step(1, "");
    rmdir(g_dir);
    return g_log;
}

__attribute__((visibility("default"))) void probe_volume(int v) { g_vol = v; }

#else

#include <dlfcn.h>
#include <stdio.h>
#include <string.h>

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

int main(int argc, char **argv)
{
    if (argc != 3) {
        return 2;
    }
    void *other = dlopen(argv[1], RTLD_NOW | RTLD_GLOBAL);
    void *mod = dlopen(argv[2], RTLD_NOW | RTLD_GLOBAL);
    if (!other || !mod) {
        printf("FAIL dlopen: %s\n", dlerror());
        return 1;
    }
    const char *(*start)(void) = NULL;
    void (*volume)(int) = NULL;
    void (*changed)(int) = NULL;
    *(void **)&start = dlsym(mod, "probe_start");
    *(void **)&volume = dlsym(mod, "probe_volume");
    *(void **)&changed = dlsym(mod, "tg_mod_changed");
    if (!start || !volume || !changed) {
        printf("FAIL dlsym\n");
        return 1;
    }
    const char *log = start();
    CHECK(strstr(log, "idle detector on: park 10 min") != NULL, "Power save stored before the start runs from the start:\n%s", log);
    volume(100);
    changed(1);
    CHECK(strstr(log, "Warning volume 100 %") != NULL, "the first change of Warning volume after the start is seen:\n%s", log);
    printf("%s: %d checks, %d failed\n", g_fail ? "FAIL" : "ok", g_checks, g_fail);
    return g_fail != 0;
}

#endif
