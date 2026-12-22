// SPDX-License-Identifier: AGPL-3.0-or-later
/* The power-off on dji_glasses' own sysmode client: level 6 (the power key's) on the handle the client lookup gives, a
 * refusal without one. */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static long g_handle = 0x5a5a;          /* what sysmode_get_lpc_client_handle answers */
static unsigned g_asked_for;
static long g_level_handle;
static unsigned g_level;
static int g_timeout = -1, g_levels, g_missing;

static long fake_client(unsigned int host_id)
{
    g_asked_for = host_id;
    return g_handle;
}

static int fake_level(long handle, unsigned int level, int timeout_s)
{
    g_levels++;
    g_level_handle = handle;
    g_level = level;
    g_timeout = timeout_s;
    return 0;
}

static void *fake_sym(const char *name)
{
    if (g_missing) {
        return NULL;
    }
    if (!strcmp(name, "sysmode_get_lpc_client_handle")) {
        return (void *)fake_client;
    }
    if (!strcmp(name, "sysmode_set_system_power_level")) {
        return (void *)fake_level;
    }
    return NULL;
}

#define POWER_OFF_SYM(name) fake_sym(name)
#include "../power_off.c"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static char g_log[4096];
static void fake_log(char level, const char *component, const char *fmt, ...)
{
    (void)level;
    (void)component;
    va_list a;
    va_start(a, fmt);
    vsnprintf(g_log, sizeof g_log, fmt, a);
    va_end(a);
}

int main(void)
{
    static const tg_host host = { .mod_id = "analog", .log = fake_log };
    CHECK(power_off_request(&host) == 0, "the request goes through");
    CHECK(g_asked_for == 0x1c00 && g_level_handle == 0x5a5a && g_level == 6 && g_timeout == 0,
          "dji_glasses' client 0x1c00, level 6, no wait: got 0x%x %ld %u %d", g_asked_for, g_level_handle, g_level, g_timeout);
    CHECK(strstr(g_log, "system power level 6 gave 0") != NULL, "logged: %s", g_log);

    g_handle = 0;
    g_levels = 0;
    CHECK(power_off_request(&host) == -1 && g_levels == 0 && strstr(g_log, "no sysmode client 0x1c00"),
          "no client yet: refused, nothing asked (%s)", g_log);

    g_missing = 1;
    CHECK(power_off_request(&host) == -1 && g_levels == 0 && strstr(g_log, "calls are missing"), "no library: refused");

    printf("%s: %d checks, %d failed\n", g_fail ? "FAIL" : "ok", g_checks, g_fail);
    return g_fail != 0;
}
