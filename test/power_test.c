// SPDX-License-Identifier: AGPL-3.0-or-later
/* The power test switch's words, the warning's beeps, standby's verdict, and the clocks put back on every way out. */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "../power_switch.h"
#include "../warn.h"
#include "../view/standby.h"
#include "../view/power.c"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void put_file(const char *p, const char *t)
{
    FILE *f = fopen(p, "w");
    if (!f) {
        g_fail++;
        return;
    }
    fputs(t, f);
    fclose(f);
}

static int reads(const char *p, const char *t)
{
    char b[128];
    return clk_get(p, b, sizeof b) >= 0 && !strcmp(b, t);
}

static void words(void)
{
    CHECK(power_parse("") == 0 && power_parse(" \n") == 0, "nothing is no lever");
    CHECK(power_parse("standby\n") == POWER_STANDBY, "echo standby");
    CHECK(power_parse("standby cpu,ddr\tidle\npanel warn") == (POWER_STANDBY | POWER_CPU | POWER_DDR | POWER_IDLE | POWER_PANEL | POWER_WARN),
          "every word, any separator");
    CHECK(power_parse("standbyx") == POWER_UNKNOWN && power_parse("stand") == POWER_UNKNOWN, "only whole words");
    CHECK(power_parse("radio-off") == POWER_RADIO_OFF, "the reserved one is known, to be refused");

    put_file("switch", "standby\n");
    const power_switch_t a = power_switch_read("switch");
    const power_switch_t b = power_switch_read("switch");
    CHECK(a.bits == POWER_STANDBY && power_switch_same(&a, &b), "read twice: the same writing");
    usleep(20000);
    put_file("switch", "standby\n");
    const power_switch_t c = power_switch_read("switch");
    CHECK(!power_switch_same(&a, &c), "written again: another writing, the same words");
    unlink("switch");
    const power_switch_t none = power_switch_read("switch");
    CHECK(none.bits == 0, "no file: no lever");
}

static void beeps(void)
{
    const int64_t want[] = { 0, 10000, 20000, 30000, 40000, 50000, 52000, 54000, 56000, 58000 };
    CHECK(warn_beeps(60000) == 10, "ten beeps in 60 s, got %d", warn_beeps(60000));
    for (int k = 0; k < 10; k++) {
        CHECK(warn_beep_ms(k, 60000) == want[k], "beep %d at %lld", k, (long long)warn_beep_ms(k, 60000));
    }
    CHECK(warn_beep_ms(10, 60000) < 0 && warn_beep_ms(-1, 60000) < 0, "none outside");
    CHECK(warn_beeps(10000) == 5 && warn_beep_ms(0, 10000) == 0, "a short warning is all fast beeps");
}

static void suspend_timeout(void)
{
    CHECK(power_suspend_ms(180000) == 180000 && power_suspend_ms(180) == 180000, "DJI's default, in ms or in s");
    CHECK(power_suspend_ms(0) < 0 && power_suspend_ms(-5) < 0 && power_suspend_ms(700) < 0 && power_suspend_ms(600001) < 0,
          "anything else is not a timeout");
    CHECK(power_idle_hold_ms(180000) == 150000 && power_idle_hold_ms(60000) == 30000, "150 s at most, 30 s under the timeout");
    CHECK(power_idle_hold_ms(30000) == 0 && power_idle_hold_ms(1000) == 0, "a short timeout keeps the lever off");
}

static void verdict(void)
{
    CHECK(standby_hits(0, 469, 470) == 0 && standby_hits(1, 100, 470) == 0, "under the lines: none, and the count starts over");
    CHECK(standby_hits(0, 470, 470) == 1 && standby_hits(1, 900, 470) == STANDBY_HITS, "two in a row make a signal");
}

static void sysfs(void)
{
    mkdir("cpu", 0755);
    put_file("cpu/gov", "userspace\n");
    put_file("cpu/set", "1200000\n");
    put_file("cpu/cur", "1200000\n");
    put_file("boot", "b-1\n");
    unlink("cpu.saved");
    power_clock_init(POWER_CLK_CPU, "cpu/gov", "cpu/set", "cpu/cur", "cpu.saved", "boot", 800000);
}

static void clocks(void)
{
    sysfs();
    CHECK(power_down(POWER_CLK_CPU) == 0 && reads("cpu/set", "800000\n") && reads("cpu.saved", "b-1\n1200000\n"), "down, the old value kept");
    CHECK(power_down(POWER_CLK_CPU) == 0 && power_is_down(POWER_CLK_CPU), "down twice: once");
    CHECK(power_back(POWER_CLK_CPU) == 0 && reads("cpu/set", "1200000\n") && access("cpu.saved", F_OK) != 0, "back, nothing kept");
    CHECK(power_back(POWER_CLK_CPU) == 0, "back when not down: nothing");

    power_down(POWER_CLK_CPU);
    put_file("cpu/set", "800000\n");
    power_back_crash();
    CHECK(reads("cpu/set", "1200000\n"), "the crash handler's write");

    sysfs();
    put_file("cpu/gov", "performance\n");
    CHECK(power_down(POWER_CLK_CPU) == 1 && reads("cpu/set", "1200000\n") && access("cpu.saved", F_OK) != 0, "not userspace: alone");
    sysfs();
    put_file("cpu/set", "600000\n");
    CHECK(power_down(POWER_CLK_CPU) == 1 && reads("cpu/set", "600000\n"), "already lower: alone");
    sysfs();
    power_clock_init(POWER_CLK_CPU, "cpu/gov", "cpu/set", "cpu/cur", "cpu.saved", "boot", 0);
    CHECK(power_down(POWER_CLK_CPU) == 1 && reads("cpu/set", "1200000\n"), "no value for these goggles: alone");
    sysfs();
    power_clock_init(POWER_CLK_CPU, "cpu/gov", "cpu/set", "cpu/cur", "nodir/cpu.saved", "boot", 800000);
    CHECK(power_down(POWER_CLK_CPU) == -1 && reads("cpu/set", "1200000\n"), "no way back: not lowered");

    sysfs();
    put_file("cpu/set", "800000\n");
    put_file("cpu.saved", "b-1\n1200000\n");
    power_recover(POWER_CLK_CPU);
    CHECK(reads("cpu/set", "1200000\n") && access("cpu.saved", F_OK) != 0, "a killed service's clock, this boot: back");
    put_file("cpu/set", "800000\n");
    put_file("cpu.saved", "b-0\n1200000\n");
    power_recover(POWER_CLK_CPU);
    CHECK(reads("cpu/set", "800000\n") && access("cpu.saved", F_OK) != 0, "another boot's: only dropped");
}

int main(void)
{
    char dir[] = "/tmp/tg-power-XXXXXX";
    if (!mkdtemp(dir) || chdir(dir) != 0) {
        return 1;
    }
    words();
    beeps();
    verdict();
    suspend_timeout();
    clocks();
    char c[64];
    snprintf(c, sizeof c, "rm -rf %s", dir);
    if (system(c) != 0) {
        g_fail++;
    }
    printf("%s: %d checks, %d failed\n", g_fail ? "FAIL" : "ok", g_checks, g_fail);
    return g_fail != 0;
}
