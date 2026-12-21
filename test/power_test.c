// SPDX-License-Identifier: AGPL-3.0-or-later
/* The power test switch's words, the warning's beeps, DJI's suspend timeout, and DDR put back on every way out. */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "../power_switch.h"
#include "../warn.h"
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
    CHECK(power_parse("park\n") == POWER_PARK, "echo park");
    CHECK(power_parse("park,ddr\tidle\npanel warn") == (POWER_PARK | POWER_DDR | POWER_IDLE | POWER_PANEL | POWER_WARN),
          "every word, any separator");
    CHECK(power_parse("parks") == POWER_UNKNOWN && power_parse("par") == POWER_UNKNOWN, "only whole words");
    CHECK(power_parse("standby cpu") == POWER_UNKNOWN, "round 1's levers are gone");

    put_file("switch", "park\n");
    const power_switch_t a = power_switch_read("switch");
    const power_switch_t b = power_switch_read("switch");
    CHECK(a.bits == POWER_PARK && power_switch_same(&a, &b), "read twice: the same writing");
    usleep(20000);
    put_file("switch", "park\n");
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

static void panels(void)
{
    CHECK(!power_panels_back_on(1), "released in DJI's away: the panels stay off");
    CHECK(power_panels_back_on(0) && power_panels_back_on(-1), "near, or not known: back on");
}

static void suspend_timeout(void)
{
    CHECK(power_suspend_ms(180000) == 180000 && power_suspend_ms(180) == 180000, "DJI's default, in ms or in s");
    CHECK(power_suspend_ms(0) < 0 && power_suspend_ms(-5) < 0 && power_suspend_ms(700) < 0 && power_suspend_ms(600001) < 0,
          "anything else is not a timeout");
    CHECK(power_idle_hold_ms(180000) == 150000 && power_idle_hold_ms(60000) == 30000, "150 s at most, 30 s under the timeout");
    CHECK(power_idle_hold_ms(30000) == 0 && power_idle_hold_ms(1000) == 0, "a short timeout keeps the lever off");
}

static void sysfs(void)
{
    mkdir("cpu", 0755);
    put_file("cpu/gov", "userspace\n");
    put_file("cpu/set", "1200000\n");
    put_file("cpu/cur", "1200000\n");
    put_file("boot", "b-1\n");
    unlink("cpu.saved");
    power_clock_init(POWER_CLK_DDR, "cpu/gov", "cpu/set", "cpu/cur", "cpu.saved", "boot", 800000);
}

/* A write back that keeps failing is said once, not every round */
static void a_failed_restore_is_said_once(void)
{
    if (geteuid() == 0) {
        return;                         /* root writes a read-only file: no failure to make */
    }
    sysfs();
    if (power_down(POWER_CLK_DDR) != 0) {
        g_fail++;
        return;
    }
    chmod("cpu/set", 0444);
    fflush(stderr);
    const int was = dup(STDERR_FILENO);
    const int fd = open("err.txt", O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (was < 0 || fd < 0) {
        g_fail++;
        return;
    }
    dup2(fd, STDERR_FILENO);
    close(fd);
    const int r1 = power_back(POWER_CLK_DDR);
    const int r2 = power_back(POWER_CLK_DDR);
    const int r3 = power_back(POWER_CLK_DDR);
    dup2(was, STDERR_FILENO);
    close(was);
    char b[1024];
    clk_get("err.txt", b, sizeof b);
    int lines = 0;
    for (const char *c = b; *c; c++) {
        lines += *c == '\n';
    }
    CHECK(r1 == -1 && r2 == -1 && r3 == -1 && lines == 1 && power_is_down(POWER_CLK_DDR), "three failures, one line: got %d", lines);
    chmod("cpu/set", 0644);
    CHECK(power_back(POWER_CLK_DDR) == 0 && reads("cpu/set", "1200000\n"), "then back");
}

static void clocks(void)
{
    sysfs();
    CHECK(power_down(POWER_CLK_DDR) == 0 && reads("cpu/set", "800000\n") && reads("cpu.saved", "b-1\n1200000\n"), "down, the old value kept");
    CHECK(power_down(POWER_CLK_DDR) == 0 && power_is_down(POWER_CLK_DDR), "down twice: once");
    CHECK(power_back(POWER_CLK_DDR) == 0 && reads("cpu/set", "1200000\n") && access("cpu.saved", F_OK) != 0, "back, nothing kept");
    CHECK(power_back(POWER_CLK_DDR) == 0, "back when not down: nothing");

    power_down(POWER_CLK_DDR);
    put_file("cpu/set", "800000\n");
    power_back_crash();
    CHECK(reads("cpu/set", "1200000\n"), "the crash handler's write");

    sysfs();
    put_file("cpu/gov", "performance\n");
    CHECK(power_down(POWER_CLK_DDR) == 1 && reads("cpu/set", "1200000\n") && access("cpu.saved", F_OK) != 0, "not userspace: alone");
    sysfs();
    put_file("cpu/set", "undefined\n");               /* devfreq's set_freq after a boot: cur_freq says what runs */
    CHECK(power_down(POWER_CLK_DDR) == 0 && reads("cpu/set", "800000\n") && reads("cpu.saved", "b-1\n1200000\n"), "undefined: cur's value kept");
    CHECK(power_back(POWER_CLK_DDR) == 0 && reads("cpu/set", "1200000\n"), "and put back");
    sysfs();
    put_file("cpu/set", "undefined\n");
    put_file("cpu/cur", "\n");
    CHECK(power_down(POWER_CLK_DDR) == 1 && reads("cpu/set", "undefined\n"), "nothing known: alone");
    sysfs();
    put_file("cpu/set", "600000\n");
    CHECK(power_down(POWER_CLK_DDR) == 1 && reads("cpu/set", "600000\n"), "already lower: alone");
    sysfs();
    power_clock_init(POWER_CLK_DDR, "cpu/gov", "cpu/set", "cpu/cur", "cpu.saved", "boot", 0);
    CHECK(power_down(POWER_CLK_DDR) == 1 && reads("cpu/set", "1200000\n"), "no value for these goggles: alone");
    sysfs();
    power_clock_init(POWER_CLK_DDR, "cpu/gov", "cpu/set", "cpu/cur", "nodir/cpu.saved", "boot", 800000);
    CHECK(power_down(POWER_CLK_DDR) == -1 && reads("cpu/set", "1200000\n"), "no way back: not lowered");

    sysfs();
    put_file("cpu/set", "800000\n");
    put_file("cpu.saved", "b-1\n1200000\n");
    power_recover(POWER_CLK_DDR);
    CHECK(reads("cpu/set", "1200000\n") && access("cpu.saved", F_OK) != 0, "a killed service's clock, this boot: back");
    put_file("cpu/set", "800000\n");
    put_file("cpu.saved", "b-0\n1200000\n");
    power_recover(POWER_CLK_DDR);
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
    suspend_timeout();
    panels();
    a_failed_restore_is_said_once();
    clocks();
    char c[64];
    snprintf(c, sizeof c, "rm -rf %s", dir);
    if (system(c) != 0) {
        g_fail++;
    }
    printf("%s: %d checks, %d failed\n", g_fail ? "FAIL" : "ok", g_checks, g_fail);
    return g_fail != 0;
}
