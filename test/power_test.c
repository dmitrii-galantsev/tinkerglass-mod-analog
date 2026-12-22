// SPDX-License-Identifier: AGPL-3.0-or-later
/* The warning's beeps, and DDR put back on every way out. */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "../warn.h"
#include "../view/ddr.c"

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

static void beeps(void)
{
    const int64_t want[] = { 0, 10000, 20000, 30000, 40000, 50000, 52000, 54000, 56000, 58000 };
    CHECK(warn_beeps(60000) == 10, "ten beeps in 60 s, got %d", warn_beeps(60000));
    for (int k = 0; k < 10; k++) {
        CHECK(warn_beep_ms(k, 60000) == want[k], "beep %d at %lld", k, (long long)warn_beep_ms(k, 60000));
    }
    CHECK(warn_beep_ms(10, 60000) < 0 && warn_beep_ms(-1, 60000) < 0, "none outside");
    CHECK(warn_beeps(10000) == 5 && warn_beep_ms(0, 10000) == 0, "a short warning is all fast beeps");
    /* Warning volume 10 to 200 %: DJI's click at 100 %, never down with the volume, the same only where an integer duty
     * cannot tell two steps apart */
    static const int DUTY[] = { 1, 2, 2, 3, 4, 5, 6, 6, 7, 8, 9, 10, 10, 11, 12, 13, 14, 15, 16, 17 };
    for (int k = 0; k < 20; k++) {
        CHECK(warn_duty((k + 1) * 10) == DUTY[k], "%d %%: duty %d, got %d", (k + 1) * 10, DUTY[k], warn_duty((k + 1) * 10));
    }
    CHECK(warn_duty(0) == 0, "0 %%: silent");
}

static void sysfs(void)
{
    mkdir("dev", 0755);
    mkdir("dev/userspace", 0755);
    put_file("dev/governor", "userspace\n");
    put_file("dev/userspace/set_freq", "1200000\n");
    put_file("dev/cur_freq", "1200000\n");
    put_file("boot", "b-1\n");
    unlink("ddr.saved");
    ddr_init("dev", "ddr.saved", "boot", 800000);
}

/* A write back that keeps failing is said once, not every round */
/* A lowering that cannot be written is no lowering: nothing to put back */
static void a_failed_lowering_leaves_nothing_down(void)
{
    if (geteuid() == 0) {
        return;                         /* root writes a read-only file: no failure to make */
    }
    sysfs();
    chmod("dev/userspace/set_freq", 0444);
    CHECK(ddr_down() == -1 && ddr_back() == 0 && access("ddr.saved", F_OK) != 0, "a failed write: not down, nothing saved");
    chmod("dev/userspace/set_freq", 0644);
}

static void a_failed_restore_is_said_once(void)
{
    if (geteuid() == 0) {
        return;                         /* root writes a read-only file: no failure to make */
    }
    sysfs();
    if (ddr_down() != 0) {
        g_fail++;
        return;
    }
    chmod("dev/userspace/set_freq", 0444);
    fflush(stderr);
    const int was = dup(STDERR_FILENO);
    const int fd = open("err.txt", O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (was < 0 || fd < 0) {
        g_fail++;
        return;
    }
    dup2(fd, STDERR_FILENO);
    close(fd);
    const int r1 = ddr_back();
    const int r2 = ddr_back();
    const int r3 = ddr_back();
    dup2(was, STDERR_FILENO);
    close(was);
    char b[1024];
    clk_get("err.txt", b, sizeof b);
    int lines = 0;
    for (const char *c = b; *c; c++) {
        lines += *c == '\n';
    }
    CHECK(r1 == -1 && r2 == -1 && r3 == -1 && lines == 1 && access("ddr.saved", F_OK) == 0, "three failures, one line: got %d", lines);
    chmod("dev/userspace/set_freq", 0644);
    CHECK(ddr_back() == 0 && reads("dev/userspace/set_freq", "1200000\n"), "then back");
}

static void clocks(void)
{
    sysfs();
    CHECK(ddr_down() == 0 && reads("dev/userspace/set_freq", "800000\n") && reads("ddr.saved", "b-1\n1200000\n"), "down, the old value kept");
    CHECK(ddr_down() == 0 && reads("dev/userspace/set_freq", "800000\n"), "down twice: once");
    CHECK(ddr_back() == 0 && reads("dev/userspace/set_freq", "1200000\n") && access("ddr.saved", F_OK) != 0, "back, nothing kept");
    CHECK(ddr_back() == 0, "back when not down: nothing");

    ddr_down();
    put_file("dev/userspace/set_freq", "800000\n");
    ddr_back_crash();
    CHECK(reads("dev/userspace/set_freq", "1200000\n"), "the crash handler's write");

    sysfs();
    put_file("dev/governor", "performance\n");
    CHECK(ddr_down() == 1 && reads("dev/userspace/set_freq", "1200000\n") && access("ddr.saved", F_OK) != 0, "not userspace: alone");
    sysfs();
    put_file("dev/userspace/set_freq", "undefined\n");               /* devfreq's set_freq after a boot: cur_freq says what runs */
    CHECK(ddr_down() == 0 && reads("dev/userspace/set_freq", "800000\n") && reads("ddr.saved", "b-1\n1200000\n"), "undefined: cur's value kept");
    CHECK(ddr_back() == 0 && reads("dev/userspace/set_freq", "1200000\n"), "and put back");
    sysfs();
    put_file("dev/userspace/set_freq", "undefined\n");
    put_file("dev/cur_freq", "\n");
    CHECK(ddr_down() == 1 && reads("dev/userspace/set_freq", "undefined\n"), "nothing known: alone");
    sysfs();
    put_file("dev/userspace/set_freq", "600000\n");
    CHECK(ddr_down() == 1 && reads("dev/userspace/set_freq", "600000\n"), "already lower: alone");
    sysfs();
    ddr_init("dev", "ddr.saved", "boot", 0);
    CHECK(ddr_down() == 1 && reads("dev/userspace/set_freq", "1200000\n"), "no value for these goggles: alone");
    sysfs();
    ddr_init("dev", "nodir/ddr.saved", "boot", 800000);
    CHECK(ddr_down() == -1 && reads("dev/userspace/set_freq", "1200000\n"), "no way back: not lowered");

    sysfs();
    put_file("dev/userspace/set_freq", "800000\n");
    put_file("ddr.saved", "b-1\n1200000\n");
    ddr_recover();
    CHECK(reads("dev/userspace/set_freq", "1200000\n") && access("ddr.saved", F_OK) != 0, "a killed service's clock, this boot: back");
    put_file("dev/userspace/set_freq", "800000\n");
    put_file("ddr.saved", "b-0\n1200000\n");
    ddr_recover();
    CHECK(reads("dev/userspace/set_freq", "800000\n") && access("ddr.saved", F_OK) != 0, "another boot's: only dropped");

    put_file("ddr.saved", "b-1\n1200000\n");
    rename("dev/userspace", "dev/away");                /* it cannot be written at the start */
    ddr_recover();
    rename("dev/away", "dev/userspace");
    CHECK(ddr_back() == 0 && reads("dev/userspace/set_freq", "1200000\n") && access("ddr.saved", F_OK) != 0,
          "a restore that failed at the start: the next try puts it back");
}

int main(void)
{
    char dir[] = "/tmp/tg-power-XXXXXX";
    if (!mkdtemp(dir) || chdir(dir) != 0) {
        return 1;
    }
    beeps();
    a_failed_lowering_leaves_nothing_down();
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
