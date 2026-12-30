// gfsk.c with a pretended init, pins that are files and a pretended module on its link.
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "../gen/tg_analog_contract.h"
static char g_reset[128], g_amp[128], g_sync[128];
#undef TG_GFSK_RESET
#undef TG_GFSK_AMPLIFIER
#undef TG_GFSK_SYNC
#define TG_GFSK_RESET g_reset
#define TG_GFSK_AMPLIFIER g_amp
#define TG_GFSK_SYNC g_sync
#define PROP_VALUE_MAX 92
int __system_property_set(const char *name, const char *value);
int __system_property_get(const char *name, char *value);
static int t_spi_open(void);
static ssize_t t_read(int fd, void *b, size_t n);
static ssize_t t_write(int fd, const void *b, size_t n);
#define gfsk_spi_open() t_spi_open()
#define read t_read
#define write t_write
#include "../view/gfsk.c"
#undef read
#undef write

static int fails, g_running, g_stubborn, g_early;
static int g_takes, g_dying;    /* looks until init has reaped the agent */
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __func__, __LINE__, #c); fails++; } } while (0)

static void set_pin(const char *p, const char *v) { FILE *f = fopen(p, "w"); if (f) { fputs(v, f); fclose(f); } }
static char at(const char *p) { FILE *f = fopen(p, "r"); int c = f ? fgetc(f) : '?'; if (f) fclose(f); return (char)c; }
static int working(void) { return at(g_reset) == '1' && at(g_amp) == '0' && at(g_sync) == '1'; }

/* The module: it clocks a transfer for each read and reports now and then, all from an offset into our buffer. Held
 * in reset, it clocks none. mute: it reports nothing; deaf: it takes no level; deep: asleep, it soon clocks none. */
static int g_spi = -1, g_off, g_n, g_ack, g_mute, g_deaf, g_deep, g_bad, g_levels[8], g_nlevels;
/* queued: the driver still holds an answer the module gave the dying agent, read after a report and late transfers
 * without a frame. cut: reads a signal interrupts or that fail once. two: two frames per transfer, the first one
 * wrapping over the end of our buffer. */
static int g_queued, g_late, g_cut, g_cut_errno, g_two;

static int t_spi_open(void) {       /* a number the pins, opened after it is closed, never get */
    const int fd = open("/dev/null", O_RDWR | O_CLOEXEC);
    g_spi = fcntl(fd, F_DUPFD_CLOEXEC, 100);
    close(fd);
    return g_spi;
}
static void put(unsigned char *b, int type, const char *text) {
    unsigned char f[64] = {0x69, 0, 0x65, 0, (unsigned char)type, 0, 0};
    const int n = text ? 7 + (int)strlen(text) : 8;
    if (text) memcpy(f + 7, text, strlen(text));
    unsigned sum = 0;
    for (int k = 4; k < n; k++) sum += f[k];
    f[1] = (unsigned char)(0x80 | n);
    f[3] = (unsigned char)sum;
    for (int k = 0; k < n; k++) b[(g_off + k) % XFER] = f[k];
}
static ssize_t t_read(int fd, void *v, size_t n) {
    if (fd != g_spi) return read(fd, v, n);
    if (at(g_reset) == '0' || (g_deep && g_nlevels && g_levels[g_nlevels - 1] == L_OFF && !g_ack)) { errno = EIO; return -1; }
    if (g_cut) { g_cut--; errno = g_cut_errno; return -1; }
    unsigned char *b = v;
    memset(b, 0, n);
    b[(g_off + 500) % XFER] = 0x69;     /* not a frame */
    if (g_queued == 2) { put(b, 0x14, "sleep:0,level:0,rtc tick:1"); g_queued = 1; return (ssize_t)n; }
    if (g_queued == 1 && g_late) { g_late--; return (ssize_t)n; }
    if (g_queued == 1) { put(b, T_POWER, NULL); g_queued = 0; return (ssize_t)n; }
    if (g_two) {
        const int o = g_off;
        put(b, 0x14, "aaaa");
        g_off = (o + 11) % XFER;
        put(b, 0x14, "bbbb");
        g_off = o;
        if (!g_ack) return (ssize_t)n;
    }
    if (g_ack) put(b, T_POWER, NULL), g_ack = 0;
    else if (!g_mute && ++g_n % 20 == 0) put(b, 0x14, "sleep:0,level:ff,rtc tick:1");
    return (ssize_t)n;
}
static ssize_t t_write(int fd, const void *v, size_t n) {
    if (fd != g_spi) return write(fd, v, n);
    const unsigned char *b = v;
    unsigned char f[8];
    for (int k = 0; k < 8; k++) f[k] = b[(g_off + k) % XFER];
    if (n != XFER || f[0] != 0x69 || f[1] != 0x48 || f[2] != 0x56 || f[3] != (unsigned char)(f[4] + f[7]) || f[4] != 3)
        g_bad++;
    else {
        if (g_nlevels < 8) g_levels[g_nlevels++] = f[7];
        if (!g_deaf) g_ack = 1;
    }
    return (ssize_t)n;
}

static int g_reset_at_start;
/* init and, at its start, the agent: it sets its pins itself */
int __system_property_set(const char *name, const char *value) {
    if (strcmp(name, "dji.gfsk_agent_service")) return -1;
    if (!strcmp(value, "1")) { g_reset_at_start = at(g_reset); if (!g_running) { set_pin(g_reset, "1"); set_pin(g_amp, "0"); set_pin(g_sync, "1"); } g_running = 1; }
    else if (!g_stubborn && !(g_dying = g_takes)) g_running = 0;
    return 0;
}
int __system_property_get(const char *name, char *value) {
    if (strcmp(name, "init.svc.dji_gfsk_agent")) return 0;
    if (g_running && !working()) g_early = 1;       /* touched under a live agent: its watchdog would undo it */
    strcpy(value, !g_running ? "stopped" : g_dying ? "stopping" : "running");
    if (g_dying && --g_dying == 0) g_running = 0;
    return (int)strlen(value);
}
static void fresh(void) {
    g_stubborn = g_early = g_running = g_takes = g_dying = 0;
    g_n = g_ack = g_mute = g_deaf = g_deep = g_bad = g_nlevels = 0;
    g_queued = g_late = g_cut = g_cut_errno = g_two = 0;
    g_off = 1020;                                   /* its reports run over the end of our buffer */
    __system_property_set("dji.gfsk_agent_service", "1");
}
static int asleep_by_us(void) { return at(g_reset) == '1' && at(g_amp) == '1' && at(g_sync) == '0'; }
static int held(void) { return at(g_reset) == '0' && at(g_amp) == '1' && at(g_sync) == '0'; }

static void asleep_once_the_agent_is_gone(void) {
    fresh();
    CHECK(gfsk_quiet() == 0);
    CHECK(!g_running && !g_early && asleep_by_us());
    CHECK(g_nlevels == 1 && g_levels[0] == L_OFF && !g_bad);
    CHECK(gfsk_quiet() == 0 && asleep_by_us());     /* after a killed service: it still answers */
}
static void asleep_wherever_its_transfers_start(void) {
    const int offs[] = {0, 32, 567, 1029, 1030};
    for (int i = 0; i < 5; i++) {
        fresh();
        g_off = offs[i];
        CHECK(gfsk_quiet() == 0 && asleep_by_us() && g_nlevels == 1 && !g_bad);
    }
}
static void asleep_still_after_a_killed_service(void) {
    fresh();
    g_deep = 1;
    CHECK(gfsk_quiet() == 0 && asleep_by_us() && g_nlevels == 1);
    CHECK(gfsk_quiet() == 0 && asleep_by_us() && g_nlevels == 1);
}
static void left_asleep_when_it_does_not_confirm_again(void) {
    fresh();
    CHECK(gfsk_quiet() == 0 && asleep_by_us());
    g_deaf = 1;                                     /* asleep, it still clocks transfers for a while */
    CHECK(gfsk_quiet() == 0 && asleep_by_us());
    __system_property_set("dji.gfsk_agent_service", "1");
    CHECK(gfsk_quiet() == 1 && held());             /* awake and the same: it hangs */
}
static void waits_for_an_agent_still_stopping(void) {
    fresh();
    g_takes = 5;
    CHECK(gfsk_quiet() == 0);
    CHECK(!g_running && !g_early && asleep_by_us());
}
static void back_with_the_agent(void) {
    fresh();
    gfsk_quiet();
    gfsk_back();
    CHECK(g_running && working() && g_nlevels == 1);
    gfsk_back();
    CHECK(g_running && working() && g_nlevels == 1);
}
static void held_in_reset_when_not_heard(void) {
    fresh();
    g_mute = 1;
    CHECK(gfsk_quiet() == 1);
    CHECK(!g_running && held() && g_nlevels == 0);
    gfsk_back();
    CHECK(g_running && working() && g_nlevels == 0);
}
static void held_in_reset_when_the_level_is_not_taken(void) {
    fresh();
    g_deaf = 1;
    CHECK(gfsk_quiet() == 1);
    CHECK(!g_running && held() && g_nlevels == 1);
    gfsk_back();
    CHECK(g_running && working() && g_nlevels == 1);
}
static void held_in_reset_already(void) {     /* by an earlier version, killed */
    fresh();
    __system_property_set("dji.gfsk_agent_service", "0");
    set_pin(g_reset, "0");
    CHECK(gfsk_quiet() == 1);
    CHECK(held() && g_nlevels == 0);
}
static void left_alone_under_an_agent_that_stays(void) {
    fresh();
    g_stubborn = 1;
    CHECK(gfsk_quiet() < 0);
    CHECK(g_running && working() && !g_early && g_nlevels == 0);
}
/* An answer the module gave the dying agent's level 0 is not ours: a deaf module stays held in reset. */
static void held_in_reset_when_only_a_queued_answer_comes(void) {
    fresh();
    g_deaf = 1;
    g_queued = 2;
    CHECK(gfsk_quiet() == 1);
    CHECK(!g_running && held() && g_nlevels == 1);
}
/* The same answer as late as the module answers: four transfers without a frame after the report. */
static void held_in_reset_when_a_queued_answer_comes_late(void) {
    fresh();
    g_deaf = 1;
    g_queued = 2;
    g_late = 4;
    CHECK(gfsk_quiet() == 1);
    CHECK(!g_running && held() && g_nlevels == 1);
}
/* A read cut short is no silence: the module is found and put to sleep, never taken as asleep unasked. */
static void asleep_after_a_read_cut_short(void) {
    const int why[] = {EINTR, EAGAIN, EIO};
    for (int i = 0; i < 3; i++) {
        fresh();
        gfsk_quiet();                               /* asleep by us: pins 1 1 0 */
        g_nlevels = 0;                              /* woken since, as by an agent a killed service left running */
        g_cut = 1;
        g_cut_errno = why[i];
        CHECK(gfsk_quiet() == 0 && asleep_by_us() && g_nlevels == 1 && g_levels[0] == L_OFF && !g_bad);
    }
}
/* Its first frame wraps over the end of our buffer and a second follows it: ours goes where the first starts. */
static void asleep_when_its_first_frame_wraps_and_another_follows(void) {
    fresh();
    g_two = 1;
    g_off = 1025;
    CHECK(gfsk_quiet() == 0 && asleep_by_us() && g_nlevels == 1 && !g_bad);
}
static void back_when_a_pin_is_missing(void) {
    fresh();
    char was[128];
    strcpy(was, g_amp);
    strcpy(g_amp, "/nonexistent/value");
    g_running = 1;
    CHECK(gfsk_quiet() < 0);
    strcpy(g_amp, was);
    CHECK(g_nlevels == 1 && g_reset_at_start == '1');   /* asleep: no reset, which would cost its clock */
    CHECK(g_running && at(g_reset) == '1');
}

int main(void) {
    char dir[] = "/tmp/tg-gfsk-XXXXXX", c[64];
    if (!freopen("/dev/null", "w", stderr) || !mkdtemp(dir)) return 1;
    snprintf(g_reset, sizeof g_reset, "%s/reset", dir);
    snprintf(g_amp, sizeof g_amp, "%s/amp", dir);
    snprintf(g_sync, sizeof g_sync, "%s/sync", dir);
    asleep_once_the_agent_is_gone(); asleep_wherever_its_transfers_start(); asleep_still_after_a_killed_service(); left_asleep_when_it_does_not_confirm_again(); waits_for_an_agent_still_stopping(); back_with_the_agent();
    held_in_reset_when_not_heard(); held_in_reset_when_the_level_is_not_taken(); held_in_reset_already();
    left_alone_under_an_agent_that_stays(); back_when_a_pin_is_missing();
    held_in_reset_when_only_a_queued_answer_comes(); held_in_reset_when_a_queued_answer_comes_late(); asleep_after_a_read_cut_short(); asleep_when_its_first_frame_wraps_and_another_follows();
    snprintf(c, sizeof c, "rm -rf %s", dir);
    if (system(c) != 0) fails++;
    puts(fails ? "FAILED" : "ok");
    return fails != 0;
}
