// SPDX-License-Identifier: AGPL-3.0-or-later
/* The service's pick path in real milliseconds: an audience child appends its set-mode line and leaves; how soon is
 * the picture child spawned? The radio is the service's three counters, as in service_test.c. */
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
static char g_settings[128];
#define SERVICE_SETTINGS g_settings
#include "../view/service.c"
#include "../view/settings.c"
#include "../view/ddr.c"
#include <pthread.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __func__, __LINE__, #c); fails++; } } while (0)

static char g_dir[64];
static volatile int g_quit;
static pthread_t T;
static int g_rc;

static void file(const char *name, const char *text) {
    char p[128];
    snprintf(p, sizeof p, "%s/%s", g_dir, name);
    FILE *f = fopen(p, "w");
    if (f) { fputs(text, f); fclose(f); }
}

/* radio.c, pointerless */
int radio_hooked(void) { return 1; }
int radio_load(const char *hook, const volatile int *stop) { (void)hook; (void)stop; return 0; }
int gfsk_quiet(void) { return 0; }
void gfsk_back(void) {}
int gfsk_agent_runs(void) { return 1; }
int capture_full(int on) { (void)on; return CAPTURE_OK; }
int radio_stock(int wait) { (void)wait; return 0; }
int radio_hold(void) { return 0; }
int trim_back(void) { return 0; }

static void stamp(const char *name) {
    char p[128];
    snprintf(p, sizeof p, "%s/%s", g_dir, name);
    FILE *f = fopen(p, "w");
    if (f) { fprintf(f, "%lld\n", (long long)mono_ms()); fclose(f); }
}

static volatile int c_term;
static void on_term(int s) { (void)s; c_term = 1; }

/* argv[1] == "audience": the child that picks and leaves. The picture (argc 7): starts, keeps its status fresh. */
static int child(int argc, char **argv) {
    if (!strcmp(argv[1], "audience")) {
        stamp("aud.cmdtime");
        char p[300];
        snprintf(p, sizeof p, "%s/analog.cmd", argv[2]);
        if (cmd_append(p, "set-mode analog band R ch 6 freq 5843") != 0) return 1;
        return 0;
    }
    if (argc != 7) return 2;
    stamp("pic.spawn");
    signal(SIGTERM, on_term);
    char p[128];
    snprintf(p, sizeof p, "%s/analog.status", g_dir);
    while (!c_term) { utimensat(AT_FDCWD, p, NULL, 0); usleep(5000); }
    return 0;
}

static void *run(void *a) { (void)a; g_rc = service(g_dir, "/proc/self/exe", "hook", &g_quit); return NULL; }
static void on_quit(int s) { (void)s; g_quit = 1; }

static int64_t read_ms(const char *name) {
    char p[128], b[64] = "";
    snprintf(p, sizeof p, "%s/%s", g_dir, name);
    FILE *f = fopen(p, "r");
    if (!f) return -1;
    if (!fgets(b, sizeof b, f)) b[0] = 0;
    fclose(f);
    return b[0] ? atoll(b) : -1;
}

int main(int argc, char **argv) {
    if (argc > 1) {
        const char *e = getenv("PICK_DIR");
        if (e) snprintf(g_dir, sizeof g_dir, "%s", e);
        return child(argc, argv);
    }
    signal(SIGUSR1, on_quit);
    snprintf(g_dir, sizeof g_dir, "/tmp/tg-pick-XXXXXX");
    if (!mkdtemp(g_dir)) return 1;
    setenv("PICK_DIR", g_dir, 1);
    snprintf(g_settings, sizeof g_settings, "%s/settings.conf", g_dir);
    file("analog.conf", "locked=1\nband=R\nmode=1\n");
    file("analog.cmd", "audience start\n");
    pthread_create(&T, NULL, run, NULL);
    char p[128];
    snprintf(p, sizeof p, "%s/pic.spawn", g_dir);
    for (int i = 0; i < 2000 && access(p, F_OK) != 0; i++) usleep(1000);
    const int64_t cmd_t = read_ms("aud.cmdtime"), pic_t = read_ms("pic.spawn");
    const int64_t gap = pic_t - cmd_t;
    printf("service pick: set-mode line written to picture child spawned: %lld ms\n", (long long)gap);
    CHECK(cmd_t > 0 && pic_t > 0 && gap >= 0 && gap < 60);     /* was about 100 ms: one POLL_MS wait */
    pthread_kill(T, SIGUSR1);
    pthread_join(T, NULL);
    CHECK(g_rc == 0);
    char c[300];
    snprintf(c, sizeof c, "rm -rf %s", g_dir);
    if (system(c) != 0) fails++;
    if (fails) { puts("FAILED"); return 1; }
    puts("ok");
    return 0;
}
