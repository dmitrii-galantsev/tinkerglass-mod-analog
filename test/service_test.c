// The service without a radio: its children are this program again, its radio three counters.
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#define SERVICE_MS(x) ((x) / 20 + 1)
static char g_settings[128];
#define SERVICE_SETTINGS g_settings
static _Atomic int g_up = 1000000;      /* ms since the goggles' start */
#define SERVICE_UP_MS() g_up
#define SAVE_MS 80
#define WAKE_MS 25
#define CALM_MS 400
static _Atomic long long g_clock = 1000000, g_drift;
#define CLOCK_MS() (g_clock += g_drift)
#define SERVICE_DDR "devfreq"           /* relative to g_dir, the test's working directory */
#include "../view/service.c"
#include "../view/ddr.c"
#include "../view/settings.c"
#include <pthread.h>
#include <sys/resource.h>

static _Atomic int g_arms;      /* an O4 aircraft is armed while a load fails */
static void file(const char *name, const char *text);
static _Atomic int g_linked;    /* the hook answers, but the radio went its own way */
static _Atomic int g_hooked, g_loads, g_stocks, g_load_fails, g_load_ms = 5;
static _Atomic int g_holds, g_held, g_hold_fails, g_hold_tries;      /* the radio held in reset: no hook answers until a load or the stock restart */
static volatile int g_quit;
static char g_dir[64];
void logstamp_child(void) {}
int radio_hooked(void) { return g_hooked; }
int radio_load(const char *hook, const volatile int *stop) {
    (void)hook;
    g_loads++; g_hooked = 0; g_held = 0;
    for (int i = 0; i < g_load_ms; i++) { usleep(1000); if (*stop) return -1; }
    if (g_load_fails) { g_load_fails--; g_hooked = g_linked; if (g_arms) file("flying", ""); return -1; }
    return g_hooked = 1, 0;
}
/* DJI's 2.4 GHz module */
static _Atomic int g_quiet, g_quiets, g_wakes, g_quiet_fails, g_late;      /* late: still quiet when the radio was put back */
int gfsk_quiet(void) { g_quiets++; if (g_quiet_fails) return -1; g_quiet = 1; return 0; }
void gfsk_back(void) { g_wakes += g_quiet; g_quiet = 0; }
int gfsk_agent_runs(void) { return !g_quiet; }
static int g_full, g_full_late;         /* a recording's change in DJI's capture; late: made while the radio is put back */
int capture_full(int on) { const int was = g_full; g_full = on; return was == on ? CAPTURE_OK : CAPTURE_CHANGED; }
int radio_stock(int wait) { (void)wait; g_late |= g_quiet; g_stocks++; if (g_full_late) g_full = 1; g_hooked = 0; g_held = 0; return 0; }
int radio_hold(void) { g_hold_tries++; if (g_hold_fails) return -1; g_holds++; g_held = 1; g_hooked = 0; return 0; }
/* The panel's clock */
static _Atomic int g_backs, g_back_fails;
int trim_back(void) { g_backs++; return g_back_fails ? -2 : 0; }

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s (loads %d stocks %d)\n", __func__, __LINE__, #c, g_loads, g_stocks); fails++; } } while (0)

static int log_starts, log_stops;
static int service_locked(void) {
    const int fd = open(F.lock, O_RDWR);
    if (fd < 0) return 0;
    const int held = flock(fd, LOCK_SH | LOCK_NB) < 0 && errno == EWOULDBLOCK;
    close(fd);
    return held;
}
int logstamp_start(int lock) {
    CHECK(lock >= 0 && service_locked());
    log_starts++;
    return 0;
}
void logstamp_stop(void) {
    CHECK(service_locked());
    log_stops++;
}

static void file(const char *name, const char *text) { char p[128]; snprintf(p, sizeof p, "%s/%s", g_dir, name); FILE *f = fopen(p, "w"); fputs(text, f); fclose(f); }
static int has(const char *name, const char *text) { char p[128], b[512]; snprintf(p, sizeof p, "%s/%s", g_dir, name); return get(p, b, sizeof b) >= 0 && strstr(b, text) != NULL; }
static void gone(const char *name) { char p[128]; snprintf(p, sizeof p, "%s/%s", g_dir, name); unlink(p); }

static const char *g_conf = "locked=1\nband=R\nmode=1\n";
/* How often a child put the panel's mode back: where only DJI's modes can be had, and nowhere else */
static char g_panel[80];
static int modes(int n) { struct stat st; return TG_PANEL_FIXED ? stat(g_panel, &st) == 0 && st.st_size == n : access(g_panel, F_OK) != 0; }

static pthread_t T; static int g_rc;
static void *run(void *a) { (void)a; g_rc = service(g_dir, "/proc/self/exe", "hook", &g_quit); return NULL; }
static void start(const char *cmd, const char *child) {
    g_loads = 0; g_stocks = 0; g_quiets = 0; g_wakes = 0; g_hooked = 0; g_quit = 0; g_load_ms = 5; g_backs = 0;
    gone("analog.status"); gone("scan-results.txt"); gone("audience.spawns"); gone("audience.deaf");
    unlink(g_panel);
    setenv("CHILD", child, 1);
    file("analog.conf", g_conf);
    if (cmd) file("analog.cmd", cmd);
    pthread_create(&T, NULL, run, NULL);
}
/* as in the program: a signal, in the service's own thread */
static void on_quit(int s) { (void)s; g_quit = 1; }
static void end(void) { pthread_kill(T, SIGUSR1); pthread_join(T, NULL); }
static int until(const char *name, const char *text) { for (int i = 0; i < 400; i++, usleep(5000)) if (has(name, text)) return 1; return 0; }

/* The child: as the picture or the scan, behaving as $CHILD says */
static volatile int c_term;
static void on_term(int s) { (void)s; c_term = 1; }
/* what the picture says of its channel: the test's file `link` */
static const char *said(void) {
    static char b[64];
    const int fd = open("link", O_RDONLY);
    const ssize_t n = fd >= 0 ? read(fd, b, sizeof b - 1) : 0;
    if (fd >= 0) close(fd);
    b[n > 0 ? n : 0] = 0;
    return b;
}
static int child(int argc, char **argv) {
    const char *how = getenv("CHILD");
    if (!strcmp(argv[1], "audience")) {
        char p[300];
        if (argc != 4) return 2;
        snprintf(p, sizeof p, "%s/audience.spawns", argv[2]);
        FILE *f = fopen(p, "a");
        fprintf(f, "%s %s\n", argv[2], argv[3]);
        fclose(f);
        snprintf(p, sizeof p, "%s/audience.deaf", argv[2]);
        if (!strcmp(how, "aud-crash")) return 1;
        if (!strcmp(how, "aud-ends")) return 0;
        if (!strcmp(how, "aud-deaf-once")) {
            const int fd = open(p, O_WRONLY | O_CREAT | O_EXCL, 0600);
            if (fd >= 0) { close(fd); return SCAN_DEAF; }
        }
        if (!strcmp(how, "aud-pick")) {
            snprintf(p, sizeof p, "%s/analog.cmd", argv[2]);
            return cmd_append(p, "set-mode analog band R ch 6 freq 5843") == 0 ? 0 : 1;
        }
        signal(SIGTERM, on_term);
        snprintf(p, sizeof p, "%s/analog.status", argv[2]);
        /* a live audience keeps analog.status fresh as its hop loop goes round; a hung one does not */
        while (!c_term) { if (strcmp(how, "aud-hang")) utimensat(AT_FDCWD, p, NULL, 0); usleep(10000); }
        return 0;
    }
    if (argc == 2 && !strcmp(argv[1], "panel")) { const int fd = open(getenv("PANEL"), O_WRONLY | O_CREAT | O_APPEND, 0600); return write(fd, "1", 1) != 1; }
    if (!strcmp(argv[1], "scan")) {
        char once[300];
        snprintf(once, sizeof once, "%s.deaf", argv[2]);
        if (!strcmp(how, "crash")) return 1;
        if (!strcmp(how, "deaf-once")) {
            int fd = open(once, O_WRONLY | O_CREAT | O_EXCL, 0600);
            if (fd >= 0) { close(fd); return SCAN_DEAF; }
            if (errno != EEXIST) return 1;
        }
        if (argc > 4 && !strcmp(argv[4], "live")) {
            if (!strcmp(how, "no-ipc")) return SCAN_NO_IPC;
            signal(SIGTERM, on_term);
            FILE *f = fopen(argv[2], "w");
            fprintf(f, "state=live\nscope=%s\nreq=%s\n", argv[3], argc > 5 ? argv[5] : "0");
            fclose(f);
            while (!c_term) usleep(10000);
            return 0;
        }
        FILE *f = fopen(argv[2], "w"); fprintf(f, "%s\n", argv[3]); fclose(f); return 0; }
    if (argc != 7) return 2;
    if (!strcmp(how, "falls")) signal(SIGTERM, SIG_DFL);        /* dies of it, on its way out */
    else if (strcmp(how, "deaf")) signal(SIGTERM, on_term); else signal(SIGTERM, SIG_IGN);
    analog_settings_t was, set;
    settings_read(getenv("SETTINGS"), &was);
    for (int i = 0; !c_term; i++) {
        settings_read(getenv("SETTINGS"), &set);
        if (set.wide != was.wide) return VIEW_RESTART;
        if (!strcmp(how, "crash") && i == 3) raise(SIGSEGV);
        if (!strcmp(how, "seldom") ? i % 12 == 0 : strcmp(how, "hang") || i == 0) {
            char t[160];
            snprintf(t, sizeof t, "state=viewing\n%sfreq=%s name=%s\n", said(), argv[2], argv[6]);
            put(argv[4], t);        /* in one piece, as the picture does */
        }
        usleep(10000);
    }
    if (!strcmp(how, "arms")) { FILE *f = fopen("flying", "w"); if (f) fclose(f); }     /* an O4 aircraft arms as the picture ends */
    return 0;
}

#define R5 "set-mode analog band R ch 5 freq 5806\n"
#define R6 "set-mode analog band R ch 6 freq 5843\n"

/* Every service line carries the monotonic ms, so a pick's lines line up with the child's and the picture's. */
static void service_lines_have_a_stamp(void) {
    char p[128], b[512];
    snprintf(p, sizeof p, "%s/service.log", g_dir);
    const int was = dup(STDERR_FILENO), fd = open(p, O_RDWR | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) { fails++; return; }
    dup2(fd, STDERR_FILENO);
    close(fd);
    say("asked for the audience");
    say("the audience ended: back to the picture");
    fflush(stderr);
    dup2(was, STDERR_FILENO);
    close(was);
    const int n = get(p, b, sizeof b);
    CHECK(n > 0 && !strncmp(b, "service: t=", 11));
    char *a = strstr(b, "service: t="), *e = a ? strstr(a + 1, "service: t=") : NULL;
    CHECK(a && e && strstr(e, "the audience ended: back to the picture"));
    CHECK(a && e && strtoll(a + 11, NULL, 10) <= strtoll(e + 11, NULL, 10));     /* the same clock, never backwards */
}

static void log_stays_small(void) {
    char p[128];
    snprintf(p, sizeof p, "%s/service.log", g_dir);
    const int fd = open(p, O_RDWR | O_CREAT | O_TRUNC, 0644);
    for (int i = 0; i < 100; i++) if (write(fd, "0123456789", 10) != 10) fails++;
    log_cap(fd, 1000);
    CHECK(lseek(fd, 0, SEEK_CUR) == 1000);          /* not over it: left alone */
    if (write(fd, "x", 1) != 1) fails++;
    log_cap(fd, 1000);
    if (write(fd, "new", 3) != 3) fails++;
    struct stat s;
    CHECK(fstat(fd, &s) == 0 && s.st_size == 3);    /* goes on at the start, no hole */
    close(fd);
    int pipes[2];
    if (pipe(pipes) == 0) { log_cap(pipes[1], 0); CHECK(write(pipes[1], "y", 1) == 1); close(pipes[0]); close(pipes[1]); }
}

static void log_stays_small_while_viewing(void) {
    static char much[TG_LIMIT_LOG_BYTES + 1];
    char p[128];
    struct stat s = { 0 };
    snprintf(p, sizeof p, "%s/service.log", g_dir);
    const int was = dup(STDERR_FILENO), fd = open(p, O_RDWR | O_CREAT | O_TRUNC, 0644);
    dup2(fd, STDERR_FILENO);
    start(R5, "ok");
    CHECK(until("analog.status", "name=R5"));
    if (write(fd, much, sizeof much) != (ssize_t)sizeof much) fails++;
    for (int i = 0; i < 400 && (fstat(fd, &s) < 0 || s.st_size > TG_LIMIT_LOG_BYTES); i++) usleep(5000);
    CHECK(s.st_size <= TG_LIMIT_LOG_BYTES);
    end();
    dup2(was, STDERR_FILENO);
    close(was); close(fd);
}

static void linked_radio_is_loaded_again(void) {
    g_linked = 1; g_load_fails = 1;
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    CHECK(g_loads == 2);
    end();
    g_linked = g_load_fails = 0;
}

/* Many writers against the service's way of taking the file: every line is seen, whole */
static _Atomic int g_wrote, g_writers;
static void *writer(void *a) {
    char p[128], l[64];
    snprintf(p, sizeof p, "%s/analog.cmd", g_dir);
    for (int i = 0; i < 200; i++) {
        snprintf(l, sizeof l, "set-mode analog band %c ch 5 freq 5806", (int)(long)a);
        if (cmd_append(p, l) == 0) g_wrote++;
    }
    g_writers--;
    return NULL;
}
static void no_command_is_lost(void) {
    pthread_t t[4];
    static char b[65536];
    int seen = 0;
    snprintf(F.cmd, sizeof F.cmd, "%s/analog.cmd", g_dir);
    unlink(F.cmd);
    g_wrote = 0; g_writers = 4;
    for (long i = 0; i < 4; i++) pthread_create(&t[i], NULL, writer, (void *)('A' + i));
    for (int last = 0; !last;) {
        last = g_writers == 0;                      /* one more look after they are done */
        want_t w = { .what = W_NOTHING };
        const int lock = files_lock(F.cmd);         /* what take() does, counting */
        if (lock < 0) { last = 0; continue; }
        get(F.cmd, b, sizeof b);
        unlink(F.cmd);
        close(lock);
        for (char *save = NULL, *l = strtok_r(b, "\n", &save); l; l = strtok_r(NULL, "\n", &save)) { w = parse(l); seen += w.what == W_VIEW; }
        usleep(200);
    }
    for (int i = 0; i < 4; i++) pthread_join(t[i], NULL);
    CHECK(g_wrote == 800 && seen == 800);
}
static void half_a_command_is_taken_back(void) {
    struct rlimit was, small = { 20, 0 };
    char b[64];
    snprintf(F.cmd, sizeof F.cmd, "%s/analog.cmd", g_dir);
    file("analog.cmd", "search all\n");
    getrlimit(RLIMIT_FSIZE, &was);
    small.rlim_max = was.rlim_max;
    signal(SIGXFSZ, SIG_IGN);
    setrlimit(RLIMIT_FSIZE, &small);                /* a full disk: room for nine more bytes */
    const int r = cmd_append(F.cmd, "set-mode digital");
    setrlimit(RLIMIT_FSIZE, &was);
    get(F.cmd, b, sizeof b);
    CHECK(r < 0 && !strcmp(b, "search all\n"));
    CHECK(cmd_append(F.cmd, "set-mode digital") == 0 && has("analog.cmd", "\nset-mode digital\n"));
    gone("analog.cmd");
}
static void giving_up_spares_a_newer_choice(void) {
    snprintf(F.cmd, sizeof F.cmd, "%s/analog.cmd", g_dir); snprintf(F.conf, sizeof F.conf, "%s/analog.conf", g_dir);
    file("analog.conf", "mode=1\nlocked=1\nband=R\n"); file("analog.cmd", R6);
    forget_mode();
    CHECK(has("analog.conf", "mode=1"));
    gone("analog.cmd");
    forget_mode();
    CHECK(has("analog.conf", "mode=0") && has("analog.conf", "band=R"));
}

static void giving_up_keeps_unknown_keys(void) {
    char conf[1400];
    memset(conf, 'x', sizeof conf);
    memcpy(conf, "mode=1\ncustom=", 14);
    conf[sizeof conf - 2] = '\n'; conf[sizeof conf - 1] = 0;
    snprintf(F.conf, sizeof F.conf, "%s/analog.conf", g_dir);
    snprintf(F.cmd, sizeof F.cmd, "%s/analog.cmd", g_dir);
    gone("analog.cmd"); file("analog.conf", conf);
    forget_mode();
    char actual[sizeof conf + 16];
    get(F.conf, actual, sizeof actual);
    conf[5] = '0';
    CHECK(strcmp(actual, conf) == 0);
}

static void an_armed_aircraft_keeps_its_radio(void) {
    file("flying", "");
    start(R5, "good");
    pthread_join(T, NULL);
    CHECK(!g_loads && !g_stocks && !g_backs && has("analog.status", "state=digital") && has("analog.conf", "mode=0"));
    gone("flying");
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    file("flying", "");             /* ours already: nothing to keep from anybody */
    file("analog.cmd", R6);
    CHECK(until("analog.status", "name=R6"));
    end();
    gone("flying");
}

static void nor_is_it_taken_by_a_second_try(void) {
    g_arms = g_linked = 1; g_load_fails = 100;
    start(R5, "good");
    pthread_join(T, NULL);
    CHECK(g_loads == 1 && !g_stocks);               /* left as it is, and not forgotten: */
    CHECK(has("radio", "-") && has("analog.status", "state=digital") && has("analog.conf", "mode=0"));
    g_arms = g_linked = g_load_fails = 0;
    gone("flying");
    start(NULL, "good");                            /* disarmed: the next service puts it back */
    pthread_join(T, NULL);
    CHECK(g_stocks == 1 && !has("radio", "-"));
}

static void commands(void) {
    CHECK(parse("set-mode analog band R ch 5 freq 5806").mhz == 5806);
    CHECK(!strcmp(parse("set-mode analog band R ch 5 freq 5806").name, "R5"));
    CHECK(parse("set-mode analog band R ch 5 freq 0").what == W_NOTHING);
    CHECK(parse("set-mode analog band R ch 9 freq 5806").what == W_NOTHING);
    CHECK(parse("set-mode digital").what == W_DIGITAL);
    CHECK(parse("search common").common && !parse("search all").common);
    CHECK(!parse("search common").live && parse("search live common").live && parse("search live common").common);
    CHECK(parse("search live all").what == W_SCAN && parse("search live all").live && !parse("search live all").common && parse("search live all").req_id == 0);
    CHECK(parse("search live common 1a2b3c").req_id == 0x1a2b3cULL && parse("search live common 1a2b3c").common);
    CHECK(parse("search live bogus").what == W_NOTHING);
    CHECK(parse("rm -rf").what == W_NOTHING);
    CHECK(parse("audience start").what == W_AUDIENCE && parse("audience stop").what == W_AUDIENCE_STOP);
    CHECK(parse("audience").what == W_NOTHING && parse("audience start now").what == W_NOTHING && parse("audience pick 2").what == W_NOTHING);
}
static void view_retune_leave(void) {
    start(R5 "search all\n" R5, "good");
    CHECK(until("analog.status", "freq=5806 name=R5"));
    CHECK(has("radio", "-") && g_loads == 1);
    file("analog.cmd", R6);
    CHECK(until("analog.status", "freq=5843 name=R6"));
    CHECK(g_loads == 1 && g_stocks == 0);       /* the hook stays */
    file("analog.cmd", "set-mode digital\n");
    pthread_join(T, NULL);
    CHECK(g_rc == 0 && g_stocks == 1 && !has("radio", "-") && has("analog.status", "state=digital") && has("analog.conf", "mode=1"));
    CHECK(g_backs == 1);                        /* the panel's clock: once, for digital */
    CHECK(access(g_panel, F_OK) != 0);          /* its mode: the picture did that itself */
}
static void a_clock_that_stays_is_no_reason_to_stop(void) {
    g_back_fails = 1;
    start(R5, "crash");                         /* asked for after every picture that died, and for digital */
    pthread_join(T, NULL);
    CHECK(g_backs == MAX_FAILS + 1 && g_stocks == 1 && has("analog.status", "state=failed"));
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    file("analog.cmd", "set-mode digital\n");
    pthread_join(T, NULL);
    CHECK(g_rc == 0 && g_backs == 1 && g_stocks == 1 && has("analog.status", "state=digital"));
    g_back_fails = 0;
}
static void search_then_choose(void) {
    start("search common\n", "good");
    CHECK(until("analog.status", "searched") && has("scan-results.txt", "common"));
    usleep(50000);
    CHECK(g_stocks == 0);
    file("analog.cmd", R6);
    CHECK(until("analog.status", "name=R6"));
    end();
    CHECK(g_stocks == 1);
}
static void live_spectrum_then_choose(void) {
    start("search live common\n", "good");
    CHECK(until("analog.status", "state=live") && has("analog.status", "scope=common"));
    file("analog.cmd", R6);
    CHECK(until("analog.status", "name=R6"));
    end();
    CHECK(g_stocks == 1);
}
static void live_spectrum_no_ipc_keeps_mode(void) {
    start("search live all beef\n", "no-ipc");
    CHECK(until("analog.status", "live_error=1"));
    usleep(50000);
    /* Must NOT abandon saved analog mode or exit as a radio fault */
    CHECK(has("analog.conf", "mode=1") && g_stocks == 0);
    file("analog.cmd", R6);
    CHECK(until("analog.status", "name=R6"));
    end();
    CHECK(g_rc == 0 && g_stocks == 1);
}
static void live_spectrum_stops_when_requester_gone(void) {
    char lp[300];
    snprintf(lp, sizeof lp, "%s/%s", g_dir, SERVICE_LIST);
    int fd = open(lp, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    CHECK(fd >= 0 && flock(fd, LOCK_EX) == 0);
    start("search live common cafe\n", "good");
    CHECK(until("analog.status", "state=live") && has("analog.status", "req=cafe"));
    /* Simulate abrupt Search exit: release list.lock without sending a command */
    close(fd);
    CHECK(until("analog.status", "state=searched"));
    end();
    CHECK(g_rc == 0 && g_stocks == 1);
}
static void crashes_end_in_digital(void) {
    start(R5, "crash");
    pthread_join(T, NULL);
    CHECK(g_rc == 1 && g_stocks == 1 && g_loads == 1 + (MAX_FAILS - 2));
    CHECK(g_backs == MAX_FAILS + 1);            /* after every picture that died, and for digital */
    CHECK(modes(MAX_FAILS));
    CHECK(has("analog.status", "state=failed") && has("analog.conf", "mode=0") && !has("analog.conf", "mode=1") && has("analog.conf", "band=R"));
}
static void hang_is_restarted(void) {
    start(R5, "hang");
    for (int i = 0; i < 600 && g_loads < 2; i++) usleep(5000);
    CHECK(g_loads >= 2 && g_backs >= 1);        /* killed: its clock is put back */
    end();
    CHECK(g_stocks == 1);
}
/* The picture writes seldom, and by the new time what it wrote is ten minutes old */
static void clock_set_does_not_restart_the_picture(void) {
    start(R5, "seldom");
    CHECK(until("analog.status", "name=R5"));
    usleep(STALE_MS * 1500);
    for (int i = 0; i < 10; i++, usleep(20000)) {
        const struct timespec old = { .tv_sec = time(NULL) - 600 }, t[2] = { old, old };
        utimensat(AT_FDCWD, F.status, t, 0);
    }
    CHECK(g_backs == 0);                        /* nobody killed it */
    end();
}
static void stop_always_restores(void) {
    start(R5, "deaf");                          /* a child that ignores SIGTERM */
    CHECK(until("analog.status", "name=R5"));
    end();
    CHECK(g_rc == 0 && g_stocks == 1 && has("analog.conf", "mode=1"));
    CHECK(g_backs == 2);                        /* after the kill, and for digital */
    CHECK(modes(1));
    start(R5, "falls");                         /* a picture that dies while it is told to end: before the next one */
    CHECK(until("analog.status", "name=R5"));
    file("analog.cmd", R6);
    for (int i = 0; i < 400 && !g_backs; i++) usleep(5000);
    CHECK(g_backs == 1);
    end();
    start(NULL, "good");                        /* stopped in the middle of loading */
    pthread_join(T, NULL);
    start(R5, "good"); g_load_ms = 100000;
    for (int i = 0; i < 400 && !g_loads; i++) usleep(1000);
    end();
    CHECK(g_stocks == 1 && !has("radio", "-"));
}
static void radio_that_does_not_load(void) {
    g_load_fails = 2;
    start(R5, "good");
    CHECK(until("analog.status", "name=R5") && g_loads == 3);
    end();
    g_load_fails = 100;
    start(R5, "good");
    pthread_join(T, NULL);
    CHECK(g_rc == 1 && g_loads == MAX_FAILS && g_stocks == 1 && has("analog.conf", "mode=0"));
    g_load_fails = 0;
}
static void after_a_killed_service(void) {
    char b[64];
    get("/proc/sys/kernel/random/boot_id", b, sizeof b);
    file("radio", b);
    start(NULL, "good");                        /* nothing asked: clean up */
    pthread_join(T, NULL);
    CHECK(g_stocks == 1 && !has("radio", "-"));
    file("radio", "another-boot\n");            /* the power cycle did it already */
    start("set-mode digital\n", "good");
    pthread_join(T, NULL);
    CHECK(g_stocks == 0 && !has("radio", "-"));
}
static void only_one(void) {
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    volatile int q = 0;
    const pid_t pid = fork();
    CHECK(pid >= 0);
    if (pid == 0) {
        const int before = dup(STDERR_FILENO);
        close(before);
        const int starts = log_starts;
        const int rc = service(g_dir, "/proc/self/exe", "hook", &q);
        _exit(rc == 0 && log_starts == starts && g_stocks == 0 && dup(STDERR_FILENO) == before ? 0 : 1);
    }
    int st = 1;
    while (waitpid(-1, &st, 0) < 0 && errno == EINTR) { }
    CHECK(WIFEXITED(st) && WEXITSTATUS(st) == 0);
    CHECK(has("radio", "-"));
    end();
}

/* After 20 MHz the radio gives 10 MHz nothing until it is loaded again */
static void narrow_after_wide_gets_a_fresh_radio(void) {
    start(R5, "good");                          /* 20 MHz: no settings file */
    CHECK(until("analog.status", "name=R5") && g_loads == 1);
    file("analog.cmd", "search all\n");
    CHECK(until("analog.status", "searched") && g_loads == 2);
    file("analog.cmd", R6);
    CHECK(until("analog.status", "name=R6") && g_loads == 2);
    file("settings.conf", "bandwidth=10 MHz\n");
    for (int i = 0; i < 400 && g_loads < 3; i++) usleep(5000);
    CHECK(g_loads == 3 && until("analog.status", "name=R6"));
    file("analog.cmd", "search all\n");        /* 10 MHz after 10 MHz: the same radio */
    CHECK(until("analog.status", "searched") && g_loads == 3);
    end();
    gone("settings.conf");
}
static void search_without_samples_gets_a_fresh_radio(void) {
    gone("scan-results.txt.deaf");
    start("search all\n", "deaf-once");
    CHECK(until("analog.status", "searched") && g_loads == 2);
    end();
    gone("scan-results.txt.deaf");
}

static void list_gets_the_plane(void) {
    char p[128];
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    snprintf(p, sizeof p, "%s/%s", g_dir, SERVICE_LIST);
    int fd = open(p, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    CHECK(flock(fd, LOCK_EX) == 0 && until("analog.status", "state=paused"));
    file("analog.cmd", R6);                     /* chosen with the list still open */
    usleep(60000);
    CHECK(has("analog.status", "state=paused"));
    close(fd);                                  /* closed, or died */
    CHECK(until("analog.status", "name=R6") && g_loads == 1 && g_stocks == 0);
    fd = open(p, O_RDWR | O_CLOEXEC);
    CHECK(flock(fd, LOCK_EX) == 0);
    file("analog.cmd", "search all\n");         /* a search needs no plane */
    CHECK(until("analog.status", "searched"));
    end();
    CHECK(g_stocks == 1);
    close(fd);
}

static int quiet_comes(void) { for (int i = 0; i < 400 && !g_quiet; i++) usleep(5000); return g_quiet; }
static void module_is_quiet_while_analog_is_on(void) {
    start(R5, "good");
    CHECK(quiet_comes());
    file("analog.cmd", R6);
    CHECK(until("analog.status", "name=R6") && g_quiet && g_quiets == 1);
    file("analog.cmd", "set-mode digital\n");
    pthread_join(T, NULL);
    CHECK(!g_quiet);
    start("search all\n", "good");
    CHECK(quiet_comes());
    end();
    CHECK(!g_quiet);
    start(R5, "crash");
    pthread_join(T, NULL);
    CHECK(g_rc == 1 && !g_quiet);
    g_full = 1;                 /* the UI ended while it recorded */
    start(R5, "good");
    CHECK(quiet_comes() && g_full);
    end();
    CHECK(!g_full);
    g_full_late = 1;            /* the UI started a recording while the service was ending */
    start(R5, "good");
    CHECK(quiet_comes());
    end();
    CHECK(g_stocks == 1 && !g_full);
    g_full_late = 0;
    CHECK(!g_late);             /* before the radio, which may take longer than tgd waits */
}
static void module_is_left_to_the_updater_at_the_start(void) {
    g_up = TG_GFSK_UP_MS - 1;
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    usleep(60000);
    CHECK(!g_quiets);
    g_up = TG_GFSK_UP_MS;
    CHECK(quiet_comes());
    end();
    g_up = 1000000;
}
static void module_comes_back_after_a_killed_service(void) {
    char b[64];
    get("/proc/sys/kernel/random/boot_id", b, sizeof b);
    file("radio", b);
    g_quiet = 1;
    start(NULL, "good");
    pthread_join(T, NULL);
    CHECK(!g_quiet);
}
static void module_comes_back_for_an_armed_aircraft(void) {
    char b[64];
    get("/proc/sys/kernel/random/boot_id", b, sizeof b);
    file("radio", b);                               /* a killed service's, its module still quiet */
    g_quiet = 1;
    g_arms = g_linked = 1; g_load_fails = 100;
    start(R5, "good");
    pthread_join(T, NULL);
    CHECK(!g_stocks && !g_quiet);                   /* the radio waits, the remote's link does not */
    g_arms = g_linked = g_load_fails = 0;
    gone("flying"); gone("radio");
}
#define NONE  "link=0\nvideo=0\n"
#define WEAK  "link=0\nvideo=1\n"
#define THERE "link=1\nvideo=1\n"
static int stays(int quiet, int ms) { for (; ms > 0; ms -= 5, usleep(5000)) if (g_quiet != quiet) return 0; return 1; }
static int wakes(void) { for (int i = 0; i < 300 && g_quiet; i++) usleep(5000); return !g_quiet; }
static void link_is(const char *s) {        /* in one piece, and until the service has seen it */
    file("link.new", s);
    if (rename("link.new", "link") != 0) fails++;
    until("analog.status", s);
    usleep(30000);
}
static void clock_set_without_a_signal(void) {
    file("link", NONE);
    int64_t t = mono_ms();
    start(R5, "good");
    CHECK(quiet_comes() && mono_ms() - t >= SAVE_MS);           /* a set just before analog is not known */
    CHECK(until("analog.status", NONE));
    g_drift = 30; CHECK(stays(1, 150)); g_drift = -30; CHECK(stays(1, 150)); g_drift = 0;    /* slewing, however far it goes */
    g_clock += SET_MS - 1; CHECK(stays(1, 60));
    g_clock += 600000; CHECK(wakes());
    t = mono_ms();
    CHECK(quiet_comes() && mono_ms() - t >= SAVE_MS - 10);
    CHECK(stays(1, 150) && g_wakes == 1);                       /* once for one set */
    g_clock -= 600000; CHECK(wakes());
    usleep(50000);
    g_clock += 5000; t = mono_ms();                             /* another during it: the time starts again */
    CHECK(quiet_comes() && mono_ms() - t >= SAVE_MS - 10 && g_wakes == 2);
    g_clock += 600000; CHECK(wakes());
    end();                                                      /* leaving meanwhile */
    CHECK(!g_quiet && g_rc == 0);
}
static void clock_set_with_a_signal(void) {
    file("link", THERE);
    start(R5, "good");
    CHECK(quiet_comes());
    link_is(NONE); CHECK(stays(1, CALM_MS + 100));              /* no set seen: nothing to wake it for */
    link_is(THERE);
    g_clock += 600000; CHECK(stays(1, CALM_MS + 100));
    link_is(NONE); CHECK(stays(1, CALM_MS / 2));                /* a dropout */
    link_is(THERE);
    link_is(NONE); CHECK(stays(1, CALM_MS / 2));
    link_is(WEAK);                                              /* neither: starts again too */
    link_is(NONE); CHECK(stays(1, CALM_MS / 2));
    file("analog.cmd", R6); CHECK(until("analog.status", "name=R6"));   /* so does a new picture */
    CHECK(stays(1, CALM_MS / 2) && !g_wakes);
    CHECK(wakes());
    file("link.new", THERE); if (rename("link.new", "link") != 0) fails++;
    CHECK(quiet_comes() && stays(1, CALM_MS + 100) && g_wakes == 1);    /* back during the wake: quiet, and still to do */
    link_is(NONE); CHECK(wakes()); CHECK(quiet_comes());
    CHECK(stays(1, CALM_MS + 100) && g_wakes == 2);
    link_is(THERE); g_clock += 600000; CHECK(stays(1, 60));
    end();
    CHECK(!g_quiet);                                            /* leaving analog saves it */
}
static void clock_set_without_a_picture(void) {
    file("link", NONE);
    start("search all\n", "good");
    CHECK(until("analog.status", "state=searched") && quiet_comes());
    g_clock += 600000; CHECK(stays(1, CALM_MS + 100));
    file("analog.cmd", R5); CHECK(wakes()); CHECK(quiet_comes());
    end();
    char b[64];                                                 /* after a killed service: was there a signal? */
    get("/proc/sys/kernel/random/boot_id", b, sizeof b);
    file("radio", b);
    start(R5, "good");
    CHECK(quiet_comes() && until("analog.status", NONE));
    g_clock += 600000; CHECK(stays(1, CALM_MS / 2)); CHECK(wakes());
    end();
}
static void clock_set_with_the_module_quiet_before_analog(void) {
    file("link", NONE);
    g_quiet = 1;                                                /* by another mod */
    start(R5, "good");
    CHECK(until("analog.status", NONE));
    g_clock += 600000;
    CHECK(wakes()); CHECK(quiet_comes() && g_quiets == 2);
    CHECK(stays(1, 150));
    end();
}
/* the module could not be made quiet: as before, once and no more */
static void clock_set_while_the_module_stays(void) {
    file("link", NONE);
    g_quiet_fails = 1;
    start(R5, "good");
    CHECK(until("analog.status", NONE));
    for (int i = 0; i < 400 && !g_quiets; i++) usleep(5000);
    g_clock += 600000; usleep(200000);
    CHECK(g_quiets == 1);
    end();
    g_quiet_fails = 0;
    gone("link");
}
static void module_that_stays_is_no_reason_to_stop(void) {
    g_quiet_fails = 1;
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    usleep(100000);
    CHECK(g_quiets == 1 && until("analog.status", "name=R5"));
    end();
    CHECK(g_rc == 0);
    g_quiet_fails = 0;
}

/* The audience: a third kind of child, on the radio like a search */
static int spawns(void) {
    char p[128], b[512];
    snprintf(p, sizeof p, "%s/audience.spawns", g_dir);
    if (get(p, b, sizeof b) <= 0) return 0;
    int n = 0;
    for (const char *c = b; (c = strchr(c, '\n')); c++) n++;
    return n;
}
static int spawned(int n) { for (int i = 0; i < 400 && spawns() < n; i++) usleep(5000); return spawns() >= n; }

static void audience_runs_on_the_radio(void) {
    start(R5, "good");
    CHECK(until("analog.status", "name=R5") && g_loads == 1);
    file("analog.cmd", "audience start\n");
    CHECK(until("analog.status", "state=audience") && spawned(1));
    CHECK(has("audience.spawns", g_dir) && has("audience.spawns", "/analog\n"));         /* analog_view audience <dir> <run> */
    CHECK(g_loads == 1 && g_stocks == 0);                   /* the audience streams the picture's 20 MHz: no load before it */
    file("analog.cmd", "audience stop\n");
    CHECK(until("analog.status", "freq=5806 name=R5"));     /* the picture it left */
    CHECK(spawns() == 1 && g_loads == 1 && g_stocks == 0);
    end();
    CHECK(g_rc == 0 && g_stocks == 1 && has("analog.conf", "mode=1"));
}
/* ... but a 10 MHz audience after a 20 MHz picture needs the radio loaded again, as a 10 MHz picture does */
static void narrow_audience_after_wide_gets_a_fresh_radio(void) {
    start(R5, "good");
    CHECK(until("analog.status", "name=R5") && g_loads == 1);
    file("settings.conf", "bandwidth=10 MHz\n");
    for (int i = 0; i < 400 && g_loads < 2; i++) usleep(5000);      /* the picture starts again at 10 MHz */
    CHECK(g_loads == 2 && until("analog.status", "name=R5"));
    file("analog.cmd", "audience start\n");
    CHECK(until("analog.status", "state=audience") && spawned(1));
    CHECK(g_loads == 2);                                    /* 10 MHz after 10 MHz: the same radio */
    end();
    gone("settings.conf");
}
static void audience_is_refused_without_analog_or_while_flying(void) {
    g_conf = "locked=1\nband=R\nmode=0\n";
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    file("analog.cmd", "audience start\n");                 /* not in analog mode */
    usleep(80000);
    CHECK(!spawns() && !has("analog.status", "state=audience") && has("analog.status", "name=R5"));
    end();
    g_conf = "locked=1\nband=R\nmode=1\n";
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    file("flying", "");
    file("analog.cmd", "audience start\n");                 /* an O4 aircraft is armed */
    usleep(80000);
    CHECK(!spawns() && !has("analog.status", "state=audience") && has("analog.status", "name=R5"));
    file("analog.cmd", "audience stop\n");                  /* nothing to stop */
    usleep(80000);
    CHECK(g_loads == 1 && has("analog.status", "name=R5"));
    end();
    gone("flying");
    CHECK(g_stocks == 1);
}
static void audience_that_ends_returns_to_the_picture(void) {
    start(R5 R6, "aud-ends");
    CHECK(until("analog.status", "name=R6"));
    file("analog.cmd", "audience start\n");
    CHECK(spawned(1));
    CHECK(until("analog.status", "state=viewing") && has("analog.status", "name=R6"));   /* exit 0: the last picture */
    usleep(40000);
    CHECK(spawns() == 1 && g_stocks == 0);                  /* a clean end is no failure and starts nothing again */
    end();
}
static void audience_picks_a_channel(void) {
    start(R5, "aud-pick");
    CHECK(until("analog.status", "name=R5"));
    file("analog.cmd", "audience start\n");
    CHECK(spawned(1) && until("analog.status", "freq=5843 name=R6"));
    usleep(40000);
    CHECK(spawns() == 1);
    end();
    CHECK(g_stocks == 1);
}
static void a_new_channel_ends_the_audience(void) {
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    file("analog.cmd", "audience start\n");
    CHECK(until("analog.status", "state=audience"));
    file("analog.cmd", R6);
    CHECK(until("analog.status", "freq=5843 name=R6"));
    CHECK(g_loads == 1 && g_stocks == 0 && spawns() == 1);  /* the same radio: the audience was 20 MHz too */
    end();
}
static void audience_returns_to_the_remembered_channel(void) {
    g_conf = "mode=1\nlocked=1\nband=R\nchannel=4\nfreq_mhz=5806\n";     /* the channel list's: 0-based */
    start("audience start\n", "good");                      /* the first command, no picture before it */
    CHECK(until("analog.status", "state=audience"));
    file("analog.cmd", "audience stop\n");
    CHECK(until("analog.status", "freq=5806 name=R5"));
    end();
    g_conf = "mode=1\nlocked=1\nband=R\n";                  /* none remembered: a search */
    start("audience start\n", "good");
    CHECK(until("analog.status", "state=audience"));
    file("analog.cmd", "audience stop\n");
    CHECK(until("analog.status", "searched") && has("scan-results.txt", "common"));
    end();
    g_conf = "locked=1\nband=R\nmode=1\n";
}
static void audience_without_samples_gets_a_fresh_radio(void) {
    start("audience start\n", "aud-deaf-once");
    CHECK(spawned(2) && g_loads == 2 && has("analog.status", "state=audience"));     /* once at the start, once after */
    end();
    CHECK(g_rc == 0 && g_stocks == 1);
}
static void audience_that_dies_is_a_failure(void) {
    start(R5, "aud-crash");
    CHECK(until("analog.status", "name=R5"));
    file("analog.cmd", "audience start\n");
    CHECK(spawned(MAX_FAILS));                              /* as often as a search is tried */
    CHECK(until("analog.status", "state=viewing") && has("analog.status", "name=R5"));    /* then the picture it left, analog stays on */
    usleep(80000);
    CHECK(spawns() == MAX_FAILS && g_stocks == 0 && has("analog.conf", "mode=1"));
    end();
    CHECK(g_rc == 0 && g_stocks == 1);
}

static void audience_that_hangs_is_restarted(void) {
    start(R5, "aud-hang");
    CHECK(until("analog.status", "name=R5"));
    file("analog.cmd", "audience start\n");
    CHECK(spawned(1));
    CHECK(spawned(2) && g_backs == 0);                      /* no touch for STALE_MS: killed, started again */
    end();
    CHECK(g_rc == 0 && g_stocks == 1);
}
static void audience_that_keeps_alive_is_left_alone(void) {
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    file("analog.cmd", "audience start\n");
    CHECK(spawned(1));
    usleep(3 * (STALE_MS) * 1000);                          /* three times what a hung one is given */
    CHECK(spawns() == 1 && has("analog.status", "state=audience"));
    end();
}

/* ---- the radio's park (load.c radio_hold, ddr.c) ---- */
static void request(int on) {
    if (on) file(TG_POWER_REQUEST_FILE, "");
    else gone(TG_POWER_REQUEST_FILE);
}
/* exactly this text: "200" is in "2000" too */
static int is(const char *name, const char *text) { char p[128], b[64]; snprintf(p, sizeof p, "%s/%s", g_dir, name); return get(p, b, sizeof b) >= 0 && !strcmp(b, text); }
static int until_is(const char *name, const char *text) { for (int i = 0; i < 400; i++, usleep(5000)) if (is(name, text)) return 1; return 0; }
static void sysfs(const char *set) {
    if (mkdir("devfreq", 0755) && errno != EEXIST) fails++;
    if (mkdir("devfreq/userspace", 0755) && errno != EEXIST) fails++;
    file("devfreq/governor", "userspace\n"); file("devfreq/userspace/set_freq", set); file("devfreq/cur_freq", "4000000000\n");
}
#define SET_FREQ "devfreq/userspace/set_freq"

/* Never parked: no handler of ours in front of the crash signals */
static void on_old_crash(int sig) { (void)sig; _exit(42); }
static void without_a_park_no_crash_handler(void) {
    struct sigaction old = { .sa_handler = on_old_crash }, now;
    sigaction(SIGSEGV, &old, NULL);
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    end();
    sigaction(SIGSEGV, NULL, &now);
    CHECK(now.sa_handler == on_old_crash);
    signal(SIGSEGV, SIG_DFL);
}

static void park_and_back(void) {
    g_holds = 0;
    request(0);
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    request(1);
    CHECK(until("analog.status", "state=parked") && has("analog.status", "channel=R5"));
    CHECK(g_holds == 1 && g_held && g_loads == 1 && g_stocks == 0);
    request(0);
    CHECK(until("analog.status", "name=R5"));
    CHECK(g_loads == 2 && !g_held && g_stocks == 0);   /* back through the usual load */
    request(1);                                         /* a second park on the same channel says so again */
    CHECK(until("analog.status", "state=parked") && g_holds == 2);
    request(0);
    CHECK(until("analog.status", "name=R5"));
    file("analog.cmd", "set-mode digital\n");
    pthread_join(T, NULL);
    CHECK(g_rc == 0 && g_stocks == 1 && has("analog.status", "state=digital"));
}

static void parked_goggles_leave_for_digital(void) {
    g_holds = 0;
    request(1);
    start(R5, "good");
    CHECK(until("analog.status", "state=parked") && g_loads == 1);     /* parked only once the radio was ours */
    file("analog.cmd", R6);                            /* a new channel: still parked, on it */
    CHECK(until("analog.status", "channel=R6"));
    CHECK(has("analog.status", "state=parked") && g_holds == 1);
    file("analog.cmd", "set-mode digital\n");
    pthread_join(T, NULL);
    CHECK(g_rc == 0 && g_stocks == 1 && !g_held && has("analog.status", "state=digital"));
    request(0);
}

static void a_parked_status_names_the_channel_and_is_written(void) {
    char tmp[128];
    snprintf(tmp, sizeof tmp, "%s/analog.status.tmp", g_dir);
    start("set-mode analog band R ch 7 freq 5880\n", "good");
    CHECK(until("analog.status", "name=R7"));
    CHECK(mkdir(tmp, 0755) == 0);                       /* the status cannot be written as the park begins */
    request(1);
    usleep(100000);
    CHECK(g_held && !has("analog.status", "state=parked"));
    CHECK(rmdir(tmp) == 0 && until("analog.status", "state=parked"));
    file("analog.cmd", "set-mode analog band F ch 8 freq 5880\n");         /* the same frequency by its other name */
    CHECK(until("analog.status", "channel=F8"));
    end();
    request(0);
}

static void a_radio_whose_load_failed_is_not_parked(void) {
    request(1);
    g_load_fails = 1;                                   /* DJI's service may run after it */
    start(R5, "good");
    CHECK(until("analog.status", "state=parked") && g_loads == 2);
    end();
    request(0);
}

static void a_search_unparks(void) {
    request(1);
    start(R5, "good");
    CHECK(until("analog.status", "state=parked"));
    file("analog.cmd", "search common\n");
    CHECK(until("analog.status", "searched") && !g_held);
    end();
    CHECK(g_stocks == 1);
    request(0);
}

/* the request stays all the while: the Audience is not parked under, and the picture after it is */
static void the_audience_unparks(void) {
    g_holds = 0;
    request(1);
    start(R5, "good");
    CHECK(until("analog.status", "state=parked"));
    file("analog.cmd", "audience start\n");
    CHECK(until("analog.status", "state=audience") && spawned(1) && !g_held);
    usleep(50000);
    CHECK(has("analog.status", "state=audience") && g_holds == 1);
    file("analog.cmd", "audience stop\n");
    CHECK(until("analog.status", "state=parked") && g_holds == 2);
    end();
    CHECK(g_stocks == 1);
    request(0);
}

static void a_stop_while_parked_hands_the_radio_back(void) {
    request(1);
    start(R5, "good");
    CHECK(until("analog.status", "state=parked"));
    end();
    CHECK(g_stocks == 1 && !g_held);
    request(0);
}

static void an_armed_aircraft_is_never_parked_under(void) {
    g_holds = 0;
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    file("flying", "");
    request(1);
    usleep(100000);
    CHECK(g_holds == 0 && has("analog.status", "name=R5"));
    gone("flying");
    CHECK(until("analog.status", "state=parked") && g_holds == 1);
    end();
    request(0);
}

/* A whole round of the service from here on: each takes the command file first, and drops a line it does not know */
static void a_round(void) {
    char p[128];
    snprintf(p, sizeof p, "%s/analog.cmd", g_dir);
    for (int k = 0; k < 2; k++) {
        file("analog.cmd", "?\n");
        for (int i = 0; i < 400 && access(p, F_OK) == 0; i++) usleep(5000);
        CHECK(access(p, F_OK) != 0);
    }
}

static void an_aircraft_armed_while_the_picture_ends_is_not_parked_under(void) {
    sysfs("4000000000\n");
    g_hold_tries = 0;
    start(R5, "arms");
    CHECK(until("analog.status", "name=R5"));
    request(1);
    CHECK(until("flying", "") && until("analog.status", "name=R5"));
    a_round();
    CHECK(g_hold_tries == 0 && is(SET_FREQ, "4000000000\n") && until("analog.status", "name=R5"));
    request(0);
    end();
    gone("flying");
}

static void a_park_released_with_the_list_open_says_paused(void) {
    char p[128];
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    snprintf(p, sizeof p, "%s/%s", g_dir, SERVICE_LIST);
    const int fd = open(p, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    CHECK(flock(fd, LOCK_EX) == 0 && until("analog.status", "state=paused"));
    request(1);
    CHECK(until("analog.status", "state=parked"));
    request(0);
    CHECK(until("analog.status", "state=paused"));
    close(fd);
    CHECK(until("analog.status", "name=R5"));
    end();
}

static void a_radio_that_cannot_be_held_keeps_its_picture(void) {
    g_holds = 0;
    g_hold_tries = 0;
    g_hold_fails = 1;
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    const int loads = g_loads;
    request(1);
    usleep(100000);
    CHECK(has("analog.status", "name=R5") && g_loads == loads && g_hold_tries == 1);       /* one try, then the picture again */
    request(0);
    usleep(30000);
    g_hold_fails = 0;
    request(1);
    CHECK(until("analog.status", "state=parked"));
    end();
    request(0);
}

static void a_park_lowers_ddr_and_puts_it_back(void) {
    sysfs("undefined\n");                               /* as after a boot: the value to put back is cur_freq's */
    request(1);
    start(R5, "good");
    CHECK(until("analog.status", "state=parked"));
    CHECK(until_is(SET_FREQ, "2000000000\n") && has(TG_POWER_DDR_SAVED, "4000000000"));
    request(0);                                         /* released: back before the picture */
    CHECK(until("analog.status", "name=R5") && is(SET_FREQ, "4000000000\n") && !has(TG_POWER_DDR_SAVED, ""));
    request(1);                                         /* a second park lowers it again */
    CHECK(until_is(SET_FREQ, "2000000000\n"));
    file("analog.cmd", "set-mode digital\n");           /* and on the way out */
    pthread_join(T, NULL);
    CHECK(is(SET_FREQ, "4000000000\n") && !has(TG_POWER_DDR_SAVED, "") && g_stocks == 1);
    request(0);
}

/* A real fault while parked with DDR down: DDR back, then the handler that was there before, with the fault's siginfo */
static void on_old_fault(int sig, siginfo_t *info, void *uc) { (void)sig; (void)uc; _exit(info->si_code == SEGV_MAPERR ? 42 : 43); }
static void a_crash_while_parked_puts_ddr_back_and_chains(void) {
    sysfs("4000000000\n");
    request(1);
    const pid_t p = fork();
    if (p == 0) {
        struct sigaction old = { .sa_sigaction = on_old_fault, .sa_flags = SA_SIGINFO };
        sigaction(SIGSEGV, &old, NULL);
        start(R5, "good");
        if (!until_is(SET_FREQ, "2000000000\n")) _exit(1);
        *(volatile int *)(uintptr_t)16 = 0;
        _exit(2);
    }
    int st = 0;
    waitpid(p, &st, 0);
    CHECK(WIFEXITED(st) && WEXITSTATUS(st) == 42);
    CHECK(is(SET_FREQ, "4000000000\n"));
    gone(TG_POWER_DDR_SAVED);
    request(0);
}

static void a_killed_service_s_ddr_goes_back(void) {
    char boot[64], saved[128];
    sysfs("2000000000\n");
    get("/proc/sys/kernel/random/boot_id", boot, sizeof boot);
    snprintf(saved, sizeof saved, "%.*s\n4000000000\n", (int)strcspn(boot, "\n"), boot);
    file(TG_POWER_DDR_SAVED, saved);
    start(R5, "good");
    CHECK(until("analog.status", "name=R5"));
    CHECK(is(SET_FREQ, "4000000000\n") && !has(TG_POWER_DDR_SAVED, ""));
    end();
}

int main(int argc, char **argv) {
    if (argc > 1) return child(argc, argv);
    signal(SIGUSR1, on_quit);
    if (!freopen("/dev/null", "w", stderr)) return 1;
    snprintf(g_dir, sizeof g_dir, "/tmp/tg-service-XXXXXX");
    if (!mkdtemp(g_dir)) return 1;
    snprintf(g_settings, sizeof g_settings, "%s/settings.conf", g_dir);
    setenv("SETTINGS", g_settings, 1);
    snprintf(g_panel, sizeof g_panel, "%s/panel", g_dir);
    setenv("PANEL", g_panel, 1);
    if (chdir(g_dir) != 0) return 1;
    giving_up_keeps_unknown_keys(); service_lines_have_a_stamp();
    log_stays_small(); log_stays_small_while_viewing(); linked_radio_is_loaded_again(); no_command_is_lost(); half_a_command_is_taken_back(); giving_up_spares_a_newer_choice(); an_armed_aircraft_keeps_its_radio(); nor_is_it_taken_by_a_second_try(); commands(); view_retune_leave(); a_clock_that_stays_is_no_reason_to_stop(); search_then_choose(); live_spectrum_then_choose(); live_spectrum_no_ipc_keeps_mode(); live_spectrum_stops_when_requester_gone(); crashes_end_in_digital(); hang_is_restarted(); clock_set_does_not_restart_the_picture();
    stop_always_restores(); radio_that_does_not_load(); after_a_killed_service(); only_one(); list_gets_the_plane();
    narrow_after_wide_gets_a_fresh_radio(); search_without_samples_gets_a_fresh_radio();
    module_is_quiet_while_analog_is_on(); module_is_left_to_the_updater_at_the_start(); module_comes_back_after_a_killed_service();
    module_comes_back_for_an_armed_aircraft(); module_that_stays_is_no_reason_to_stop();
    clock_set_without_a_signal(); clock_set_with_a_signal(); clock_set_without_a_picture(); clock_set_with_the_module_quiet_before_analog(); clock_set_while_the_module_stays();
    audience_runs_on_the_radio(); narrow_audience_after_wide_gets_a_fresh_radio(); audience_is_refused_without_analog_or_while_flying(); audience_that_ends_returns_to_the_picture();
    audience_picks_a_channel(); a_new_channel_ends_the_audience(); audience_returns_to_the_remembered_channel();
    audience_without_samples_gets_a_fresh_radio(); audience_that_dies_is_a_failure();
    audience_that_hangs_is_restarted(); audience_that_keeps_alive_is_left_alone();
    without_a_park_no_crash_handler(); a_crash_while_parked_puts_ddr_back_and_chains();   /* before this process parks: the handler goes in once */
    park_and_back(); parked_goggles_leave_for_digital(); a_parked_status_names_the_channel_and_is_written(); a_radio_whose_load_failed_is_not_parked(); a_search_unparks();
    the_audience_unparks(); a_stop_while_parked_hands_the_radio_back(); an_armed_aircraft_is_never_parked_under(); an_aircraft_armed_while_the_picture_ends_is_not_parked_under();
    a_park_released_with_the_list_open_says_paused(); a_radio_that_cannot_be_held_keeps_its_picture();
    a_park_lowers_ddr_and_puts_it_back(); a_killed_service_s_ddr_goes_back();
    CHECK(log_starts > 0 && log_starts == log_stops);
    char c[100];
    snprintf(c, sizeof c, "rm -rf %s", g_dir);
    if (system(c) != 0) fails++;
    puts(fails ? "FAILED" : "ok");
    return fails != 0;
}
