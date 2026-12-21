// Every line that reaches service.log carries the monotonic clock, whoever printed it.
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/prctl.h>
#include <signal.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include "../view/logstamp.c"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { if (fails++ < 400) fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); } } while (0)
#define PAD "x_______________________________________________________________________________"

static int64_t now_ms(void) { return mono_ms(); }

/* A process the service started: its stdout and stderr are the pipe. "foreign" prints like DJI's library (stdout, no
 * flush of its own, a time in each line); "cut" writes a block that ends inside a line, the way a full stdio buffer does. */
static int child(const char *what) {
    if (!strcmp(what, "foreign")) {
        logstamp_lines();
        for (int i = 0; i < 40; i++) {
            printf("foreign %d made %lld\n", i, (long long)now_ms());
            usleep(10000);
        }
        return 0;
    }
    if (!strcmp(what, "cut")) {         /* the rest only once the parent writes to fd 3, after it saw the half closed */
        char go;
        if (write(STDOUT_FILENO, "foreign half ", 13) != 13) return 1;
        if (read(3, &go, 1) < 0) return 1;
        if (write(STDOUT_FILENO, "of a line\n", 10) != 10) return 1;
        return 0;
    }
    if (!strcmp(what, "piece")) {       /* a DJI line cut short of the line buffer; fd 4 says it is out, fd 3 lets it end */
        char go, piece[2100];
        const int k = snprintf(piece, sizeof piece, "2026-12-19 16:29:22.532 22131 22137 DUSS26 :");
        memset(piece + k, 'x', 2040);
        if (write(STDOUT_FILENO, piece, (size_t)k + 2040) != k + 2040) return 1;
        if (write(4, "r", 1) != 1 || read(3, &go, 1) < 0) return 1;
        if (write(STDOUT_FILENO, "\n", 1) != 1) return 1;
        return 0;
    }
    if (!strcmp(what, "piece-err")) {   /* the same piece, then a line of its own on stderr while the piece is open */
        char go, piece[2100];
        const int k = snprintf(piece, sizeof piece, "2026-12-19 16:29:22.532 22131 22137 DUSS26 :");
        memset(piece + k, 'x', 2040);
        if (write(STDOUT_FILENO, piece, (size_t)k + 2040) != k + 2040) return 1;
        usleep(5000);
        if (write(STDERR_FILENO, "child: own line\n", 16) != 16) return 1;
        if (write(4, "r", 1) != 1 || read(3, &go, 1) < 0) return 1;
        if (write(STDOUT_FILENO, "\n", 1) != 1) return 1;
        return 0;
    }
    if (!strcmp(what, "frag")) {        /* a short DJI piece; what comes once fd 3 lets it go on is a line of its own */
        char go;
        static const char frag[] = "2026-12-19 16:29:22.532 22131 22137 DUSS26 :frag";
        if (write(STDOUT_FILENO, frag, sizeof frag - 1) != (ssize_t)sizeof frag - 1) return 1;
        if (write(4, "r", 1) != 1 || read(3, &go, 1) < 0) return 1;
        if (write(STDOUT_FILENO, "tail\n", 5) != 5) return 1;
        return 0;
    }
    if (!strcmp(what, "dji")) {         /* DJI's library: its own tag, in stdout; ours in between */
        logstamp_lines();
        for (int i = 0; i < 20; i++) {
            printf("2026-12-19 16:29:22.532 22131 22137 DUSS26 :DISPSRVW: made %lld\n", (long long)now_ms());
            fprintf(stderr, "ours %d\n", i);
            if (i % 5 == 0) printf("I DUSS7F : 1,10,real_soc:84 made %lld\n", (long long)now_ms());
            usleep(5000);
        }
        return 0;
    }
    if (!strcmp(what, "own")) {
        for (int i = 0; i < 300; i++) fprintf(stderr, "own %d %s\n", i, PAD);
        return 0;
    }
    return 2;
}

static void run_child(const char *what) {
    char exe[300];
    const ssize_t k = readlink("/proc/self/exe", exe, sizeof exe - 1);
    exe[k > 0 ? k : 0] = 0;
    const pid_t p = fork();
    if (p == 0) { execl(exe, exe, what, (char *)NULL); _exit(127); }
    int st = 0;
    if (p > 0) waitpid(p, &st, 0);
    CHECK(p > 0 && WIFEXITED(st) && WEXITSTATUS(st) == 0);
}

static int read_log(int fd, char *text, size_t n) {
    const ssize_t k = pread(fd, text, n - 1, 0);
    text[k > 0 ? k : 0] = 0;
    return k > 0;
}

/* The stamp in ms of the line of `text` that holds `what`; -1 when none does. A stamp is when the collector read the
 * line's first bytes. */
static int64_t stamp_of(const char *text, const char *what) {
    const char *l = strstr(text, what);
    if (!l) return -1;
    while (l > text && l[-1] != '\n') l--;
    long long s, ms;
    if (sscanf(l, "[%lld.%03lld]", &s, &ms) != 2) return -1;
    return s * 1000 + ms;
}

static char svc_text[1 << 16], dji_text[1 << 16];

/* The service, with a child in `mode` (NULL: none) that waits on fd 3 after it said on fd 4 that it is ready; `between`
 * runs in the service in that time. svc_text and dji_text get what the two files hold afterwards. */
static void with_kid(int fd, int dfd, const char *mode, void (*between)(void)) {
    if (ftruncate(fd, 0) != 0) fails++;
    const int so = dup(STDOUT_FILENO), se = dup(STDERR_FILENO);
    dup2(fd, STDERR_FILENO);
    CHECK(logstamp_start(-1) == 0);      /* empties DJI's file */
    int go[2], ready[2];
    CHECK(pipe(go) == 0 && pipe(ready) == 0);
    pid_t kid = -1;
    if (mode && (kid = fork()) == 0) {
        logstamp_child();
        dup2(go[0], 3);
        dup2(ready[1], 4);
        execl("/proc/self/exe", "x", mode, (char *)NULL);
        _exit(127);
    }
    close(go[0]);
    close(ready[1]);
    char r;
    if (mode) CHECK(read(ready[0], &r, 1) == 1);
    between();
    if (mode && write(go[1], "g", 1) != 1) fails++;
    close(go[1]);
    close(ready[0]);
    if (kid > 0) waitpid(kid, NULL, 0);
    logstamp_stop();
    dup2(se, STDERR_FILENO); dup2(so, STDOUT_FILENO);
    close(se); close(so);
    CHECK(read_log(fd, svc_text, sizeof svc_text));
    read_log(dfd, dji_text, sizeof dji_text);
}

static void svc_line(void) {
    usleep(5000);
    fprintf(stderr, "service: asked for digital\n");
    usleep(20000);
}

/* what the libraries in the service print goes to its stdout, beside DJI's lines */
static void svc_out_line(void) {
    usleep(5000);
    printf("service: on stdout\n");
    usleep(20000);
}

static void svc_piece(void) {
    printf("2026-12-19 16:29:22.532 22131 22137 DUSS26 :%s", PAD);
    fflush(stdout);
    usleep(5000);
    fprintf(stderr, "service: own line\n");
    usleep(20000);
    printf("\n");
    fflush(stdout);
}

/* Straddle the fragment deadline with headroom on both sides, but less than one idle period between writes. */
static void svc_then_late_tail(void) {
    usleep(33000);
    fprintf(stderr, "service: asked for digital\n");
    usleep(33000);
}

/* Force an idle pass after the first read of a single atomic write, without depending on a scheduler stall. */
static void atomic_line(int fd, const char *dji) {
    int p[2];
    CHECK(pipe(p) == 0);
    char line[1502] = "DUSS26 :";
    const size_t prefix = strlen(line);
    memset(line + prefix, 'x', sizeof line - prefix - 2);
    line[sizeof line - 2] = '\n';
    CHECK(write(p[1], line, sizeof line - 1) == (ssize_t)sizeof line - 1);
    close(p[1]);
    CHECK(ftruncate(fd, 0) == 0);
    O[0].fd = fd;
    O[1].fd = open(dji, O_RDWR | O_TRUNC);
    CHECK(O[1].fd >= 0);
    in_t input = { .fd = p[0], .to = -1 };
    CHECK(take(&input) == 0);
    close_line(&input);
    while (take(&input) == 0) {}
    flush_all();
    CHECK(!read_log(fd, svc_text, sizeof svc_text));
    CHECK(read_log(O[1].fd, dji_text, sizeof dji_text) && strstr(dji_text, line));
    close(O[1].fd);
    close(p[0]);
}

/* Reap the orphaned writers and reader here. The picture prints only after its service has exited. */
static void after_service_exit(int fd, int dfd) {
    int go[2], st;
    CHECK(prctl(PR_SET_CHILD_SUBREAPER, 1) == 0);
    CHECK(pipe(go) == 0);
    const pid_t service = fork();
    if (!service) {
        close(go[1]);
        signal(SIGPIPE, SIG_IGN);
        dup2(fd, STDERR_FILENO);
        if (logstamp_start(-1) < 0) _exit(1);
        const pid_t kid = fork();
        if (!kid) {
            char c;
            logstamp_child();
            if (read(go[0], &c, 1) != 0) _exit(2);
            if (dprintf(STDERR_FILENO, "picture: cleanup\n") < 0) _exit(3);
            _exit(0);
        }
        dprintf(STDOUT_FILENO, "DUSS26 :last\n");
        _exit(kid < 0);
    }
    close(go[0]);
    CHECK(service > 0 && waitpid(service, &st, 0) == service && st == 0);
    close(go[1]);
    while (wait(&st) > 0) CHECK(st == 0);
    CHECK(read_log(fd, svc_text, sizeof svc_text) && strstr(svc_text, "] picture: cleanup\n"));
    CHECK(read_log(dfd, dji_text, sizeof dji_text) && strstr(dji_text, "] DUSS26 :last\n"));
}

static void failed_dji_write(int fd) {
    CHECK(ftruncate(fd, 0) == 0);
    O[0].fd = fd;
    O[1].fd = open("/dev/full", O_WRONLY);
    CHECK(O[1].fd >= 0);
    put_line("DUSS26 :first\n", 14, 1, -1);
    flush_all();
    put_line("DUSS26 :again\n", 14, 2, -1);
    flush_all();
    CHECK(read_log(fd, svc_text, sizeof svc_text) && strstr(svc_text, "] DUSS26 :first\n") && strstr(svc_text, "] DUSS26 :again\n"));
}

int main(int argc, char **argv) {
    if (argc == 2) return child(argv[1]);
    char dir[] = "/tmp/tg-logstamp-XXXXXX", path[64], dji[64], text[1 << 20];
    if (!mkdtemp(dir)) return 2;
    snprintf(path, sizeof path, "%s/" TG_SERVICE_LOG_FILE, dir);
    snprintf(dji, sizeof dji, "%s/" TG_SERVICE_LOG_DJI_FILE, dir);
    const int fd = open(path, O_RDWR | O_CREAT | O_TRUNC, 0644), so = dup(STDOUT_FILENO), se = dup(STDERR_FILENO);
    if (fd < 0 || so < 0 || se < 0 || fcntl(fd, F_SETFL, O_APPEND) < 0) return 2;     /* as entry.c opens it */
    dup2(fd, STDERR_FILENO);
    const int64_t t0 = now_ms();
    CHECK(logstamp_start(-1) == 0);
    fprintf(stderr, "radio: one\n");
    printf("stats | two\n");
    if (system("echo child three >&2") != 0) fails++;
    usleep(20000);
    fprintf(stderr, "four, never ended");
    logstamp_stop();
    const int64_t t1 = now_ms();
    dup2(se, STDERR_FILENO); dup2(so, STDOUT_FILENO);

    const ssize_t n = pread(fd, text, sizeof text - 1, 0);
    text[n > 0 ? n : 0] = 0;
    int lines = 0, found = 0;
    int64_t last = 0;
    for (char *l = strtok(text, "\n"); l; l = strtok(NULL, "\n"), lines++) {
        long long s, ms;
        int at = 0;
        if (sscanf(l, "[%lld.%03lld] %n", &s, &ms, &at) < 2 || !at) { CHECK(0 && "a line without a stamp"); continue; }
        const int64_t t = s * 1000 + ms;
        CHECK(t >= t0 && t <= t1 && t >= last);
        last = t;
        found += !strcmp(l + at, "radio: one") + !strcmp(l + at, "stats | two") + !strcmp(l + at, "child three") + !strcmp(l + at, "four, never ended");
    }
    CHECK(lines == 4 && found == 4);

    /* the file stays small */
    if (ftruncate(fd, 0) != 0) fails++;
    dup2(fd, STDERR_FILENO);
    CHECK(logstamp_start(-1) == 0);
    for (int i = 0; i < 6000; i++) fprintf(stderr, "a line of some length to fill the log, number %d, and some more padding text\n", i);
    logstamp_stop();
    dup2(se, STDERR_FILENO); dup2(so, STDOUT_FILENO);
    struct stat st;
    CHECK(fstat(fd, &st) == 0 && st.st_size <= TG_LIMIT_LOG_BYTES + (off_t)sizeof O[0].b && st.st_size > 0);

    /* a process that prints with stdio: each line is stamped when it was made, not when its buffer was flushed */
    if (ftruncate(fd, 0) != 0) fails++;
    dup2(fd, STDERR_FILENO);
    CHECK(logstamp_start(-1) == 0);
    run_child("foreign");
    logstamp_stop();
    dup2(se, STDERR_FILENO); dup2(so, STDOUT_FILENO);
    CHECK(read_log(fd, text, sizeof text));
    int seen = 0;
    for (char *l = strtok(text, "\n"); l; l = strtok(NULL, "\n")) {
        long long s, ms, i, made;
        if (sscanf(l, "[%lld.%03lld] foreign %lld made %lld", &s, &ms, &i, &made) != 4) { CHECK(0 && "a foreign line that is not whole"); continue; }
        CHECK(s * 1000 + ms - made < 30 && s * 1000 + ms >= made);
        seen++;
    }
    CHECK(seen == 40);

    /* a line cut by a writer's block must not swallow the whole line another writer prints before the rest comes */
    if (ftruncate(fd, 0) != 0) fails++;
    dup2(fd, STDERR_FILENO);
    CHECK(logstamp_start(-1) == 0);
    int go[2];
    CHECK(pipe(go) == 0);
    const pid_t cutter = fork();
    if (cutter == 0) { dup2(go[0], 3); execl("/proc/self/exe", "x", "cut", (char *)NULL); _exit(127); }
    close(go[0]);
    /* ours comes once the half is closed, and the section fails if it never is; the rest only after that */
    int closed = 0;
    for (int i = 0; i < 2000 && !closed; i++) {
        closed = read_log(fd, text, sizeof text) && strstr(text, "] foreign half \n");
        if (!closed) usleep(1000);
    }
    fprintf(stderr, "our line, whole\n");
    usleep(20000);
    if (write(go[1], "g", 1) != 1) fails++;
    close(go[1]);
    int cst = 0;
    waitpid(cutter, &cst, 0);
    logstamp_stop();
    dup2(se, STDERR_FILENO); dup2(so, STDOUT_FILENO);
    CHECK(closed);
    CHECK(read_log(fd, text, sizeof text));
    CHECK(strstr(text, "] our line, whole\n") != NULL);
    CHECK(strstr(text, "] foreign half \n") != NULL && strstr(text, "] of a line\n") != NULL);

    /* several writers at once: no line is torn and none is lost */
    if (ftruncate(fd, 0) != 0) fails++;
    dup2(fd, STDERR_FILENO);
    CHECK(logstamp_start(-1) == 0);
    pid_t kids[3];
    for (int i = 0; i < 3; i++) if ((kids[i] = fork()) == 0) { execl("/proc/self/exe", "x", "own", (char *)NULL); _exit(127); }
    for (int i = 0; i < 3; i++) waitpid(kids[i], NULL, 0);
    logstamp_stop();
    dup2(se, STDERR_FILENO); dup2(so, STDOUT_FILENO);
    CHECK(read_log(fd, text, sizeof text));
    lines = 0;
    for (char *l = strtok(text, "\n"); l; l = strtok(NULL, "\n"), lines++) {
        long long s, ms, i;
        char tail[100];
        CHECK(sscanf(l, "[%lld.%03lld] own %lld %99s", &s, &ms, &i, tail) == 4 && !strcmp(tail, PAD));
    }
    CHECK(lines == 900);

    /* DJI's lines go to their own file, whole and stamped when made; ours stay in service.log */
    if (ftruncate(fd, 0) != 0) fails++;
    dup2(fd, STDERR_FILENO);
    CHECK(logstamp_start(-1) == 0);
    run_child("dji");
    logstamp_stop();
    dup2(se, STDERR_FILENO); dup2(so, STDOUT_FILENO);
    CHECK(read_log(fd, text, sizeof text));
    lines = 0;
    for (char *l = strtok(text, "\n"); l; l = strtok(NULL, "\n"), lines++) CHECK(strstr(l, "] ours ") != NULL && !strstr(l, "DUSS"));
    CHECK(lines == 20);
    const int dfd = open(dji, O_RDONLY);
    CHECK(dfd >= 0 && read_log(dfd, text, sizeof text));
    lines = 0;
    for (char *l = strtok(text, "\n"); l; l = strtok(NULL, "\n"), lines++) {
        long long s, ms, made;
        CHECK((sscanf(l, "[%lld.%03lld] 2026-12-19 16:29:22.532 22131 22137 DUSS26 :DISPSRVW: made %lld", &s, &ms, &made) == 3 ||
               sscanf(l, "[%lld.%03lld] I DUSS7F : 1,10,real_soc:84 made %lld", &s, &ms, &made) == 3) && s * 1000 + ms - made < 30 && s * 1000 + ms >= made);
    }
    CHECK(lines == 24);

    /* DJI's file has its own, smaller cap and does not push ours out */
    if (ftruncate(fd, 0) != 0) fails++;
    dup2(fd, STDERR_FILENO);
    CHECK(logstamp_start(-1) == 0);
    fprintf(stderr, "kept: first\n");
    for (int i = 0; i < 3000; i++) printf("2026-12-19 16:29:22.532 22131 22137 DUSS26 :DISPSRVW: number %d and some padding to fill\n", i);
    fprintf(stderr, "kept: last\n");
    logstamp_stop();
    dup2(se, STDERR_FILENO); dup2(so, STDOUT_FILENO);
    CHECK(fstat(dfd, &st) == 0 && st.st_size > 0 && st.st_size <= TG_SERVICE_LOG_DJI_BYTES + (off_t)sizeof O[1].b);
    CHECK(read_log(fd, text, sizeof text) && strstr(text, "] kept: first\n") && strstr(text, "] kept: last\n") && !strstr(text, "DUSS"));

    /* a DJI line longer than the line buffer goes to DJI's file to its end */
    char xs[3001];
    memset(xs, 'x', 3000);
    xs[3000] = 0;
    if (ftruncate(fd, 0) != 0) fails++;
    dup2(fd, STDERR_FILENO);
    CHECK(logstamp_start(-1) == 0);
    fprintf(stderr, "ours: before\n");
    printf("2026-12-19 16:29:22.532 22131 22137 DUSS26 :DISPSRVW: %s\n", xs);
    fprintf(stderr, "ours: after\n");
    logstamp_stop();
    dup2(se, STDERR_FILENO); dup2(so, STDOUT_FILENO);
    CHECK(read_log(fd, text, sizeof text));
    lines = 0;
    for (char *l = strtok(text, "\n"); l; l = strtok(NULL, "\n"), lines++) CHECK(strstr(l, "] ours: ") != NULL);
    CHECK(lines == 2);
    CHECK(read_log(dfd, text, sizeof text));
    int x = 0;
    for (const char *c = text; *c; c++) x += *c == 'x';
    CHECK(x == 3000);

    /* An unfinished DJI piece takes nothing from another stream: a child's piece, not the service's next line nor the
     * child's own stderr; the service's piece, not its own stderr. Only a later stamp within IDLE_MS proves overlap. */
    static const struct { const char *mode; void (*between)(void); const char *line; } apart[] = {
        { "piece", svc_line, "service: asked for digital" },
        { "piece", svc_out_line, "service: on stdout" },
        { "piece-err", svc_line, "child: own line" },
        { NULL, svc_piece, "service: own line" },
    };
    for (size_t k = 0; k < sizeof apart / sizeof apart[0]; k++) {
        for (int t = 0; t < 5; t++) {
            with_kid(fd, dfd, apart[k].mode, apart[k].between);
            const int64_t a = stamp_of(dji_text, "DUSS26"), b = stamp_of(svc_text, apart[k].line);
            if (a < 0 || b < 0 || (a < b && b - a < IDLE_MS)) break;
        }
        CHECK(stamp_of(svc_text, apart[k].line) >= 0);
        CHECK(strstr(dji_text, "DUSS26") != NULL && strstr(dji_text, apart[k].line) == NULL);
        const int64_t a = stamp_of(dji_text, "DUSS26"), b = stamp_of(svc_text, apart[k].line);
        CHECK(a >= 0 && a < b && b - a < IDLE_MS);
    }

    /* a piece left idle is closed at its time, also while another stream keeps the collector busy: what the child
     * writes later is a line of its own. Again when the window was missed (the service's line came after the piece
     * closed, or the tail before). */
    int window = 0;
    for (int t = 0; t < 5 && !window; t++) {
        with_kid(fd, dfd, "frag", svc_then_late_tail);
        const int64_t a = stamp_of(dji_text, ":frag"), b = stamp_of(svc_text, "service: asked"), c = stamp_of(svc_text, "] tail");
        if (a < 0 || b < 0 || c < 0) break;
        window = a < b && b < c && b - a < IDLE_MS && c - a > IDLE_MS && c - b < IDLE_MS;
    }
    CHECK(window);
    CHECK(strstr(dji_text, ":frag\n") != NULL && strstr(dji_text, "tail") == NULL);
    CHECK(strstr(svc_text, "] tail\n") != NULL);
    atomic_line(fd, dji);
    after_service_exit(fd, dfd);
    failed_dji_write(fd);
    for (int i = 0; i < IN_N; i++) I[i] = (in_t){ .to = -1 };
    CHECK(wait_ms() == -1);
    close(dfd);
    unlink(path);
    unlink(dji);
    rmdir(dir);
    puts(fails ? "FAILED" : "ok");
    return fails != 0;
}
