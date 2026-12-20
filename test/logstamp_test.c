// Every line that reaches service.log carries the monotonic clock, whoever printed it.
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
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
    CHECK(logstamp_start() == 0);
    fprintf(stderr, "radio: one\n");
    printf("stats | two\n");
    if (system("echo child three >&2") != 0) fails++;
    usleep(20000);
    fprintf(stderr, "four, never ended");
    logstamp_stop();
    const int64_t t1 = now_ms();
    dup2(so, STDOUT_FILENO);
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
    CHECK(logstamp_start() == 0);
    for (int i = 0; i < 6000; i++) fprintf(stderr, "a line of some length to fill the log, number %d, and some more padding text\n", i);
    logstamp_stop();
    dup2(se, STDERR_FILENO); dup2(so, STDOUT_FILENO);
    struct stat st;
    CHECK(fstat(fd, &st) == 0 && st.st_size <= TG_LIMIT_LOG_BYTES + (off_t)sizeof O[0].b && st.st_size > 0);

    /* a process that prints with stdio: each line is stamped when it was made, not when its buffer was flushed */
    if (ftruncate(fd, 0) != 0) fails++;
    dup2(fd, STDERR_FILENO);
    CHECK(logstamp_start() == 0);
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
    CHECK(logstamp_start() == 0);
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
    CHECK(logstamp_start() == 0);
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
    CHECK(logstamp_start() == 0);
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
    CHECK(logstamp_start() == 0);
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
    CHECK(logstamp_start() == 0);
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

    /* a child's DJI piece left unfinished does not take the service's next line into DJI's file */
    if (ftruncate(fd, 0) != 0) fails++;
    dup2(fd, STDERR_FILENO);
    CHECK(logstamp_start() == 0);      /* empties DJI's file */
    int go2[2], ready[2];
    CHECK(pipe(go2) == 0 && pipe(ready) == 0);
    const pid_t piece = fork();
    if (piece == 0) {
        logstamp_child();
        dup2(go2[0], 3);
        dup2(ready[1], 4);
        execl("/proc/self/exe", "x", "piece", (char *)NULL);
        _exit(127);
    }
    close(go2[0]);
    close(ready[1]);
    char r;
    CHECK(read(ready[0], &r, 1) == 1);
    usleep(5000);
    fprintf(stderr, "service: asked for digital\n");
    usleep(20000);
    if (write(go2[1], "g", 1) != 1) fails++;
    close(go2[1]);
    close(ready[0]);
    waitpid(piece, NULL, 0);
    logstamp_stop();
    dup2(se, STDERR_FILENO); dup2(so, STDOUT_FILENO);
    CHECK(read_log(fd, text, sizeof text) && strstr(text, "] service: asked for digital\n") != NULL);
    CHECK(read_log(dfd, text, sizeof text) && strstr(text, "DUSS26") != NULL && strstr(text, "service:") == NULL);
    close(dfd);
    unlink(path);
    unlink(dji);
    rmdir(dir);
    puts(fails ? "FAILED" : "ok");
    return fails != 0;
}
