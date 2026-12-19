// Every line that reaches service.log carries the monotonic clock, whoever printed it.
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "../view/logstamp.c"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); } } while (0)

static int64_t now_ms(void) { return mono_ms(); }

int main(void) {
    char path[] = "/tmp/tg-logstamp-XXXXXX", text[1 << 20];
    const int fd = mkstemp(path), so = dup(STDOUT_FILENO), se = dup(STDERR_FILENO);
    if (fd < 0 || so < 0 || se < 0) return 2;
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
    dup2(se, STDERR_FILENO);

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
    dup2(se, STDERR_FILENO);
    struct stat st;
    CHECK(fstat(fd, &st) == 0 && st.st_size <= TG_LIMIT_LOG_BYTES + 200 && st.st_size > 0);
    unlink(path);
    puts(fails ? "FAILED" : "ok");
    return fails != 0;
}
