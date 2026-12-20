/* capture.c on the host: a child process stands in for DJI's media service, with a file of the same code words mapped
 * in place of its library. The words are only read and written here, never run. */
#define _GNU_SOURCE
#include <signal.h>
#include <stdio.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/wait.h>

#include "../capture.c"

static int fails;
#define CHECK(cond, msg) do { if (!(cond)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, msg); fails++; } } while (0)

#define BEFORE 0x1000                  /* the code segment begins so far into the file: addresses and offsets differ */
#define LIB_SIZE 0x7000
static char g_self[512];

/* `odd`: which word of LOOP is another one than DJI's, -1 none */
static void make_lib(const char *path, int odd)
{
    static uint8_t b[LIB_SIZE];
    memset(b, 0x5a, sizeof b);
    for (int i = 0; i < (int)LOOPS; i++) {
        const uint32_t w = WORD[i] ^ (i == odd ? 0x20 : 0);
        memcpy(b + LOOP[i], &w, sizeof w);
    }
    FILE *f = fopen(path, "we");
    CHECK(f && fwrite(b, 1, sizeof b, f) == sizeof b, "the library is written");
    if (f) fclose(f);
}

static uint32_t word_in_file(const char *path, long at)
{
    uint32_t w = 0;
    FILE *f = fopen(path, "re");
    if (!f || fseek(f, at, SEEK_SET) || fread(&w, sizeof w, 1, f) != 1) w = 0;
    if (f) fclose(f);
    return w;
}

/* The child: maps the library (argv[2]), first a part that only reads it, and answers each byte on stdin with the call's
 * word as it sees it; 2 when the part that only reads has changed */
static int child(const char *lib)
{
    prctl(PR_SET_PDEATHSIG, SIGKILL);
    const uint8_t *m = NULL, *ro = NULL;
    if (*lib) {
        const int fd = open(lib, O_RDONLY | O_CLOEXEC);
        uint8_t *room = mmap(NULL, 2 * LIB_SIZE, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        if (room == MAP_FAILED) return 1;
        ro = mmap(room, LIB_SIZE, PROT_READ, MAP_PRIVATE | MAP_FIXED, fd, 0);
        m = mmap(room + LIB_SIZE, LIB_SIZE - BEFORE, PROT_READ | PROT_EXEC, MAP_PRIVATE | MAP_FIXED, fd, BEFORE);
        if (ro == MAP_FAILED || m == MAP_FAILED) return 1;
        m -= BEFORE;
    }
    char c;
    do {
        uint32_t w = m ? *(const volatile uint32_t *)(m + WAIT_AT) : 0;
        if (ro && *(const volatile uint32_t *)(ro + WAIT_AT) == WAIT_NOT) w = 2;
        if (write(1, &w, sizeof w) != (ssize_t)sizeof w) return 1;
    } while (read(0, &c, 1) == 1);
    return 0;
}

static struct { pid_t pid; int to, from; } S;
static uint32_t answer(void) { uint32_t w = 1; return read(S.from, &w, sizeof w) == (ssize_t)sizeof w ? w : 1; }
static uint32_t seen(void) { return write(S.to, "?", 1) == 1 ? answer() : 1; }

static uint32_t start(const char *name, const char *lib)
{
    int in[2], out[2];
    if (pipe2(in, O_CLOEXEC) || pipe2(out, O_CLOEXEC)) return 1;
    S.pid = fork();
    if (!S.pid) {
        dup2(in[0], 0); dup2(out[1], 1);
        execl(g_self, name, "child", lib, (char *)NULL);
        _exit(127);
    }
    close(in[0]); close(out[1]);
    S.to = in[1]; S.from = out[0];
    return answer();
}
static void stop(void) { close(S.to); close(S.from); waitpid(S.pid, NULL, 0); }

int main(int argc, char **argv)
{
    if (argc == 3 && !strcmp(argv[1], "child")) return child(argv[2]);
    if (argc != 2) return 2;
    const ssize_t n = readlink("/proc/self/exe", g_self, sizeof g_self - 1);
    if (n <= 0) return 2;
    char lib[300], other[300], name[64];
    snprintf(lib, sizeof lib, "%s/libOmxLcdcWBSource.so", argv[1]);
    snprintf(other, sizeof other, "%s/libOther.so", argv[1]);
    snprintf(name, sizeof name, "/test/%d/dji_media_server", (int)getpid());
    g_lib = lib; g_server = name;
    make_lib(lib, -1);
    make_lib(other, -1);

    /* what the words do: type 0 goes on behind the second wait, type 1 to it, and it is a call */
    {
        const uint32_t past = WORD[4], one = WORD[6];
        CHECK((int)LOOP[4] + (int)(past >> 5 & 0x7ffff) * 4 == WAIT_AT + 4, "type 0 goes on behind it");
        CHECK((int)LOOP[6] + (int)(one >> 5 & 0x7ffff) * 4 == WAIT_AT - 4, "type 1 goes to it");
        CHECK(WAIT_DJI >> 26 == 0x25 && WAIT_NOT == 0xd503201fu, "a BL and a NOP");
        const int32_t to = WAIT_AT + ((int32_t)(WAIT_DJI << 6) >> 6) * 4;
        CHECK(to == (TG_PANEL_FIXED ? 0x6810 : 0x3230), "the wait's entry in the library's PLT");
    }

    CHECK(capture_full(1) == CAPTURE_LATER && capture_full(0) == CAPTURE_LATER, "no media service: later");

    CHECK(start(name, lib) == WAIT_DJI, "the service runs DJI's code");
    CHECK(capture_full(0) == CAPTURE_OK && seen() == WAIT_DJI, "nothing left over: nothing to do");
    CHECK(capture_full(1) == CAPTURE_CHANGED && seen() == WAIT_NOT, "every refresh");
    CHECK(capture_full(1) == CAPTURE_OK && seen() == WAIT_NOT, "twice: the same");
    CHECK(word_in_file(lib, WAIT_AT) == WAIT_DJI, "the file keeps DJI's code");
    CHECK(capture_full(0) == CAPTURE_CHANGED && seen() == WAIT_DJI, "DJI's back");

    CHECK(capture_full(1) == CAPTURE_CHANGED, "again");
    stop();
    CHECK(capture_full(0) == CAPTURE_LATER, "the service is gone");
    CHECK(start(name, lib) == WAIT_DJI, "started again: DJI's code by itself");
    CHECK(capture_full(0) == CAPTURE_OK && capture_full(1) == CAPTURE_CHANGED && seen() == WAIT_NOT, "the new process is found");
    stop();

    start(name, "");
    CHECK(capture_full(1) == CAPTURE_LATER, "the library not loaded yet: later");
    stop();
    start(name, other);
    CHECK(capture_full(1) == CAPTURE_LATER && seen() == WAIT_DJI, "another library with the same words: left alone");
    stop();

    for (int i = 0; i < (int)LOOPS; i++) {
        make_lib(lib, i);
        const uint32_t w = start(name, lib);
        CHECK(capture_full(1) == CAPTURE_UNKNOWN && capture_full(0) == CAPTURE_UNKNOWN && seen() == w, "a word we do not know: left alone");
        stop();
    }

    if (!fails) printf("capture: all passed\n");
    return fails != 0;
}
