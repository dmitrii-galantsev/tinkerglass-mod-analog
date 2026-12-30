// SPDX-License-Identifier: AGPL-3.0-or-later
/* iqcap on the host: frame sizes, the request line, and whole captures fed by a fake radio reader */
#define IQCAP_TEST
#include "../view/iqcap.h"
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

static char dir[200];
static unsigned calls;
static void get_counts(iqcap_counts_t *c) { const unsigned k = __atomic_add_fetch(&calls, 1, __ATOMIC_RELAXED); *c = (iqcap_counts_t){ 50 * k, 49 * k, 0, 0 }; }   /* 98 % synced between two */

static const char *text(const char *name) {
    static char b[16384];
    char p[300];
    snprintf(p, sizeof p, "%s/%s", dir, name);
    FILE *f = fopen(p, "r");
    b[f ? fread(b, 1, sizeof b - 1, f) : 0] = 0;
    if (f) fclose(f);
    return b;
}
static long long value(const char *t, const char *key) {
    char k[64];
    snprintf(k, sizeof k, "\n%s=", key);
    const char *at = strstr(t, k);
    return at ? atoll(at + strlen(k)) : -999;
}
static long fsize(const char *name) {
    char p[300]; struct stat s;
    snprintf(p, sizeof p, "%s/%s", dir, name);
    return stat(p, &s) == 0 ? (long)s.st_size : -1;
}
static void request(const char *line, int age_s) {
    char t[300], p[300];
    snprintf(t, sizeof t, "%s/.req.tmp", dir);
    snprintf(p, sizeof p, "%s/iqcap.req", dir);
    FILE *f = fopen(t, "w");
    fputs(line, f);
    fclose(f);
    if (age_s) {
        struct timespec ts[2];
        clock_gettime(CLOCK_REALTIME, &ts[0]);
        ts[0].tv_sec -= age_s; ts[1] = ts[0];
        utimensat(AT_FDCWD, t, ts, 0);
    }
    rename(t, p);
}
static const char *wait_end(const char *id) {
    char name[64];
    snprintf(name, sizeof name, "%s.status", id);
    for (int i = 0; i < 400; i++) {
        const char *s = text(name);
        if (strstr(s, "state=done") || strstr(s, "state=failed")) return s;
        usleep(25000);
    }
    return "timeout";
}

/* The fake reader: frames of one format at the radio's pace (sped up), with lost/pause markers on request */
static struct { int fmt, quit, lossy, change_at; uint16_t n; unsigned sent; } R;
static void *reader(void *arg) {
    (void)arg;
    static uint8_t pay[32768];
    uint16_t seq = 0;
    uint32_t pos = 0;
    while (!__atomic_load_n(&R.quit, __ATOMIC_RELAXED)) {
        struct iqp_frame_hdr h = { .magic = IQP_MAGIC, .seq = seq++, .fmt = (uint8_t)R.fmt, .shift = 0, .n = R.n, .peak = 100, .lost = 7 };
        const int at = __atomic_load_n(&R.change_at, __ATOMIC_RELAXED);
        if (at && R.sent == (unsigned)at) h.fmt = IQP_FMT_PHASE8;
        if (R.lossy && R.sent % 50 == 25) { h.n = 0; h.lost = 1234; h.fmt |= IQP_FMT_PAUSE; }   /* a marker without samples */
        else if (!R.lossy) h.lost = 0;
        if (R.lossy && R.sent % 50 == 30) seq++;            /* a frame the reader never saw */
        uint32_t pl = iqp_payload_bytes(h.fmt, h.n);
        if (pl == UINT32_MAX) pl = h.n;
        for (uint32_t i = 0; i < pl; i++) pay[i] = (uint8_t)(i * 7 + h.seq);
        pos += h.lost;
        iqcap_frame(&h, pay, 1000u * R.sent, pos, 1, 20, 0, 3);
        pos += h.n;
        __atomic_add_fetch(&R.sent, 1, __ATOMIC_RELAXED);
        usleep(50);
    }
    return NULL;
}
static pthread_t start_reader(int fmt, uint16_t n, int lossy, int change_at) {
    pthread_t t;
    R = (typeof(R)){ fmt, 0, lossy, change_at, n, 0 };
    pthread_create(&t, NULL, reader, NULL);
    return t;
}
static void stop_reader(pthread_t t) { __atomic_store_n(&R.quit, 1, __ATOMIC_RELAXED); pthread_join(t, NULL); }

/* Walks an .iqp as analog_view -r does: header, payload by format; returns frames or -1 */
static int walk(const char *name, long long *samples, long long *lost, int *first_lost) {
    char p[300];
    snprintf(p, sizeof p, "%s/%s", dir, name);
    FILE *f = fopen(p, "rb");
    if (!f) return -1;
    struct iqp_frame_hdr h;
    static uint8_t b[32768];
    int frames = 0;
    *samples = *lost = 0;
    while (fread(&h, sizeof h, 1, f) == 1) {
        const uint32_t pl = iqp_payload_bytes(h.fmt, h.n);
        if (h.magic != IQP_MAGIC || pl == UINT32_MAX || fread(b, 1, pl, f) != pl) { fclose(f); return -1; }
        for (uint32_t i = 0; i < pl; i++) if (b[i] != (uint8_t)(i * 7 + h.seq)) { fclose(f); return -1; }
        if (!frames) *first_lost = (int)h.lost;
        *samples += h.n; *lost += h.lost; frames++;
    }
    const int tail = !feof(f);
    fclose(f);
    return tail ? -1 : frames;
}

int main(void) {
    /* sizes: IQ8_MRC4 is n*2 + its 16-byte prelude; a frame without samples has no payload at all */
    CHECK(iqp_payload_bytes(IQP_FMT_IQ8_MRC4, 8176) == 8176u * 2 + 16);
    CHECK(iqp_payload_bytes(IQP_FMT_IQ8_MRC4 | IQP_FMT_PAUSE, 0) == 0);
    CHECK(iqp_payload_bytes(IQP_FMT_PH8X2 | 0x10, 8182) == 8182u * 2 + 4);
    CHECK(iqp_payload_bytes(IQP_FMT_IQ8X4, 3966) == 3966u * 8);
    CHECK(iqp_payload_bytes(IQP_FMT_PHASE8, 8000) == 8000);
    CHECK(iqp_payload_bytes(IQP_FMT_IQ44, 8000) == 8000);
    CHECK(iqp_payload_bytes(6, 10) == UINT32_MAX);
    CHECK(iqp_payload_bytes(IQP_FMT_IQ8_MRC4, 8176) + sizeof(struct iqp_frame_hdr) <= 16384);   /* RADIO_FRAME_2 */

    /* the request line, exactly */
    char id[17]; unsigned ms; int sd;
    CHECK(iqcap_parse_request("id=0123456789abcdef ms=500 dest=ram\n", id, &ms, &sd) == 0 && ms == 500 && !sd && !strcmp(id, "0123456789abcdef"));
    CHECK(iqcap_parse_request("id=0123456789abcdef ms=2000 dest=sd\n", id, &ms, &sd) == 0 && sd);
    CHECK(iqcap_parse_request("id=0123456789abcdef ms=500 dest=ram", id, &ms, &sd) < 0);        /* no newline */
    CHECK(iqcap_parse_request("id=0123456789ABCDEF ms=500 dest=ram\n", id, &ms, &sd) < 0);
    CHECK(iqcap_parse_request("id=0123456789abcde ms=500 dest=ram\n", id, &ms, &sd) < 0);
    CHECK(iqcap_parse_request("id=0123456789abcdef0 ms=500 dest=ram\n", id, &ms, &sd) < 0);
    CHECK(iqcap_parse_request("id=0123456789abcdef ms=0500 dest=ram\n", id, &ms, &sd) < 0);
    CHECK(iqcap_parse_request("id=0123456789abcdef  ms=500 dest=ram\n", id, &ms, &sd) < 0);
    CHECK(iqcap_parse_request("id=0123456789abcdef ms=500 dest=usb\n", id, &ms, &sd) < 0);
    CHECK(iqcap_parse_request("id=0123456789abcdef ms=500 dest=ram\nid=1\n", id, &ms, &sd) < 0);

    snprintf(dir, sizeof dir, "%s/iq", getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp");
    char sd_dir[260];
    snprintf(sd_dir, sizeof sd_dir, "%s/no-card/TINKERGLASS/IQ", dir);
    const iqcap_conf_t conf = { .dir = dir, .sd_mount = "/nonexistent-card", .sd_dir = sd_dir, .config = NULL, .mhz = 5695, .bw_mhz = 20,
                                .channel = "R2", .flags = 0x200500, .min_ms = 100, .max_ms = 3000, .stale_ms = 5000,
                                .max_bytes = 96u << 20, .mem_margin = 1u << 20, .sd_margin = 1u << 28, .counts = get_counts };
    CHECK(iqcap_start(&conf) == 0);

    /* no stream yet: refused */
    request("id=00000000000000a0 ms=200 dest=ram\n", 0);
    CHECK(strstr(wait_end("00000000000000a0"), "reason=no_stream") != NULL);

    /* a clean IQ8_MRC4 stream: replayable frames, the metadata agrees, the index has a record per frame */
    pthread_t t = start_reader(IQP_FMT_IQ8_MRC4, 8176, 0, 0);
    usleep(50000);
    __atomic_store_n(&calls, 0, __ATOMIC_RELAXED);
    request("id=00000000000000a1 ms=300 dest=ram\n", 0);
    const char *s = wait_end("00000000000000a1");
    CHECK(strstr(s, "state=done") != NULL);
    const char *m = text("00000000000000a1.meta");
    long long samples, lost; int first_lost = -1;
    const int frames = walk("00000000000000a1.iqp", &samples, &lost, &first_lost);
    CHECK(frames > 0 && frames == value(m, "frames"));
    CHECK(samples == value(m, "samples") && samples >= 300LL * 15360);
    CHECK(fsize("00000000000000a1.iqp") == value(m, "bytes"));
    CHECK(fsize("00000000000000a1.idx") == 24L * frames);
    CHECK(lost == 0 && value(m, "lost") == 0 && first_lost == 0);
    CHECK(strstr(m, "\nresult=clean\n") && strstr(m, "\nformat=IQ8_MRC4\n") && strstr(m, "combined on the radio"));
    CHECK(value(m, "synced_pct") == 98);
    stop_reader(t);

    /* the same id again: no second capture, nothing overwritten */
    const long before = fsize("00000000000000a1.iqp");
    request("id=00000000000000a1 ms=300 dest=ram\n", 0);
    usleep(1500000);
    CHECK(fsize("00000000000000a1.iqp") == before && strstr(text("00000000000000a1.status"), "state=done"));
    CHECK(fsize("iqcap.req") < 0);                          /* taken anyway */

    /* losses: markers without samples (pause, lost), a frame missing from the sequence: lossy, all counted */
    t = start_reader(IQP_FMT_IQ8_MRC4, 8176, 1, 0);
    usleep(50000);
    request("id=00000000000000a2 ms=400 dest=ram\n", 0);
    s = wait_end("00000000000000a2");
    CHECK(strstr(s, "state=done") != NULL);
    m = text("00000000000000a2.meta");
    CHECK(walk("00000000000000a2.iqp", &samples, &lost, &first_lost) == value(m, "frames"));
    CHECK(lost == value(m, "lost") && lost > 0 && first_lost == 0 && value(m, "lead_lost") >= 0);
    CHECK(value(m, "pauses") > 0 && value(m, "sequence_gaps") > 0 && strstr(m, "\nresult=lossy\n"));
    CHECK(fsize("00000000000000a2.iqp") == value(m, "bytes"));
    stop_reader(t);

    /* the format changes: the capture ends there, lossy */
    t = start_reader(IQP_FMT_IQ8_MRC4, 8176, 0, 0);
    usleep(50000);
    request("id=00000000000000a3 ms=3000 dest=ram\n", 0);
    for (int i = 0; i < 1500 && !strstr(text("00000000000000a3.status"), "state=capturing"); i++) usleep(2000);
    __atomic_store_n(&R.change_at, (int)__atomic_load_n(&R.sent, __ATOMIC_RELAXED) + 40, __ATOMIC_RELAXED);
    CHECK(strstr(wait_end("00000000000000a3"), "state=done") != NULL);
    m = text("00000000000000a3.meta");
    CHECK(value(m, "format_changed") == 1 && strstr(m, "\nresult=lossy\n"));
    CHECK(walk("00000000000000a3.iqp", &samples, &lost, &first_lost) == value(m, "frames"));

    /* refused: stale, too long, too big, an SD card that is not there (and nothing written instead) */
    request("id=00000000000000a4 ms=300 dest=ram\n", 10);
    CHECK(strstr(wait_end("00000000000000a4"), "reason=stale") != NULL);
    request("id=00000000000000a5 ms=3001 dest=ram\n", 0);
    CHECK(strstr(wait_end("00000000000000a5"), "reason=duration") != NULL);
    request("id=00000000000000a6 ms=300 dest=sd\n", 0);
    CHECK(strstr(wait_end("00000000000000a6"), "reason=no_card") != NULL);
    CHECK(fsize("00000000000000a6.iqp") < 0 && access(sd_dir, F_OK) != 0);
    stop_reader(t);
    t = start_reader(IQP_FMT_IQ8X4, 3966, 0, 0);            /* 123 MB/s: 3 s is over max_bytes */
    usleep(50000);
    request("id=00000000000000a7 ms=3000 dest=ram\n", 0);
    CHECK(strstr(wait_end("00000000000000a7"), "reason=oversize") != NULL);
    request("id=00000000000000a8 ms=100 dest=ram\n", 0);    /* four separate antennas: allowed, and said so */
    CHECK(strstr(wait_end("00000000000000a8"), "state=done") != NULL);
    m = text("00000000000000a8.meta");
    CHECK(strstr(m, "\nformat=IQ8X4\n") && strstr(m, "each of the four antennas"));
    CHECK(walk("00000000000000a8.iqp", &samples, &lost, &first_lost) == value(m, "frames"));
    stop_reader(t);
    t = start_reader(6, 100, 0, 0);                         /* a format nobody knows */
    usleep(50000);
    request("id=00000000000000a9 ms=100 dest=ram\n", 0);
    CHECK(strstr(wait_end("00000000000000a9"), "reason=unsupported_format") != NULL);
    stop_reader(t);

    /* the viewer stops while a capture waits for frames: it ends as failed, the thread goes */
    t = start_reader(IQP_FMT_IQ8_MRC4, 8176, 0, 0);
    usleep(20000);
    stop_reader(t);
    request("id=00000000000000aa ms=300 dest=ram\n", 0);
    usleep(1300000);
    iqcap_stop();
    CHECK(strstr(text("00000000000000aa.status"), "state=failed") != NULL);
    printf(fails ? "%d failed\n" : "ok\n", fails);
    return fails != 0;
}
