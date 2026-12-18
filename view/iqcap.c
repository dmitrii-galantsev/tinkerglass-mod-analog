// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "iqcap.h"
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/statfs.h>
#include <sys/sysmacros.h>
#include <sched.h>
#include <time.h>
#include <unistd.h>

#define RATE 15360000u
#define HDR ((uint32_t)sizeof(struct iqp_frame_hdr))

enum { IDLE, ARMED, RUN, FULL };
enum { END_DONE = 1, END_SHORT = 2, END_FORMAT = 4 };

/* Shared with the radio's reader. Only the capture thread moves IDLE -> ARMED and FULL -> IDLE; only the reader
 * ARMED -> RUN -> FULL, except that the capture thread may end a RUN (RUN -> FULL) after waiting out `busy`. */
static struct {
    int state, busy, end;
    uint8_t *buf; uint64_t cap, used;
    iqcap_idx_t *idx; uint32_t idx_cap, frames;
    uint64_t want, samples, lost, lead_lost;
    uint32_t lost_frames, pauses, seq_gaps, run_changes, gain_changes;
    uint16_t seq; uint32_t run, epoch;
    uint8_t fmt;
    uint64_t t0, t1;
    int gain0, gain1;
    uint8_t last_fmt; uint16_t last_n; int seen;    /* of every frame, for sizing a request */
} S;

static iqcap_conf_t K;
static pthread_t g_th;
static int g_quit, g_started;

static uint64_t mono_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

void iqcap_frame(const struct iqp_frame_hdr *h, const uint8_t *payload, uint64_t t_us, uint32_t pos, uint32_t run,
                 int gain, int led, uint32_t epoch) {
    if (h->n) {
        __atomic_store_n(&S.last_fmt, h->fmt, __ATOMIC_RELAXED);
        __atomic_store_n(&S.last_n, h->n, __ATOMIC_RELAXED);
        __atomic_store_n(&S.seen, 1, __ATOMIC_RELEASE);
    }
    if (__atomic_load_n(&S.state, __ATOMIC_ACQUIRE) == IDLE) return;     /* the whole cost while idle */
    __atomic_store_n(&S.busy, 1, __ATOMIC_SEQ_CST);
    int st = __atomic_load_n(&S.state, __ATOMIC_SEQ_CST);
    if (st == ARMED) {
        if (!h->n) goto out;                                /* start on a frame with samples */
        S.fmt = h->fmt & IQP_FMT_MASK; S.seq = h->seq; S.run = run; S.epoch = epoch;
        S.t0 = t_us; S.gain0 = gain; S.lead_lost = h->lost;
        __atomic_store_n(&S.state, st = RUN, __ATOMIC_RELEASE);
    }
    if (st != RUN) goto out;
    const uint32_t pl = iqp_payload_bytes(h->fmt, h->n);
    if (h->n && (h->fmt & IQP_FMT_MASK) != S.fmt) { S.end |= END_FORMAT; goto full; }
    if (pl == UINT32_MAX || S.used + HDR + pl > S.cap || S.frames >= S.idx_cap) { S.end |= END_SHORT; goto full; }
    struct iqp_frame_hdr out = *h;
    if (!S.frames) out.lost = 0;                            /* before the capture: in lead_lost */
    else {
        if (h->seq != (uint16_t)(S.seq + 1)) S.seq_gaps++;
        if (h->lost) { S.lost += h->lost; S.lost_frames++; }
        if (run != S.run) S.run_changes++;
        if (epoch != S.epoch) S.gain_changes++;
    }
    if (h->fmt & IQP_FMT_PAUSE) S.pauses++;
    S.seq = h->seq; S.run = run; S.epoch = epoch;
    memcpy(S.buf + S.used, &out, HDR);
    if (pl) memcpy(S.buf + S.used + HDR, payload, pl);
    S.used += HDR + pl;
    S.idx[S.frames++] = (iqcap_idx_t){ t_us, pos, run, (int16_t)gain, (uint8_t)(led ? 1 : 0), h->fmt, epoch };
    S.samples += h->n;
    S.t1 = t_us; S.gain1 = gain;
    if (S.samples < S.want) goto out;
    S.end |= END_DONE;
full:
    __atomic_store_n(&S.state, FULL, __ATOMIC_RELEASE);
out:
    __atomic_store_n(&S.busy, 0, __ATOMIC_SEQ_CST);
}

/* ---- the capture thread ---- */

int iqcap_parse_request(const char *text, char id[17], unsigned *ms, int *sd) {
    char dest[4], again[80];
    unsigned v;
    if (strlen(text) > 60 || sscanf(text, "id=%16[0-9a-f] ms=%u dest=%3[a-z]", id, &v, dest) != 3 || strlen(id) != 16) return -1;
    if (strcmp(dest, "ram") && strcmp(dest, "sd")) return -1;
    snprintf(again, sizeof again, "id=%s ms=%u dest=%s\n", id, v, dest);
    if (strcmp(again, text)) return -1;                     /* exactly the contract's line, nothing more */
    *ms = v; *sd = !strcmp(dest, "sd");
    return 0;
}

static void path(char *out, size_t n, const char *dir, const char *pre, const char *id, const char *ext) {
    snprintf(out, n, "%s/%s%s%s", dir, pre, id, ext);
}

/* key=value lines, through a new file renamed into place */
static void status(const char *id, const char *state, const char *reason) {
    char p[256], t[260], text[200];
    path(p, sizeof p, K.dir, "", id, ".status");
    snprintf(t, sizeof t, "%s.tmp", p);
    const int n = snprintf(text, sizeof text, "state=%s\n%s%s%s", state, reason ? "reason=" : "", reason ? reason : "", reason ? "\n" : "");
    const int fd = open(t, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
    if (fd < 0) return;
    const int ok = write(fd, text, (size_t)n) == n;
    close(fd);
    if (ok) rename(t, p); else unlink(t);
}

static uint64_t mem_available(void) {
    FILE *f = fopen("/proc/meminfo", "r");
    char line[128];
    unsigned long long kb = 0;
    while (f && fgets(line, sizeof line, f)) if (sscanf(line, "MemAvailable: %llu kB", &kb) == 1) break;
    if (f) fclose(f);
    return kb * 1024u;
}

static const char *format_name(uint8_t f) {
    switch (f & IQP_FMT_MASK) {
    case IQP_FMT_PHASE8: return "PHASE8";
    case IQP_FMT_IQ44: return "IQ44";
    case IQP_FMT_PH8X2: return "PH8X2";
    case IQP_FMT_IQ8X4: return "IQ8X4";
    case IQP_FMT_IQ8_MRC4: return "IQ8_MRC4";
    default: return "unknown";
    }
}
static const char *content_name(uint8_t f) {
    switch (f & IQP_FMT_MASK) {
    case IQP_FMT_PHASE8: return "phase of one antenna, not I/Q";
    case IQP_FMT_IQ44: return "4-bit I/Q of one antenna";
    case IQP_FMT_PH8X2: return "phase of one or two antennas, not I/Q";
    case IQP_FMT_IQ8X4: return "8-bit I/Q of each of the four antennas";
    case IQP_FMT_IQ8_MRC4: return "8-bit I/Q of the four antennas combined on the radio (MRC), after a 16-byte prelude of their powers";
    default: return "unknown";
    }
}

static int write_all(int fd, const void *p, size_t n) {
    for (const uint8_t *b = p; n;) {
        const ssize_t w = write(fd, b, n);
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0) return -1;
        b += w; n -= (size_t)w;
    }
    return 0;
}

static int write_file(const char *p, const void *data, size_t n) {
    const int fd = open(p, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
    if (fd < 0) return -1;
    const int ok = write_all(fd, data, n) == 0 && fsync(fd) == 0;
    return close(fd) == 0 && ok ? 0 : -1;
}

/* An SD card's block device, by the kernel's word for its card (the internal eMMC says MMC) */
static int is_sd(dev_t d) {
    static const char *const at[] = { "/sys/dev/block/%u:%u/device/type", "/sys/dev/block/%u:%u/../device/type" };
    for (int i = 0; i < 2; i++) {
        char p[96], t[8] = "";
        snprintf(p, sizeof p, at[i], major(d), minor(d));
        FILE *f = fopen(p, "r");
        if (!f) continue;
        const int ok = fgets(t, sizeof t, f) && !strcmp(t, "SD\n");
        fclose(f);
        return ok;
    }
    return 0;
}

/* The card, only as itself: mounted where the goggles mount it, FAT or exFAT, from an SD card; never internal flash */
static int sd_free(uint64_t *bytes) {
    FILE *f = fopen("/proc/mounts", "r");
    char src[256], dir[256], type[64];
    int ok = 0;
    while (f && fscanf(f, "%255s %255s %63s %*[^\n]", src, dir, type) == 3)
        if (!strcmp(dir, K.sd_mount)) {
            struct stat s;
            const int fat = !strcmp(type, "vfat") || !strcmp(type, "exfat") || !strcmp(type, "sdfat") || !strcmp(type, "texfat");
            ok = fat && stat(src, &s) == 0 && S_ISBLK(s.st_mode) && is_sd(s.st_rdev);
        }
    if (f) fclose(f);
    struct statfs fs;
    if (!ok || statfs(K.sd_mount, &fs) != 0) return -1;
    *bytes = (uint64_t)fs.f_bavail * (uint64_t)fs.f_bsize;
    return 0;
}

static int mkdirs(const char *dir) {
    char p[256];
    snprintf(p, sizeof p, "%s", dir);
    for (char *s = p + 1; *s; s++) if (*s == '/') { *s = 0; if (mkdir(p, 0770) != 0 && errno != EEXIST) return -1; *s = '/'; }
    return mkdir(p, 0770) == 0 || errno == EEXIST ? 0 : -1;
}

/* Copies a finished RAM file to the card; `limit_us` ends a writer that is too slow */
static int copy_to(const char *from, const char *to, uint64_t limit_us, const char **why) {
    char part[300];
    snprintf(part, sizeof part, "%s.part", to);
    const int in = open(from, O_RDONLY | O_CLOEXEC);
    const int fd = in < 0 ? -1 : open(part, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0644);
    if (in < 0 || fd < 0) { if (in >= 0) close(in); *why = "sd_open"; return -1; }
    static uint8_t b[1 << 20];
    const uint64_t t0 = mono_us();
    int ok = 1;
    for (ssize_t n; ok && (n = read(in, b, sizeof b)) > 0;) {
        if (write_all(fd, b, (size_t)n) < 0) { ok = 0; *why = "sd_write"; }
        else if (mono_us() - t0 > limit_us) { ok = 0; *why = "sd_slow"; }
        else if (__atomic_load_n(&g_quit, __ATOMIC_RELAXED)) { ok = 0; *why = "view_stopped"; }
    }
    if (ok && fsync(fd) != 0) { ok = 0; *why = "sd_write"; }
    close(in);
    if (close(fd) != 0 && ok) { ok = 0; *why = "sd_write"; }
    if (ok && link(part, to) == 0) { unlink(part); return 0; }    /* no overwrite; the .part stays on failure */
    if (ok) *why = "sd_exists";
    return -1;
}

static void meta(char *out, size_t n, const char *id, unsigned ms, int sd, const iqcap_counts_t *a, const iqcap_counts_t *b,
                 const char *result, const char *reason) {
    const uint32_t f = b->fields - a->fields, y = b->synced - a->synced;
    size_t k = (size_t)snprintf(out, n,
        "version=1\nid=%s\nresult=%s\n%s%s%sformat=%s\ncontent=%s\nrate=%u\nmhz=%d\nbw_mhz=%d\nchannel=%s\nstream_flags=0x%x\n"
        "requested_ms=%u\nrecorded_ms=%.3f\nframes=%u\nsamples=%llu\nbytes=%llu\nlost=%llu\nlost_frames=%u\nlead_lost=%llu\n"
        "pauses=%u\nsequence_gaps=%u\nrun_changes=%u\ngain_changes=%u\ngain_first=%d\ngain_last=%d\noverruns=%u\nrestarts=%u\n"
        "buffer_full=%d\nformat_changed=%d\nfields=%u\nsynced_pct=%.1f\nt_first_us=%llu\nt_last_us=%llu\ndest=%s\n",
        id, result, reason ? "reason=" : "", reason ? reason : "", reason ? "\n" : "", format_name(S.fmt), content_name(S.fmt),
        RATE, K.mhz, K.bw_mhz, K.channel ? K.channel : "", K.flags, ms, S.samples * 1000.0 / RATE, S.frames,
        (unsigned long long)S.samples, (unsigned long long)S.used, (unsigned long long)S.lost, S.lost_frames,
        (unsigned long long)S.lead_lost, S.pauses, S.seq_gaps, S.run_changes, S.gain_changes, S.gain0, S.gain1,
        b->overruns - a->overruns, b->restarts - a->restarts, !!(S.end & END_SHORT), !!(S.end & END_FORMAT), f,
        f ? y * 100.0 / f : 0.0, (unsigned long long)S.t0, (unsigned long long)S.t1, sd ? "sd" : "ram");
    FILE *c = K.config ? fopen(K.config, "r") : NULL;      /* the picture's settings as they are now */
    char line[160];
    while (c && k + 200 < n && fgets(line, sizeof line, c))
        if (strchr(line, '=') && line[strlen(line) - 1] == '\n') k += (size_t)snprintf(out + k, n - k, "setting.%s", line);
    if (c) fclose(c);
}

static void capture(const char *id, unsigned ms, int sd) {
    char p_iqp[256], p_idx[256], p_meta[256];
    path(p_iqp, sizeof p_iqp, K.dir, "", id, ".iqp");
    path(p_idx, sizeof p_idx, K.dir, "", id, ".idx");
    path(p_meta, sizeof p_meta, K.dir, "", id, ".meta");
    if (ms < K.min_ms || ms > K.max_ms) { status(id, "failed", "duration"); return; }
    if (!__atomic_load_n(&S.seen, __ATOMIC_ACQUIRE)) { status(id, "failed", "no_stream"); return; }
    const uint8_t fmt = __atomic_load_n(&S.last_fmt, __ATOMIC_RELAXED);
    const uint16_t n = __atomic_load_n(&S.last_n, __ATOMIC_RELAXED);
    const uint32_t pl = iqp_payload_bytes(fmt, n);
    if (pl == UINT32_MAX || !n) { status(id, "failed", "unsupported_format"); return; }
    const uint64_t want = (uint64_t)ms * RATE / 1000u;
    const uint32_t frames = (uint32_t)((want + n - 1) / n) + 4;
    const uint64_t bytes = (uint64_t)frames * (HDR + pl);
    if (bytes > K.max_bytes) { status(id, "failed", "oversize"); return; }
    if (bytes + K.mem_margin > mem_available()) { status(id, "failed", "memory"); return; }
    struct statfs fs;
    if (statfs(K.dir, &fs) != 0 || (uint64_t)fs.f_bavail * fs.f_bsize < bytes + (uint64_t)frames * sizeof(iqcap_idx_t) + (1u << 20)) {
        status(id, "failed", "ram_dir_full"); return;
    }
    uint64_t sd_room = 0;
    if (sd && (sd_free(&sd_room) != 0 || sd_room < bytes + K.sd_margin)) { status(id, "failed", sd_room ? "sd_full" : "no_card"); return; }

    const int fd = open(p_iqp, O_RDWR | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
    if (fd < 0) { status(id, "failed", errno == EEXIST ? "exists" : "ram_file"); return; }
    void *buf = MAP_FAILED;
    if (ftruncate(fd, (off_t)bytes) == 0) buf = mmap(NULL, bytes, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_POPULATE, fd, 0);
    iqcap_idx_t *idx = calloc(frames, sizeof *idx);
    if (buf == MAP_FAILED || !idx) {
        if (buf != MAP_FAILED) munmap(buf, bytes);
        free(idx); close(fd); unlink(p_iqp);
        status(id, "failed", "memory"); return;
    }
    memset(idx, 0, (size_t)frames * sizeof *idx);           /* in RAM before the reader writes */
    S.buf = buf; S.cap = bytes; S.used = 0; S.idx = idx; S.idx_cap = frames; S.frames = 0;
    S.want = want; S.samples = S.lost = S.lead_lost = 0;
    S.lost_frames = S.pauses = S.seq_gaps = S.run_changes = S.gain_changes = 0;
    S.end = 0; S.t0 = S.t1 = 0;
    iqcap_counts_t a = { 0 }, b = { 0 };
    status(id, "armed", NULL);
    __atomic_store_n(&S.state, ARMED, __ATOMIC_RELEASE);
    const uint64_t armed = mono_us(), limit = (uint64_t)ms * 1000u + 5000000u;
    int st, told = 0;
    const char *reason = NULL;
    while ((st = __atomic_load_n(&S.state, __ATOMIC_ACQUIRE)) != FULL) {
        if (st == RUN && !told) { if (K.counts) K.counts(&a); status(id, "capturing", NULL); told = 1; }
        if (__atomic_load_n(&g_quit, __ATOMIC_RELAXED) || mono_us() - armed > limit) {
            reason = __atomic_load_n(&g_quit, __ATOMIC_RELAXED) ? "view_stopped" : st == ARMED ? "no_frames" : "stream_stalled";
            int expect = st;
            if (__atomic_compare_exchange_n(&S.state, &expect, FULL, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) {
                while (__atomic_load_n(&S.busy, __ATOMIC_SEQ_CST)) sched_yield();   /* a frame being copied: microseconds */
            }
            break;
        }
        usleep(20000);
    }
    if (!told && K.counts) K.counts(&a);
    if (K.counts) K.counts(&b);
    const uint64_t used = S.used;
    munmap(buf, bytes);
    const int trunc_ok = ftruncate(fd, (off_t)used) == 0 && fsync(fd) == 0;
    close(fd);
    const int idx_ok = write_file(p_idx, idx, (size_t)S.frames * sizeof *idx) == 0;
    free(idx);
    S.buf = NULL; S.idx = NULL;
    if (!reason && (!trunc_ok || !idx_ok)) reason = "ram_write";
    if (!reason && !S.frames) reason = "no_frames";
    const int clean = !reason && !(S.end & (END_SHORT | END_FORMAT)) && !S.lost && !S.pauses && !S.seq_gaps && !S.run_changes &&
                      b.overruns == a.overruns && b.restarts == a.restarts;
    static char text[8192];
    meta(text, sizeof text, id, ms, sd, &a, &b, reason ? "failed" : clean ? "clean" : "lossy", reason);
    const int meta_ok = write_file(p_meta, text, strlen(text)) == 0;
    __atomic_store_n(&S.state, IDLE, __ATOMIC_RELEASE);
    if (reason || !meta_ok) { status(id, "failed", reason ? reason : "ram_write"); return; }
    if (!sd) { status(id, "done", NULL); return; }

    status(id, "writing", NULL);
    char s_iqp[300], s_idx[300], s_meta[300];
    path(s_iqp, sizeof s_iqp, K.sd_dir, "iq-", id, ".iqp");
    path(s_idx, sizeof s_idx, K.sd_dir, "iq-", id, ".idx");
    path(s_meta, sizeof s_meta, K.sd_dir, "iq-", id, ".meta");
    const char *why = NULL;
    const uint64_t slow = 30000000u + used / 2u;            /* 2 MB/s at least, after 30 s */
    if (sd_free(&sd_room) != 0) why = "no_card";
    else if (sd_room < used + K.sd_margin) why = "sd_full";
    else if (mkdirs(K.sd_dir) != 0) why = "sd_dir";
    else if (copy_to(p_iqp, s_iqp, slow, &why) == 0 && copy_to(p_idx, s_idx, slow, &why) == 0 && copy_to(p_meta, s_meta, slow, &why) == 0) {
        unlink(p_iqp); unlink(p_idx); unlink(p_meta);       /* ours, in RAM: the card has them now */
        status(id, "done", NULL);
        return;
    }
    status(id, "failed", why);                              /* the RAM files stay for the host */
}

static void *worker(void *arg) {
    (void)arg;
    setpriority(PRIO_PROCESS, 0, 10);
    char req[256], text[96];
    snprintf(req, sizeof req, "%s/iqcap.req", K.dir);
    while (!__atomic_load_n(&g_quit, __ATOMIC_RELAXED)) {
        for (int i = 0; i < 10 && !__atomic_load_n(&g_quit, __ATOMIC_RELAXED); i++) usleep(100000);
        struct stat st;
        if (lstat(req, &st) != 0) continue;                 /* idle: one call a second */
        const int fd = S_ISREG(st.st_mode) ? open(req, O_RDONLY | O_CLOEXEC | O_NOFOLLOW) : -1;
        const ssize_t n = fd < 0 ? -1 : read(fd, text, sizeof text - 1);
        if (fd >= 0) close(fd);
        unlink(req);                                        /* taken, good or not: never acted on twice */
        text[n > 0 ? n : 0] = 0;
        char id[17];
        unsigned ms;
        int sd;
        if (iqcap_parse_request(text, id, &ms, &sd) != 0) continue;    /* no id to answer to */
        char s[256];
        path(s, sizeof s, K.dir, "", id, ".status");
        if (access(s, F_OK) == 0) continue;                 /* that id has an answer already: not overwritten */
        struct timespec now;
        clock_gettime(CLOCK_REALTIME, &now);
        const long long age_ms = ((long long)now.tv_sec - st.st_mtime) * 1000 + (now.tv_nsec - st.st_mtim.tv_nsec) / 1000000;
        if (age_ms > (long long)K.stale_ms || age_ms < -(long long)K.stale_ms) { status(id, "failed", "stale"); continue; }
        capture(id, ms, sd);
    }
    return NULL;
}

int iqcap_start(const iqcap_conf_t *c) {
    K = *c;
    if (mkdirs(K.dir) != 0) return -1;
    chmod(K.dir, 0700);
    if (pthread_create(&g_th, NULL, worker, NULL) != 0) return -1;
    g_started = 1;
    return 0;
}

void iqcap_stop(void) {
    if (!g_started) return;
    __atomic_store_n(&g_quit, 1, __ATOMIC_RELAXED);
    pthread_join(g_th, NULL);
    g_started = 0;
}
