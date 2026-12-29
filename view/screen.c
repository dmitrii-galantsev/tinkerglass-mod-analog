// SPDX-License-Identifier: AGPL-3.0-or-later
/* DJI's HAL as PC Display uses it (mods/pcdisplay/bridge/dispout.c and hwdec.c, which say where
 * each offset comes from), reduced to one NV12 plane fed from the CPU. */
#include "../gen/tg_analog_contract.h"
#include "screen.h"
#include <dlfcn.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <math.h>
#include <unistd.h>
#include "tg_contract.h"
#include "quickkey.h"

#define PANEL_W 1920
#define PANEL_H 1080
#define VIDEO0  4
#define PLANE_MS    200
#define PLANE_TRIES 125                 /* 25 s */
#define BUFS    5

#ifdef __aarch64__
#define LINE_OUT(p)  __asm__ volatile("dc cvac, %0" :: "r"(p))
#define LINES_DONE() __asm__ volatile("dsb sy")
#else                                   /* the host's tests */
#define LINE_OUT(p)  (void)(p)
#define LINES_DONE() (void)0
#endif

#define FRM_SIZE 0x330
#define U32(p, o) (*(uint32_t *)((uint8_t *)(p) + (o)))
#define PTR(p, o) (*(void **)((uint8_t *)(p) + (o)))
enum { FRM_MEM = 0x20, FRM_FMT = 0x28, FRM_W = 0x38, FRM_H = 0x3c, FRM_STRIDE = 0x40, FRM_LUMA_H = 0x4c,
       FRM_LUMA_SIZE = 0x50, FRM_UV_STRIDE = 0x5c, FRM_UV_OFF = 0x60, FRM_UV_H = 0x68, FRM_UV_SIZE = 0x6c,
       FRM_PLANES = 0xb0, FMT_NV12 = 2 };

typedef struct { const char *name; void *attach, *detach, *rsv; } hal_dev_t;
typedef struct __attribute__((packed)) {
    uint8_t enable, global_alpha, pre_blend, pad0;
    uint32_t alpha;
    uint8_t alg, order, pad1[2];
    uint32_t pos;
    int32_t x, y;
} blend_t;
typedef int (*pop_cb_t)(void *inst, int8_t plane, void *fb, void *user);

static struct {
    int (*initialize)(hal_dev_t *);
    int (*device_open)(const char *, void *, void **);
    int (*device_start)(void *, void *);
    int (*device_close)(void *);
    int (*mem_alloc)(void *, void **, uint32_t, uint32_t, uint32_t, uint32_t);
    int (*mem_map)(void *, void **);
    int (*mem_sync)(void *, uint32_t);
    int (*display_open)(void *, void **, uint8_t);
    int (*display_close)(void *, void **);
    int (*aquire_plane)(void *, uint8_t, int8_t *);
    int (*release_plane)(void *, int8_t);
    int (*on_frame_cycle)(void *, int8_t, pop_cb_t, void *);
    int (*push_frame)(void *, int8_t, void *);
    int (*blending_set)(void *, int8_t, void *);
    int (*wait_sync)(void *);
    int (*output)(void *, uint8_t);
    int (*timing_get)(void *, void *);
    int (*timing_set)(void *, void *);
    int (*mode_get)(void *, void *);
    int (*mode_set)(void *, void *);
} H;

enum { FREE, OURS, QUEUED };
typedef struct { screen_buf_t b; void *fb; int state; uint32_t seq; } buf_t;

static struct {
    void *ion, *dev, *disp;
    int8_t plane;
    buf_t buf[BUFS], *last;             /* last: pushed, so on the panel or next */
    int width, h, v;                    /* h, v: the panel's timing, 0: not known */
    uint32_t mode;                      /* the panel's when we came, MODE_PANEL if it was ours */
    pthread_mutex_t mu;
    screen_stats_t st;
    int lease;
} S = { .mu = PTHREAD_MUTEX_INITIALIZER, .lease = -1 };

static int load(void) {
    void *h = dlopen("libduml_hal.so", RTLD_NOW | RTLD_GLOBAL);
    if (!h) { fprintf(stderr, "screen: %s\n", dlerror()); return -1; }
#define L(f, n) if (!(*(void **)&H.f = dlsym(h, n))) { fprintf(stderr, "screen: no %s\n", n); return -1; }
    L(initialize, "duss_hal_initialize")
    L(device_open, "duss_hal_device_open")
    L(device_start, "duss_hal_device_start")
    L(device_close, "duss_hal_device_close")
    L(mem_alloc, "duss_hal_mem_alloc")
    L(mem_map, "duss_hal_mem_map")
    L(mem_sync, "duss_hal_mem_sync")
    L(display_open, "duss_hal_display_open")
    L(display_close, "duss_hal_display_close")
    L(aquire_plane, "duss_hal_display_aquire_plane")
    L(release_plane, "duss_hal_display_release_plane")
    L(on_frame_cycle, "duss_hal_display_register_frame_cycle_callback")
    L(push_frame, "duss_hal_display_push_frame")
    L(blending_set, "duss_hal_display_plane_blending_set")
    L(wait_sync, "duss_hal_display_wait_sync_signal")
    L(output, "duss_hal_display_output_ctrl")
    L(timing_get, "duss_hal_display_timing_detail_get")
    L(timing_set, "duss_hal_display_timing_detail_set")
    L(mode_get, "duss_hal_display_timing_get")
    L(mode_set, "duss_hal_display_timing_set")
#undef L
    static hal_dev_t devs[3];
    devs[0] = (hal_dev_t){ "/dev/ion0", dlsym(h, "duss_hal_attach_ion_mem"), dlsym(h, "duss_hal_detach_ion_mem"), NULL };
    devs[1] = (hal_dev_t){ "/dev/dji_display", dlsym(h, "duss_hal_attach_disp"), dlsym(h, "duss_hal_detach_disp"), NULL };
    if (!devs[0].attach || !devs[1].attach) { fprintf(stderr, "screen: HAL devices missing\n"); return -1; }
    int r = H.initialize(devs);
    if (r) fprintf(stderr, "screen: HAL: %d\n", r);
    return r ? -1 : 0;
}

/* ---- the UI above us (core.display's lease, docs/mods.md) ---- */
static char g_lease_path[256], g_ack_path[256];

static int lease_take(void) {
    const char *root = getenv("TG_RUN_ROOT");
    if (!root || !*root) root = TG_PATH_RUN;
    snprintf(g_lease_path, sizeof g_lease_path, "%s/%s", root, TG_FILE_GUI_HIDE);
    snprintf(g_ack_path, sizeof g_ack_path, "%s/%s", root, TG_FILE_GUI_HIDDEN);
    for (int tries = 0; tries < 10; tries++) {
        int fd = open(g_lease_path, O_RDWR | O_CREAT | O_CLOEXEC, 0666);
        if (fd < 0) return -1;
        if (flock(fd, LOCK_EX | LOCK_NB) < 0) { close(fd); return -1; }     /* another app shows its picture */
        struct stat a, b;       /* core.display removes unheld files: is ours still the named one? */
        if (fstat(fd, &a) || stat(g_lease_path, &b) || a.st_ino != b.st_ino || a.st_dev != b.st_dev) { close(fd); continue; }
        char line[64];
        memset(line, ' ', sizeof line);
        /* the joystick pushed up and Back are ours while the UI shows nothing that takes the buttons (quickkey.c) */
        int n = snprintf(line, sizeof line, "%d alpha=255 keys=%d", (int)getpid(), TG_KEY_UP_CODE);
        if (quickkey_open()) n += snprintf(line + n, sizeof line - (size_t)n, ",%d", TG_KEY_BACK_CODE);
        line[n] = ' '; line[sizeof line - 1] = '\n';
        if (ftruncate(fd, 0) < 0 || pwrite(fd, line, sizeof line, 0) < 0) { quickkey_stop(); close(fd); return -1; }
        for (int i = 0; i < 50; i++) {
            if (access(g_ack_path, F_OK) == 0) { S.lease = fd; quickkey_start(); return 0; }
            usleep(20000);
        }
        quickkey_stop();
        unlink(g_lease_path); close(fd);
        return -1;
    }
    return -1;
}

static void lease_give(void) {
    if (S.lease < 0) return;
    quickkey_stop();
    unlink(g_lease_path);
    close(S.lease);
    S.lease = -1;
}

/* ---- the plane ---- */
/* Frames come back in order, but the ones the display skipped do not come back at all: when
 * one returns, everything queued before it is free too. */
static int on_pop(void *inst, int8_t plane, void *fb, void *user) {
    (void)inst; (void)plane; (void)user;
    pthread_mutex_lock(&S.mu);
    for (int i = 0; i < BUFS; i++) {
        if (S.buf[i].fb != fb || S.buf[i].state != QUEUED) continue;
        const uint32_t seq = S.buf[i].seq;
        S.buf[i].state = FREE; S.st.shown++;
        for (int k = 0; k < BUFS; k++)
            if (S.buf[k].state == QUEUED && (int32_t)(S.buf[k].seq - seq) < 0) { S.buf[k].state = FREE; S.st.dropped++; }
        break;
    }
    pthread_mutex_unlock(&S.mu);
    return 0;
}

static int make_buffers(int w, int h) {
    uint32_t zero = 0;
    int r = H.device_open("/dev/ion0", &zero, &S.ion);
    if (!r) r = H.device_start(S.ion, &zero);
    if (r) { fprintf(stderr, "screen: ion: %d\n", r); return -1; }
    const uint32_t stride = (uint32_t)(w + 255) & ~255u, size = (stride * (uint32_t)h * 3 / 2 + 4095) & ~4095u;
    for (int i = 0; i < BUFS; i++) {
        uint8_t *f = calloc(1, FRM_SIZE);
        void *va = NULL;
        if (!f || H.mem_alloc(S.ion, &PTR(f, FRM_MEM), size, 0x80, 0, 0) || H.mem_map(PTR(f, FRM_MEM), &va) || !va) {
            fprintf(stderr, "screen: no memory for buffer %d\n", i); return -1;
        }
        U32(f, FRM_FMT) = FMT_NV12;
        U32(f, FRM_W) = (uint32_t)w; U32(f, FRM_H) = (uint32_t)h;
        U32(f, FRM_STRIDE) = stride; U32(f, FRM_LUMA_H) = (uint32_t)h;
        U32(f, FRM_LUMA_SIZE) = stride * (uint32_t)h;
        U32(f, FRM_UV_STRIDE) = stride; U32(f, FRM_UV_OFF) = stride * (uint32_t)h;
        U32(f, FRM_UV_H) = (uint32_t)h / 2; U32(f, FRM_UV_SIZE) = stride * (uint32_t)h / 2;
        U32(f, FRM_PLANES) = 2;
        S.buf[i] = (buf_t){ { va, (uint8_t *)va + stride * (uint32_t)h, (int)stride }, f, FREE, 0 };
    }
    return 0;
}

/* kHz; pixels: shown, sync from, to, all; skew; rows: the same; flags */
enum { T_WORDS = 13, T_H = 4, T_VSYNC = 7, T_VSYNC_END = 8, T_V = 9 };
static const uint32_t NTSC[T_WORDS] = TG_PANEL_WORDS;

/* Blank rows are added before the sync: from there to the first row shown it stays TG_PANEL_BLANK */
static int timing_set(int h, int v) {
    uint32_t w[64] = { 0 };
    memcpy(w, NTSC, sizeof NTSC);
    w[T_H] = (uint32_t)h; w[T_V] = (uint32_t)v;
    w[T_VSYNC] = (uint32_t)v - TG_PANEL_BLANK; w[T_VSYNC_END] = (uint32_t)v - TG_PANEL_BLANK + NTSC[T_VSYNC_END] - NTSC[T_VSYNC];
    if (H.timing_set(S.disp, w)) return -1;
    S.h = h; S.v = v;
    return 0;
}

/* A timing of one's own makes the panel's mode MODE_OWN, also with the numbers of another mode. DJI's player notes the mode, sets
 * its own and goes back to the one noted: to MODE_OWN without any numbers, 0 Hz. The panel stands still, the media
 * service aborts again and again, and in the end the kernel with it (seen after a video from the Album). So we never
 * leave it like that. */
#define MODE_OWN   1000u
#define MODE_PANEL 0u                   /* the panel's default: it reads as 2026 then, 100 Hz */
static int mode_set(uint32_t mode) { uint32_t w[64] = { mode }; return H.mode_set(S.disp, w); }

/* Where only DJI's modes can be had (the clock does the rest, trim.c): the one for NTSC, whatever a picture that was killed or
 * DJI's liveview left. S.h stays 0 where the panel does not take it or stays dark. */
static void fixed_open(void) {
    uint32_t w[64] = { 0 };
    S.mode = TG_PANEL_OWN_MODE;
    if (H.timing_get(S.disp, w)) return;
    if (memcmp(w, NTSC, sizeof NTSC)) {
        H.output(S.disp, 0);
        const int r = mode_set(S.mode), on = screen_start();
        fprintf(stderr, "screen: the panel was at %u kHz, %u, %u: mode %u again, %d %d\n", w[0], w[T_H], w[T_V], S.mode, r, on);
        usleep(50000);
        if (on && screen_start()) return;
        memset(w, 0, sizeof w);
        if (H.timing_get(S.disp, w)) return;
    }
    if (!memcmp(w, NTSC, sizeof NTSC)) { S.h = (int)w[T_H]; S.v = (int)w[T_V]; }
    else fprintf(stderr, "screen: unknown timing: %u kHz, %u, %u of %u\n", w[0], w[T_H], w[T_VSYNC], w[T_V]);
}

static void timing_open(void) {
    uint32_t w[64] = { 0 };
    S.h = S.v = 0;
    if (TG_PANEL_FIXED) { fixed_open(); return; }
    S.mode = H.mode_get(S.disp, w) || w[0] == MODE_OWN ? MODE_PANEL : w[0];
    memset(w, 0, sizeof w);
    if (H.timing_get(S.disp, w)) return;
    if (!w[T_H]) {
        fprintf(stderr, "screen: the panel stands still: started again, %d\n", mode_set(MODE_PANEL));
        usleep(200000);
        if (H.timing_get(S.disp, w)) return;
    }
    if (w[0] != NTSC[0] || w[1] != NTSC[1] || w[6] != NTSC[6]) {
        fprintf(stderr, "screen: unknown timing: %u kHz, %u of %u, %u of %u\n", w[0], w[1], w[T_H], w[6], w[T_V]);
        return;
    }
    /* near 59.94 Hz: DJI's, or ours from a run that was killed; 50 Hz with our blanking: ours. Else the panel's own */
    const double hz = NTSC[0] * 1e3 / ((double)w[T_H] * w[T_V]);
    if ((fabs(hz - 59.94) < 0.6 || fabs(hz - 50) < 0.5) && w[T_VSYNC] + TG_PANEL_BLANK == w[T_V]) { S.h = (int)w[T_H]; S.v = (int)w[T_V]; return; }
    timing_set((int)NTSC[T_H], (int)NTSC[T_V]);
}

int screen_timing(int *h, int *v) { *h = S.h; *v = S.v; return S.h ? 0 : -1; }

int screen_stop(int h, int v, int pal) {
    H.wait_sync(S.disp);
    if (H.output(S.disp, 0)) return -1;
    if (!TG_PANEL_FIXED) return timing_set(h, v) ? -1 : 0;
    if (S.v == v) return 0;
    if (mode_set(pal ? TG_PANEL_PAL_MODE : S.mode)) return -1;
    S.h = h; S.v = v;
    return 0;
}

int screen_start(void) {
    int r = -1;
    for (int i = 0; i < 5 && (r = H.output(S.disp, 1)) != 0; i++) usleep(2000);
    if (r) fprintf(stderr, "screen: the panel does not start again: %d\n", r);
    return r ? -1 : 0;
}

int screen_back(void) {
    uint32_t zero = 0;
    if (load() < 0 || H.device_open("/dev/dji_display", &zero, &S.dev) || H.display_open(S.dev, &S.disp, 0)) return -1;
    timing_open();
    H.display_close(S.dev, &S.disp);
    H.device_close(S.dev);
    return S.h ? 0 : -1;
}

int screen_open(int w, int h, int (*wait)(void)) {
    S.width = w;
    if (load() < 0 || make_buffers(w, h) < 0) return -1;
    if (lease_take() < 0) { fprintf(stderr, "screen: no tinkerglass session, or another app has the screen\n"); return -1; }
    uint32_t zero = 0;
    int r = H.device_open("/dev/dji_display", &zero, &S.dev);
    if (!r) r = H.display_open(S.dev, &S.disp, 0);
    /* DJI's liveview keeps the plane for some seconds after the link with an aircraft is gone */
    int tries = 0;
    do {
        S.plane = VIDEO0;
        if (!r) r = H.aquire_plane(S.disp, 6, &S.plane);
        if (!r || !S.disp || ++tries > PLANE_TRIES || !wait()) break;
        r = 0;
        usleep(PLANE_MS * 1000);
    } while (1);
    if (tries) fprintf(stderr, "screen: waited %.1f s for the video plane\n", tries * PLANE_MS / 1e3);
    if (r || S.plane != VIDEO0) { fprintf(stderr, "screen: video plane: %d (in use?)\n", r); S.plane = -1; return -1; }
    blend_t b = { .enable = 1, .global_alpha = 1, .alpha = 255, .x = ((PANEL_W - w) / 2) & ~1, .y = ((PANEL_H - h) / 2) & ~1 };
    if ((r = H.blending_set(S.disp, S.plane, &b)) || (r = H.on_frame_cycle(S.disp, S.plane, on_pop, NULL))) {
        fprintf(stderr, "screen: plane setup: %d\n", r); return -1;
    }
    timing_open();
    return 0;
}

screen_buf_t *screen_get(void) {
    screen_buf_t *b = NULL;
    pthread_mutex_lock(&S.mu);
    for (int i = 0; i < BUFS && !b; i++)
        if (S.buf[i].state == FREE) { S.buf[i].state = OURS; b = &S.buf[i].b; }
    pthread_mutex_unlock(&S.mu);
    return b;
}

void screen_put_back(screen_buf_t *b) {
    pthread_mutex_lock(&S.mu);
    ((buf_t *)b)->state = FREE;
    pthread_mutex_unlock(&S.mu);
}

int screen_push(screen_buf_t *sb) {
    buf_t *b = (buf_t *)sb;
    H.mem_sync(PTR(b->fb, FRM_MEM), 1);
    pthread_mutex_lock(&S.mu);
    b->state = QUEUED; b->seq = S.st.pushed++; S.last = b;
    pthread_mutex_unlock(&S.mu);
    int r = H.push_frame(S.disp, S.plane, b->fb);
    if (r) {
        if (S.st.errors++ < 5) fprintf(stderr, "screen: push: %d\n", r);
        screen_put_back(sb);
    }
    return r ? -1 : 0;
}

screen_buf_t *screen_front(void) {
    pthread_mutex_lock(&S.mu);
    buf_t *b = S.last;
    pthread_mutex_unlock(&S.mu);
    return b ? &b->b : NULL;
}

void screen_rows(screen_buf_t *b, int row0, int row1) {
    for (int r = row0; r < row1; r++) {
        for (int k = 0; k < (r & 1 ? 1 : 2); k++) {
            const uint8_t *p = k ? b->uv + (size_t)b->stride * (r / 2) : b->y + (size_t)b->stride * r;
            for (int x = 0; x < S.width; x += 64) LINE_OUT(p + x);
        }
    }
    LINES_DONE();
}

int screen_vsync(void) { return H.wait_sync(S.disp) ? -1 : 0; }

void screen_stats(screen_stats_t *s) {
    pthread_mutex_lock(&S.mu);
    *s = S.st;
    pthread_mutex_unlock(&S.mu);
}

void screen_close(void) {
    if (S.disp) {
        if (S.h && (!TG_PANEL_FIXED || S.v != (int)NTSC[T_V]) && mode_set(S.mode)) fprintf(stderr, "screen: the panel keeps our timing\n");
        if (S.plane >= 0) H.release_plane(S.disp, S.plane);
        H.display_close(S.dev, &S.disp);
    }
    if (S.dev) H.device_close(S.dev);
    S.disp = S.dev = NULL;
    lease_give();
}
