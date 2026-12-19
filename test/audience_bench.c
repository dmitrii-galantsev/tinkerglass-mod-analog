// SPDX-License-Identifier: AGPL-3.0-or-later
/* The audience child against a paced pretended radio: frames arrive at the radio's 15.36 Msps, each tune costs the
 * 41.6 ms measured on the test goggles (aud-hw), and radio_stop takes a fixed part of the visit so that a 60 ms noise visit lasts
 * the 177.4 ms measured there (aud-hw). Scenarios: all noise, two live channels among eight, all eight live (NTSC
 * fixtures). Prints visits/s, ms/visit, live refresh, process CPU % and CPU per visit.
 * Usage: audience_bench [noise8] [live2_6] [live8] [window_ms] */
#define _GNU_SOURCE
#define AUD_MIN_HOP_MS 100
#include "../view/audience.c"
#include <assert.h>
#include <math.h>

#define FS 15360000.0
static const double PL = FS / 15734.2657;
static const double US = FS / 1e6;
/* Test goggles numbers (aud-hw): visit 177.4 ms on noise with hop (tune + start) 41.6 ms and 60 ms of samples. The rest is
 * stream start and teardown (fixed, 23.8 ms) plus what radio_stop waits out: the request in flight (half a request on
 * average) and the one sent ahead (a whole one), 1.5 * chunk frames. A 64-frame chunk gives the measured 75 ms. */
static const double HOP_MS = 41.6, STOP_FIXED_MS = 23.8;
static const double FRAME_MS = 8176.0 / 15360.0;          /* 0.5323 ms */

static double now_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000.0 + t.tv_nsec / 1e6;
}
static double cpu_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &t);
    return t.tv_sec * 1000.0 + t.tv_nsec / 1e6;
}

/* ---- fixtures: uniform random phase bytes (noise) and the flat NTSC picture of audience_test.c ---- */
static uint64_t g_rs = 88172645463325252ull;
static double urand(void) { g_rs ^= g_rs << 13; g_rs ^= g_rs >> 7; g_rs ^= g_rs << 17; return (double)(g_rs >> 11) / 9007199254740992.0; }

static double g_fphase;
static double video(double n, double b) {
    const double t = n / PL;
    const long hl = (long)floor(2 * t);
    const long j = ((hl % 1050) + 1050) % 1050, fj = j % 525;
    const double x = (2 * t - (double)hl) * PL / 2 / US;
    const int eq = fj < 6 || (fj >= 12 && fj < 18), broad = fj >= 6 && fj < 12, start = j % 2 == 0, normal = fj >= 18;
    if ((eq && x < 2.3) || (broad && x < 27.1) || (normal && start && x < 4.7)) return -0.65 - 0.45;
    const double lx = start ? x : x + PL / 2 / US;
    if (normal && fj >= 42 && lx > 10.9 && lx < 62.0) return -0.65 + 1.1 * b;
    return -0.65;
}

#define LIVE_N 2400000u                                    /* 156 ms of samples, more than a visit's dwell */
static uint8_t *g_live;
static uint8_t g_noise[8192];
static uint8_t g_live_mhz[AUD_TILES_MAX];

static void fixture_init(void) {
    g_live = malloc(LIVE_N);
    assert(g_live);
    for (uint32_t i = 0; i < LIVE_N; i++) {
        g_fphase += video((double)i, 0.75) + 0.08 * (urand() + urand() + urand() - 1.5);
        g_live[i] = (uint8_t)((long)lrint(g_fphase * 256 / (2 * M_PI)) & 255);
    }
    for (int i = 0; i < (int)sizeof g_noise; i++) g_noise[i] = (uint8_t)(urand() * 256);
}

/* ---- the pretended radio, paced like the test goggles ---- */
static _Atomic int g_mhz, g_streaming, g_starts;
static unsigned g_chunk = 64;                              /* frames per stream request */
static double g_frame_start;
static uint32_t g_fed, g_frame;
static long g_visits[8][1000];                             /* per tile (Raceband R1..R8): start times */

int radio_open(void) { return 0; }
void radio_close(void) { g_streaming = 0; }
void radio_close_tuned(void) { g_streaming = 0; }
void radio_gain(int db) { (void)db; }
void radio_gain_again(int db) { (void)db; }
int radio_tune(int mhz) {
    const double end = now_ms() + HOP_MS;
    while (now_ms() < end) usleep(1000);
    g_mhz = mhz;
    return 0;
}
int radio_start_chunks(int antennas, uint32_t flags, unsigned frames) {
    (void)antennas; (void)flags;
    g_chunk = frames;
    g_streaming = 1;
    g_fed = 0; g_frame = 0;
    g_frame_start = now_ms();
    const int slot = g_mhz == 5658 ? 0 : g_mhz == 5695 ? 1 : g_mhz == 5732 ? 2 : g_mhz == 5769 ? 3 :
                     g_mhz == 5806 ? 4 : g_mhz == 5843 ? 5 : g_mhz == 5880 ? 6 : g_mhz == 5917 ? 7 : -1;
    if (slot >= 0 && g_visits[slot][0] + 1 < 1000) {
        g_visits[slot][++g_visits[slot][0]] = (long)now_ms();
    }
    g_starts++;
    return 0;
}
int radio_start(int antennas, uint32_t flags) { return radio_start_chunks(antennas, flags, 64); }
void radio_stop(void) {
    const double end = now_ms() + STOP_FIXED_MS + 1.5 * (double)g_chunk * FRAME_MS;
    while (now_ms() < end) usleep(1000);
    g_streaming = 0;
}
void radio_done(void) {}
radio_frame_t *radio_next(int ms) {
    static radio_frame_t f;
    if (!g_streaming) { usleep((useconds_t)ms * 1000); return NULL; }
    const double due = g_frame_start + (double)g_frame * FRAME_MS;
    const double w = due - now_ms();
    if (w > 0.2) usleep((useconds_t)(w * 1000));
    const int n = 8176;
    const int slot = g_mhz == 5658 ? 0 : g_mhz == 5695 ? 1 : g_mhz == 5732 ? 2 : g_mhz == 5769 ? 3 :
                     g_mhz == 5806 ? 4 : g_mhz == 5843 ? 5 : g_mhz == 5880 ? 6 : g_mhz == 5917 ? 7 : -1;
    const int live = slot >= 0 && g_live_mhz[slot];
    memset(&f.u.h, 0, sizeof f.u.h);
    f.gain = RADIO_GAIN_NONE;
    f.gain_epoch = 0;
    f.u.h.n = (uint16_t)n;
    f.u.h.peak = (uint16_t)(live ? 450 : 80);
    uint8_t *ph = f.u.bytes + sizeof f.u.h;
    if (live) {
        for (int i = 0; i < n; i++) ph[i] = g_live[(g_fed + (uint32_t)i) % LIVE_N];
    } else {
        memcpy(ph, g_noise, (size_t)n);
    }
    g_fed += (uint32_t)n;
    g_frame++;
    return &f;
}
void radio_stats(radio_stats_t *s) { memset(s, 0, sizeof *s); }
uint64_t now_us(void) { return cast_now_us(); }

/* ---- one scenario ---- */
static char g_dir[120], g_run[200];
static volatile int g_stop;
static _Atomic int g_done;
static int g_rc = -1;
static void *child(void *a) { (void)a; g_rc = audience_run(g_dir, g_run, &g_stop); g_done = 1; return NULL; }

static void scenario(const char *name, const int live[8], int window_ms) {
    snprintf(g_dir, sizeof g_dir, "/tmp/tg-audbench-XXXXXX");
    assert(mkdtemp(g_dir));
    snprintf(g_run, sizeof g_run, "%s/run", g_dir);
    assert(mkdir(g_run, 0755) == 0);
    char p[300];
    snprintf(p, sizeof p, "%s/analog.conf", g_dir);
    FILE *f = fopen(p, "w");
    assert(f);
    fputs("mode=1\nband=R\nchannel=4\naudience_channels=Raceband\n", f);
    fclose(f);
    memset(g_live_mhz, 0, sizeof g_live_mhz);
    for (int i = 0; i < 8; i++) g_live_mhz[i] = (uint8_t)live[i];
    memset(g_visits, 0, sizeof g_visits);
    g_stop = 0; g_done = 0; g_rc = -1; g_starts = 0;
    const double c0 = cpu_ms(), w0 = now_ms();
    pthread_t th;
    assert(pthread_create(&th, NULL, child, NULL) == 0);
    usleep((useconds_t)window_ms * 1000);
    const double w1 = now_ms();
    g_stop = 1;
    for (int i = 0; i < 3000 && !g_done; i++) usleep(1000);
    pthread_join(th, NULL);
    const double c1 = cpu_ms(), w = w1 - w0, cpu = c1 - c0;
    const int visits = g_starts;
    printf("%-8s %5.2fs: %4d visits, %5.2f tiles/s, %6.1f ms/visit, CPU %5.1f%% (%.1f ms/visit)",
           name, w / 1000.0, visits, visits / (w / 1000.0), visits ? w / visits : 0.0, 100.0 * cpu / w, visits ? cpu / visits : 0.0);
    long livev = 0, emptyv = 0;
    for (int i = 0; i < 8; i++) { if (g_live_mhz[i]) livev += g_visits[i][0]; else emptyv += g_visits[i][0]; }
    if (livev || emptyv) printf(", live visits %ld (%.2f/s), empty %ld", livev, livev / (w / 1000.0), emptyv);
    printf("\n");
    if (g_rc != 0) printf("  (child rc %d)\n", g_rc);
    char cmd[400];
    snprintf(cmd, sizeof cmd, "rm -rf %s", g_dir);
    if (system(cmd) != 0) {}
}

int main(int argc, char **argv) {
    fixture_init();
    int window = 2600;
    static const int none[8], live2[8] = { 1, 0, 0, 0, 1, 0, 0, 0 }, liveall[8] = { 1, 1, 1, 1, 1, 1, 1, 1 };
    int ran = 0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "noise8")) { scenario("noise8", none, window); ran = 1; }
        else if (!strcmp(argv[i], "live2_6")) { scenario("live2_6", live2, window); ran = 1; }
        else if (!strcmp(argv[i], "live8")) { scenario("live8", liveall, window); ran = 1; }
        else if (atoi(argv[i]) > 0) window = atoi(argv[i]);
    }
    if (!ran) {
        scenario("noise8", none, window);
        scenario("live2_6", live2, window);
    }
    free(g_live);
    return 0;
}
