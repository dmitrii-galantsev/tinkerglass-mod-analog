// SPDX-License-Identifier: AGPL-3.0-or-later
/* screen.h without a display: the last picture pushed goes to $ANALOG_DUMP as raw NV12. */
#include "../view/screen.h"
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
static screen_buf_t b[2]; static int busy[2], W, Ht; static screen_stats_t st; static screen_buf_t *last;
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
int screen_open(int w, int h, int (*wait)(void)) {
    W = (w + 255) & ~255; Ht = h;
    for (int i = 0; i < 2; i++) { b[i].y = calloc(1, (size_t)W * h * 3 / 2); b[i].uv = b[i].y + W * h; b[i].stride = W; }
    return 0;
}
screen_buf_t *screen_get(void) {
    screen_buf_t *r = NULL;
    pthread_mutex_lock(&mu);
    for (int i = 0; i < 2 && !r; i++) if (!busy[i]) { busy[i] = 1; r = &b[i]; }
    pthread_mutex_unlock(&mu);
    return r;
}
void screen_put_back(screen_buf_t *x) { pthread_mutex_lock(&mu); busy[x - b] = 0; pthread_mutex_unlock(&mu); }
int screen_push(screen_buf_t *x) { if (last) screen_put_back(last); last = x; st.pushed++; return 0; }
screen_buf_t *screen_front(void) { return NULL; }
void screen_rows(screen_buf_t *x, int a, int c) { (void)x; (void)a; (void)c; }
int screen_vsync(void) { return -1; }
int screen_timing(int *h, int *v) { *h = *v = 0; return -1; }
int screen_stop(int h, int v, int pal) { (void)h; (void)v; (void)pal; return -1; }
int screen_start(void) { return -1; }
int screen_back(void) { return 0; }
void screen_stats(screen_stats_t *s) { *s = st; }
void screen_close(void) {
    const char *p = getenv("ANALOG_DUMP");
    FILE *f = p && last ? fopen(p, "wb") : NULL;
    if (f) { fwrite(last->y, 1, (size_t)W * Ht * 3 / 2, f); fclose(f); }
}
