/*
 * adjust — brightness, contrast and colour of the analog picture, seen as they change.
 *
 * A page of the quick bar (quickbar.c): a bar at the foot of the screen over the live picture. Four cameras have a set each;
 * which one is in use is chosen here, the goggles cannot tell cameras apart. Every change goes to the viewer at once
 * (view/hud.c listens) and, a moment after the last one or when the bar closes before that, into picture.conf in the
 * analog dir, which the viewer reads when a picture starts. A thread of its own writes it: flash can take long, and the
 * keys do not wait for it.
 *
 * Left/Right choose, Up/Down change, OK on Reset takes this camera's set back to the picture as received. Back closes;
 * so does IDLE_MS without a key.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <pthread.h>
#include <unistd.h>

#include "adjust_draw.h"
#include "dgram.h"
#include "tgc.h"

#define IDLE_MS 30000
#define SAVE_MS 1500            /* after the last change: not one write to flash for every step */

static char g_path[TGC_PATH_MAX];
static tone_file_t g_set;               /* the page's */
static int g_unsaved;                   /* g_set is not on flash, nor on its way there */

static int save(const tone_file_t *t)
{
    char text[128];
    const int n = tone_print(text, sizeof text, t);
    if (n <= 0) errno = EOVERFLOW;
    else if (tgc_write_atomic(g_path, text, (size_t)n, 0644) == 0) return 0;
    tgc_log('W', "analog", "adjust: not saved: %s", strerror(errno));
    return -1;
}

/* One save at a time. The thread has a copy of its own; done is atomic: 0 it still writes, 1 written, -1 failed */
static struct { pthread_t th; int runs, done; tone_file_t t; } W;

static void *writer(void *arg)
{
    (void)arg;
    const int r = save(&W.t) == 0 ? 1 : -1;
    __atomic_store_n(&W.done, r, __ATOMIC_RELEASE);
    return NULL;
}

static void save_begin(void)
{
    W.t = g_set;
    W.done = 0;
    W.runs = pthread_create(&W.th, NULL, writer, NULL) == 0;
    if (!W.runs) W.done = save(&W.t) == 0 ? 1 : -1;     /* no thread: here, then */
    g_unsaved = 0;
}

/* The save's end, 0 while it writes (wait: until it has). To be asked while one is under way */
static int save_end(int wait)
{
    if (!wait && !__atomic_load_n(&W.done, __ATOMIC_ACQUIRE)) return 0;
    if (W.runs) pthread_join(W.th, NULL);
    W.runs = 0;
    const int r = W.done;
    W.done = 0;
    if (r < 0) g_unsaved = 1;
    return r;
}

/* The viewer hears the values in use. What to say when there is none */
static const char *tell(int fd)
{
    const uint32_t w = tone_pack(g_set.set[g_set.camera]);
    return dgram_send(fd, TONE_SOCKET, &w, sizeof w) ? NULL : "No analog picture to show it on";
}

static int g_saving;                    /* a save is under way */

void adjust_page(tg_ui *ui)
{
    char dir[TGC_PATH_MAX], text[256];
    tgc_path(dir, sizeof dir, TG_PATH_ANALOG_DIR);
    tgc_join(g_path, sizeof g_path, dir, TONE_FILE);
    tone_parse(&g_set, tgc_read(g_path, text, sizeof text) < 0 ? "" : text);

    const int out = dgram_open();
    int focus = AD_BRIGHT, tried = 0;   /* tried: a save of these values failed; once more on closing */
    const char *note = NULL;
    int64_t last = tgc_mono_ms(), changed_at = 0;
    adjust_draw(ui, &g_set, focus, note);
    tg_ui_present(ui);
    for (;;) {
        const int k = tg_ui_key(ui, g_saving ? 50 : 250);
        const int64_t now = tgc_mono_ms();
        if (k == TG_UI_BACK || k == TG_UI_EXIT) break;
        int changed = 0, draw = k != TG_UI_NONE;
        switch (k) {
        case TG_UI_LEFT: if (focus > 0) focus--; break;
        case TG_UI_RIGHT: if (focus < AD_TILES - 1) focus++; break;
        case TG_UI_UP: changed = adjust_step(&g_set, focus, 1); break;
        case TG_UI_DOWN: changed = adjust_step(&g_set, focus, -1); break;
        case TG_UI_OK: if (focus == AD_RESET) changed = adjust_reset(&g_set); break;
        }
        if (k != TG_UI_NONE) last = now;
        if (changed) {
            g_unsaved = 1;
            tried = 0;
            changed_at = now;
            note = tell(out);
        }
        const int end = g_saving ? save_end(0) : 0;
        if (end) {
            g_saving = 0;
            tried = end < 0 && !memcmp(&W.t, &g_set, sizeof g_set);     /* changed since: those values get a try of their own */
            /* told once more: a picture that began since the change has read the file as it was before */
            note = tell(out);
            if (end < 0) note = "Could not be saved";
            draw = 1;
        }
        if (g_unsaved && !g_saving && !tried && now - changed_at >= SAVE_MS) { save_begin(); g_saving = 1; }
        if (now - last > IDLE_MS) break;
        if (draw) { adjust_draw(ui, &g_set, focus, note); tg_ui_present(ui); }
    }
    const tone_set_t *s = &g_set.set[g_set.camera];
    tgc_log('I', "analog", "adjust: camera %d: brightness %d, contrast %d, colour %d", g_set.camera + 1, s->bright, s->contrast, s->colour);
    if (out >= 0) close(out);
}

/* The page's last values, after the card is gone: nobody waits for the flash any more */
void adjust_finish(void)
{
    const int saving = g_saving;
    if (saving) save_end(1);
    g_saving = 0;
    if (!g_unsaved && !saving) return;
    if (g_unsaved) save(&g_set);
    g_unsaved = 0;
    const int out = dgram_open();
    tell(out);
    if (out >= 0) close(out);
}
