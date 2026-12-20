/* clip_poll.c on the host: which of DJI's questions to the recorder are answered from memory, and for how long. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdio.h>
#include <string.h>

#include "../clip_poll.c"

static int g_failed, g_analog = 1;
int stock_ui_analog(void) { return g_analog; }
#define CHECK(c, what) do { if (!(c)) { g_failed++; printf("FAILED line %d: %s\n", __LINE__, what); } } while (0)

static void no_log(char level, const char *mod, const char *fmt, ...) { (void)level; (void)mod; (void)fmt; }

static int g_asked, g_answer;
static char g_clip[16] = "7.mov";
static int server(void *handle, void *param)
{
    (void)handle;
    g_asked++;
    if (!g_answer) strcpy((char *)param + 0x54, g_clip);
    return g_answer;
}

static uint8_t q[CLIP_PARAM];
static int ask(uint32_t mask, uint32_t id, void *handle, int64_t ms)
{
    memset(q, 0, sizeof q);
    memcpy(q, &mask, 4); memcpy(q + 4, &id, 4);
    return clip_ask(server, handle, q, ms);
}
#define CLIP(want) (!strcmp((char *)q + 0x54, want))
static int asked(void) { const int n = g_asked; g_asked = 0; return n; }

int main(void)
{
    int a, b;
    void *h = &a, *h2 = &b;
    const tg_host host = { .log = no_log };

    ask(0x10, 1, h, 0); ask(0x10, 1, h, 1000);
    CHECK(asked() == 2, "before the build check every question passes");
    clip_poll_start(&host);

    CHECK(ask(0x10, 1, h, 2000) == 0 && CLIP("7.mov") && asked() == 1, "the first one in analog is asked");
    int64_t t = 2000;
    for (int i = 0; i < 1000; i++) if (ask(0x10, 1, h, t += 1000) || !CLIP("7.mov")) { CHECK(0, "the answer kept"); break; }
    CHECK(asked() == 0, "then none, for as long as it goes on");

    ask(0x40, 0, h, t); ask(0x40, 1, h, t); ask(0x10, 0, h, t); ask(1, 1, h, t);
    CHECK(asked() == 4, "other questions and the other recorder always pass");
    CHECK(ask(0x10, 1, h, t += 1000) == 0 && CLIP("7.mov") && asked() == 0, "and leave the answer as it was");

    strcpy(g_clip, "0.mov");
    CHECK(ask(0x10, 1, h, t += CLIP_GAP_MS + 1) == 0 && CLIP("0.mov") && asked() == 1, "a pause: the background recorder may have run");
    ask(0x10, 1, h2, t += 1000);
    CHECK(asked() == 1, "another handle");

    g_analog = 0;
    ask(0x10, 1, h2, t += 1000); ask(0x10, 1, h2, t += 1000);
    CHECK(asked() == 2, "every one outside analog");
    g_analog = 1;
    strcpy(g_clip, "1.mov");
    CHECK(ask(0x10, 1, h2, t += 1000) == 0 && CLIP("1.mov") && asked() == 1, "analog again: not the answer from before");

    g_analog = 0; ask(0x10, 1, h, t += 1000); g_analog = 1; asked();
    g_answer = -1007;                   /* no clip */
    CHECK(ask(0x10, 1, h, t += 1000) == -1007 && ask(0x10, 1, h, t += 1000) == -1007 && asked() == 2, "a failure is not kept");
    g_answer = 0;
    CHECK(ask(0x10, 1, h, t += 1000) == 0 && asked() == 1 && ask(0x10, 1, h, t += 1000) == 0 && asked() == 0, "the next good one is");

    printf(g_failed ? "%d failed\n" : "ok\n", g_failed);
    return g_failed != 0;
}
