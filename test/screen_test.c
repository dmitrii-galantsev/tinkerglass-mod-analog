/* screen.c's way back to DJI's timing, with a pretended display: what a picture that was killed, or DJI's liveview, can leave. */
#include "../view/screen.c"

int quickkey_open(void) { return 1; }
void quickkey_start(void) {}
void quickkey_stop(void) {}

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __func__, __LINE__, #c); fails++; } } while (0)

static uint32_t now[T_WORDS], g_mode;
static int sets, on, stuck, dark;       /* dark: so many times the panel does not light up */
static const uint32_t PAL[T_WORDS] = { TG_PANEL_PAL_KHZ, 1920, 1996, 1998, TG_PANEL_PAL_H, 0, 1080, 1100, 1102, TG_PANEL_PAL_V, 0, 0, 0 };
static int get(void *d, void *w) { (void)d; memcpy(w, now, sizeof now); return 0; }
static int output(void *d, uint8_t o) { (void)d; if (o && dark) { dark--; return -1; } on = o; return 0; }
static int mode(void *d, void *w) { (void)d; *(uint32_t *)w = g_mode; return 0; }
static int set(void *d, void *w) {
    (void)d;
    sets++;
    if (stuck) return -1;
    g_mode = *(uint32_t *)w;
    if (TG_PANEL_FIXED) memcpy(now, g_mode == TG_PANEL_PAL_MODE ? PAL : NTSC, sizeof now);
    return 0;
}
static void from(const uint32_t *w, uint32_t m) { memcpy(now, w, sizeof now); g_mode = m; sets = 0; on = 1; timing_open(); }

int main(void) {
    if (!freopen("/dev/null", "w", stderr)) return 1;
    H.timing_get = get; H.output = output; H.mode_get = mode; H.mode_set = set;
    from(NTSC, TG_PANEL_OWN_MODE);
    CHECK(!sets && on && S.h == TG_PANEL_H && S.v == TG_PANEL_V);
    if (TG_PANEL_FIXED) {
        from(PAL, TG_PANEL_PAL_MODE);                   /* killed in PAL */
        CHECK(sets == 1 && on && g_mode == TG_PANEL_OWN_MODE && S.h == TG_PANEL_H && S.v == TG_PANEL_V);
        uint32_t other[T_WORDS];                        /* a mode of DJI's liveview */
        memcpy(other, NTSC, sizeof other); other[T_H] = 2750;
        from(other, 2023);
        CHECK(sets == 1 && on && g_mode == TG_PANEL_OWN_MODE && S.h == TG_PANEL_H);
        dark = 7;
        from(PAL, TG_PANEL_PAL_MODE);                   /* it lights up late */
        CHECK(sets == 1 && on && S.h == TG_PANEL_H);
        dark = 1000;
        from(PAL, TG_PANEL_PAL_MODE);                   /* never: that is no success, whatever its timing says */
        CHECK(!on && S.h == 0);
        dark = 0;
        stuck = 1;
        from(PAL, TG_PANEL_PAL_MODE);                   /* the panel does not take it: lit, and whole fields only */
        CHECK(sets == 1 && on && S.h == 0 && screen_timing(&(int){ 0 }, &(int){ 0 }) == -1);
    }
    puts(fails ? "FAILED" : "ok");
    return fails != 0;
}
