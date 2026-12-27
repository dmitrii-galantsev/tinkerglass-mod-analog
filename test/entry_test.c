/*
 * Host test for the analog entry logic (entry.c, no device): the decision
 * table over text buffers, exactly as the worker reads the files.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdio.h>
#include <time.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <string.h>
#include <unistd.h>
#include <stdlib.h>
#include <math.h>

#define TG_ANALOG_TEST 1
#include "../entry.c"
#include "../movtime.c"
#include "../record.c"
#include "../playback.c"
#include "../see_through.c"
#include "../view/quickkey.h"
/* The UI's queue: what is posted runs when the test says so */
static struct { void (*fn)(void *); void *arg; int refuses, posts; } ui;
int stock_ui_post(void (*fn)(void *), void *arg)
{
    if (ui.refuses || ui.fn) return -1;
    ui.fn = fn; ui.arg = arg; ui.posts++;
    return 0;
}
static void ui_run(void)
{
    void (*const fn)(void *) = ui.fn;
    ui.fn = NULL;
    if (fn) fn(ui.arg);
}
static int fake_analog = 1;
int stock_ui_analog(void) { return fake_analog; }
int stock_ui_flying(void) { return 0; }
int stock_ui_type_known(void) { return 1; }
void stock_ui_set(int analog, int connecting, int hud_battery, const char *message) { (void)analog; (void)connecting; (void)hud_battery; (void)message; }
void stock_ui_refuse_later(const char *why) { (void)why; }
void power_watch_start(const tg_host *host, const char *analog_dir) { (void)host; (void)analog_dir; }
void power_watch_step(int analog, const char *status) { (void)analog; (void)status; }

static int toggled[2];
static void *toggled_self;
static void fake_vst_toggle(void *self) { toggled[0]++; toggled_self = self; }
static void fake_vlv_toggle(void *self) { toggled[1]++; toggled_self = self; }
#define PUSH_STATE _ZN10VstManager16pushVstStateToEWE20LIVEVIEW_VST_STATE_t19VST_SWITCH_RESULT_E
#define PUSH_TYPE _ZN10VstManager15pushVstTypeToEWE19LIVEVIEW_VST_TYPE_t
#define TAP_VLV _ZN16VirtualLvManager32triggerVirtualToggleRequestByIMUEv

static int fails;
#define CHECK(cond, msg) do { \
    if (!(cond)) { printf("FAIL: %s\n", msg); fails++; } \
} while (0)

static int fake_run_path(int kind, const char *mod, char *out, int n) {
    return kind == TG_PATH_KIND_RUN && !mod ? snprintf(out, (size_t)n, "/run/test") : -1;
}

/* A recorder of DJI's, as record.c uses it */
static struct { int state, start_slow, start_fails, stop_fails, set_fails, full, full_result, gives_back, full_at_start; uint32_t num, den; uint8_t manager[64]; void *instance; } D;
#define DJI48 3145728
#define DJI50 3276800
#define DJI60 3932160                   /* over 65536: DJI's own after an O4 stream of 60 or 120 */
int capture_full(int on)
{
    if (!on) D.gives_back++;
    if (D.full_result) return D.full_result;
    const int was = D.full;
    D.full = on;
    return was == on ? CAPTURE_OK : CAPTURE_CHANGED;
}
static void *rec_get(void) { return D.manager; }
static int rec_start(void *rm) { (void)rm; D.full_at_start = D.full; if (!D.start_fails && !D.start_slow) D.state = STARTING; return D.start_fails; }
static int rec_stop(void *rm) { (void)rm; if (!D.stop_fails) D.state = STOPPING; return D.stop_fails; }
static void (*g_meanwhile)(void);        /* another thread, right after the state was read */
static int rec_get_state(void *rm)
{
    (void)rm;
    const int s = D.state;
    void (*const f)(void) = g_meanwhile;
    g_meanwhile = NULL;
    if (f) f();
    return s;
}
static int rec_get_param(void *h, rec_param_t *p) { (void)h; p->fps_num = D.num; p->fps_den = D.den; return 0; }
static int rec_set_param(void *h, rec_param_t *p) { (void)h; if (!D.set_fails) { D.num = p->fps_num; D.den = p->fps_den; } return D.set_fails; }

static void stops_and_is_pressed(void) { D.state = 1 /* IDLE */; D.start_slow = 1; record_press(0, 0); }

static void is_stopped(void) { record_press(0, 0); }

static int logged, g_warned;
static void count_log(char level, const char *mod, const char *fmt, ...) { (void)mod; (void)fmt; logged++; g_warned += level == TG_WARN; }

static int rec_state = IDLE, rec_starts, rec_fail = 1;
static void *fake_rec_get(void) { static void *rm[RM_HANDLE / sizeof(void *) + 1]; return rm; }
static int fake_rec_start(void *rm)
{
    (void)rm; rec_starts++;
    if (rec_fail) return -1;
    rec_state = RECORDING;
    return 0;
}
static int fake_rec_stop(void *rm) { (void)rm; rec_state = IDLE; return 0; }
static int fake_rec_state(void *rm) { (void)rm; return rec_state; }
static int fake_stale_stop(void *rm)
{
    (void)rm;
    F_SET(F.pending, now_ns(CLOCK_MONOTONIC));  /* a new start between the sample and the lock */
    return STOPPING;
}
static struct { int type, reads, writes, unreadable, reject, unacknowledged, start_o4, on_read; } stream;
static int fake_stream_get(void *self, int *type)
{
    CHECK(self == &stream, "read from DJI's existing manager");
    stream.reads++;
    if (stream.on_read) rec_state = STARTING;
    if (stream.unreadable) return -1;
    *type = stream.type;
    return 0;
}
static _Bool fake_stream_set(void *self, int type, _Bool save)
{
    CHECK(self == &stream && !save, "a temporary change on DJI's existing manager");
    stream.writes++;
    if (stream.reject) return 0;
    stream.type = type;
    if (stream.start_o4 && type == SOURCE_WIRELESS) rec_state = STARTING;
    return !stream.unacknowledged;
}

/* A fails while B is admitted but has yet to sample the source. No sleeps. */
static pthread_mutex_t gate = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t changed = PTHREAD_COND_INITIALIZER;
static int phase, observed = -1;
static void step_to(int next, int wait_for)
{
    pthread_mutex_lock(&gate);
    if (next) { phase = next; pthread_cond_broadcast(&changed); }
    while (phase < wait_for) pthread_cond_wait(&changed, &gate);
    pthread_mutex_unlock(&gate);
}
static int overlapping_start(void *rm)
{
    (void)rm;
    if (F_GET(F.dispatching) == 1) { step_to(1, 2); return -1; }
    step_to(2, 3);
    observed = stream.type;
    return 0;
}
static int asked_starts;
static int counted_start(void *rm) { asked_starts++; return rec_start(rm); }
static void asks_to_stop(void) { record_request(REC_ASK_STOP); }
/* A round of the entry worker, then one of the UI's */
static void ask_round(int ask) { record_request(ask); record_step(fake_analog, NULL); ui_run(); }
/* The same with auto recording on, n rounds */
static void auto_rounds(const char *status, int n) { while (n--) { record_auto(1, status); record_step(fake_analog, status); ui_run(); } }
static void put(const char *path, const char *text)
{
    FILE *f = fopen(path, "w");
    if (f) { fputs(text, f); fclose(f); }
}
static void *press_rec(void *arg) { record_press(BY_RC, 0); return arg; }

static void select_mode(int analog)
{
    fake_analog = analog;
    record_step(analog, NULL);
}

static int digital_passes(void)
{
    return !record_press(BY_QUICK_BAR, 0) && !record_press(BY_RC, 0) &&
           !record_press(BY_MOTOR_UP, 0) && !record_press(BY_MOTOR_OFF, 0);
}

int main(void)
{
    entry_run_paths(&(tg_host){ .path = fake_run_path }, "/data/test");
    CHECK(!strcmp(g_out, "/run/test/service.log"), "service output belongs to the session");
    /* ---- freshness: analog-enter qualifies the command ---- */
    CHECK(test_decide("", 0, 0) == E_LIST, "fresh, nothing remembered: open matrix");
    CHECK(test_decide("", 0, ENTER_FRESH_MS) == E_LIST, "exactly 5 s is still fresh");
    CHECK(test_decide("", 0, ENTER_FRESH_MS + 1) == E_NOTHING, "stale: ignored");
    CHECK(test_decide("", 0, -1) == E_NOTHING, "missing: ignored");

    /* ---- armed always refuses ---- */
    CHECK(test_decide("locked=1\nband=R\n", 1, 0) == E_NOTHING, "armed refuses");
    CHECK(test_decide("", 1, 0) == E_NOTHING, "armed refuses even on air");

    /* ---- the entry table (the status carries no mode; the conf is it) ---- */
    CHECK(test_decide("locked=1\nband=R\nchannel=4\nfreq_mhz=5806\n", 0, 0) == E_TUNE,
          "remembered, digital: tune at once");
    CHECK(test_decide("mode=1\nband=R\nchannel=4\nfreq_mhz=5806\n", 0, 0) == E_LIST,
          "conf says analog: the list, no retune");
    CHECK(test_decide("mode=1\nlocked=1\nband=R\nchannel=4\nfreq_mhz=5806\n", 0, 0) == E_LIST,
          "analog with a picture: still the list, no retune");
    CHECK(test_decide("", 0, 0) == E_LIST,
          "a link without any conf opens the channel matrix");
    CHECK(test_decide("locked=0\nmode=0\n", 0, 0) == E_LIST,
          "nothing remembered: open matrix directly without forced search");

    /* ---- the tune command (ch is 1-based on the wire) ---- */
    char cmd[64];
    test_tune_cmd(cmd, sizeof cmd, "locked=1\nband=R\nchannel=4\nfreq_mhz=5806\n");
    CHECK(!strcmp(cmd, "set-mode analog band R ch 5 freq 5806"), "tune command format");
    test_tune_cmd(cmd, sizeof cmd, "locked=1\n");
    CHECK(!strcmp(cmd, "set-mode analog band R ch 1 freq 0"),
          "a conf without a channel still tunes something sane");

    /* ---- starting the radio's service ---- */
#define ON "mode=1\nlocked=1\nband=R\nchannel=4\nfreq_mhz=5806\n"
#define TUNE "set-mode analog band R ch 5 freq 5806\n"
    CHECK(test_service("", 0, 0, ON) == S_NOTHING, "nothing asked, radio stock: no service");
    CHECK(test_service(TUNE, 0, 0, "") == S_START, "a command starts it");
    CHECK(test_service("search all\n", 0, 0, "") == S_START, "a search starts it");
    CHECK(test_service(TUNE "set-mode digital\n", 0, 0, ON) == S_DROP, "digital while digital: nothing to start");
    CHECK(test_service("set-mode digital\n" TUNE, 0, 0, ON) == S_START, "the last command counts");
    CHECK(test_service("set-mode digital\n", 1, 0, "") == S_START, "digital, but the radio is still ours");
    CHECK(test_service("", 1, 0, ON) == S_RESUME, "killed while analog: on again");
    CHECK(test_service("", 1, 0, "mode=0\nlocked=1\n") == S_START, "killed on the way out: put the radio back");
    CHECK(test_service("", 1, 1, "mode=0\n") == S_NOTHING && test_service(TUNE, 1, 1, ON) == S_DROP, "not while an O4 aircraft flies with it");

    CHECK(test_wants_screen(TUNE, 0, "") && test_wants_screen("search all\n", 0, "") && test_wants_screen("", 1, ON),
          "a picture, a search, a resume: DJI's camera view must be off first");
    CHECK(!test_wants_screen("set-mode digital\n", 1, "") && !test_wants_screen("", 1, "mode=0\nlocked=1\n"),
          "putting the radio back needs no screen");

    CHECK(test_works("state=viewing\nlink=0\n") && test_works("state=searched\n") && test_works("state=live\nlink=0\n"),
          "a picture, search, or live sweep: earlier starts don't count");
    CHECK(!test_works("state=starting\n") && !test_works("state=searching\n") && !test_works("state=digital\n") && !test_works(""),
          "anything else does not prove that it works");
    CHECK(test_clean_exit_ack("state=digital\nlink=0\n", 1) && !test_clean_exit_ack("state=digital\nlink=0\n", 0),
          "a fresh digital shutdown resets the start budget, an unchanged pre-start file does not");
    CHECK(!test_clean_exit_ack("state=failed\nlink=0\n", 1) && !test_clean_exit_ack("state=starting\nlink=0\n", 1),
          "failed or interrupted starts do not reset the start budget");

    /* ---- is an O4 aircraft flying ---- */
    int64_t until = 0;
    CHECK(!stock_ui_is_flying(0, 0, 1000, &until) && !stock_ui_is_flying(0, 1, 1000, &until), "no aircraft, whatever its last motors: free");
    CHECK(!stock_ui_is_flying(1, 0, 2000, &until) && stock_ui_is_flying(1, 1, 3000, &until), "connected: the motors decide");
    CHECK(stock_ui_is_flying(0, 1, 4000, &until) && stock_ui_is_flying(0, 0, 12999, &until), "a gap in the link changes nothing");
    CHECK(!stock_ui_is_flying(0, 1, 13000, &until), "a lost aircraft does not block for good");
    CHECK(stock_ui_is_flying(1, 1, 20000, &until) && !stock_ui_is_flying(1, 0, 20250, &until), "disarmed: free at once");

    /* ---- the conf: all or nothing ---- */
    char dir[] = "/tmp/tg-entry-XXXXXX", path[64], text[9000];
    CHECK(mkdtemp(dir) != NULL, "a directory");
    snprintf(path, sizeof path, "%s/analog.conf", dir);
    FILE *f = fopen(path, "w");
    fputs("mode=0\ntheme=Ember\n", f); fclose(f);
    CHECK(test_set_mode(path, "1") == 0, "mode set");
    f = fopen(path, "r"); text[fread(text, 1, sizeof text - 1, f)] = 0; fclose(f);
    CHECK(!strcmp(text, "mode=1\ntheme=Ember\n"), "and the rest kept");
    f = fopen(path, "w"); fputs("mode=0\n", f); for (int i = 0; i < 9000; i++) fputc('x', f); fclose(f);
    CHECK(test_set_mode(path, "1") != 0, "more than fits: refused");
    f = fopen(path, "r"); const size_t kept = fread(text, 1, sizeof text - 1, f); fclose(f);
    CHECK(kept == sizeof text - 1 && !memcmp(text, "mode=0\nxxx", 10), "and the file left alone");
    unlink(path);
    snprintf(path, sizeof path, "%s/files.lock", dir); unlink(path); rmdir(dir);

    /* ---- a video from the Album ---- */
    int held = 0;
    CHECK(playback_decide(SCENE_PLAY, 1, 0, &held) && !held && playback_decide(SCENE_PLAY, 2, 0, &held), "digital: as stock");
    CHECK(!playback_decide(SCENE_PLAY, 1, 1, &held) && held, "analog: the radio keeps its power, the picture pauses");
    CHECK(!playback_decide(SCENE_PLAY, 2, 1, &held) && !held, "and goes on after the video");
    playback_decide(SCENE_PLAY, 1, 1, &held);
    CHECK(!playback_decide(SCENE_PLAY, 2, 0, &held) && !held, "no end without a begin, even if analog ended meanwhile");
    playback_decide(SCENE_PLAY, 1, 0, &held);
    CHECK(playback_decide(SCENE_PLAY, 2, 1, &held), "an end the system waits for, even if analog began meanwhile");
    CHECK(playback_decide(SCENE_PLAY + 1, 1, 1, &held) && !held, "other scenes pass");

    /* ---- DJI's tap for the camera view ---- */
    _ZN16VirtualLvManager32triggerVirtualToggleRequestByIMUEv(NULL);
    CHECK(!dropped("x"), "before the build check every tap passes");
    see_through_start(&(tg_host){ .log = count_log });
    logged = 0;
    _ZN16VirtualLvManager32triggerVirtualToggleRequestByIMUEv(NULL);
    _ZN10VstManager29triggerNormalVstToggleRequestEv(NULL);
    CHECK(logged == 2, "analog: both taps are ignored, and said so");
    fake_analog = 0;
    CHECK(!dropped("x") && logged == 2, "digital: as stock");
    fake_analog = 1;

    /* ---- analog asked for while the camera view is on: the gate ---- */
    gate_t g = { 0 };
    int toggle, r;
    const int64_t t = 100000;
    CHECK(gate_step(&g, 0, 0, t, &toggle) == SEE_THROUGH_GO && !toggle, "the view off: analog goes at once");
    CHECK(gate_busy(&g, t + 1000) && !gate_busy(&g, t + HOLD_MS), "taps wait until the service runs");
    g = (gate_t){ 0 };
    CHECK(gate_step(&g, 1, 0, t, &toggle) == SEE_THROUGH_WAIT && toggle, "on: turned off");
    CHECK(gate_step(&g, 1, 0, t + 250, &toggle) == SEE_THROUGH_WAIT && !toggle, "once, not again while it switches");
    CHECK(gate_busy(&g, t + 250), "taps wait meanwhile");
    CHECK(gate_step(&g, 0, t + 400, t + 500, &toggle) == SEE_THROUGH_WAIT && !toggle, "off: DJI gets a moment for the planes");
    CHECK(gate_step(&g, 0, t + 400, t + 400 + SETTLE_MS, &toggle) == SEE_THROUGH_GO && !toggle, "then analog goes");
    g = (gate_t){ 0 };
    int64_t now = t;
    gate_step(&g, 1, 0, now, &toggle);
    for (now += 250; (r = gate_step(&g, 1, 0, now, &toggle)) == SEE_THROUGH_WAIT && !toggle; now += 250) {}
    CHECK(r == SEE_THROUGH_REFUSE && now >= t + OFF_WAIT_MS && now < t + OFF_WAIT_MS + 250, "a view that stays on refuses analog, in bounded time");
    CHECK(!gate_busy(&g, now), "and taps work again");
    CHECK(gate_step(&g, 1, 0, now + 250, &toggle) == SEE_THROUGH_WAIT && toggle, "the next request tries again");
    g = (gate_t){ 0 };
    gate_step(&g, 1, 0, t, &toggle);
    CHECK(gate_step(&g, 1, 0, t + OFF_WAIT_MS + 5000, &toggle) == SEE_THROUGH_WAIT && toggle,
          "a request that went away while waiting does not refuse the next one");

    /* ---- the same over DJI's calls ---- */
    int vst_mgr, vlv_mgr;
    g_toggle[0] = fake_vst_toggle; g_toggle[1] = fake_vlv_toggle;
    fake_analog = 0;
    PUSH_TYPE(&vst_mgr, 1);
    PUSH_STATE(&vst_mgr, 0, 0);
    CHECK(see_through_clear() == SEE_THROUGH_GO && !toggled[0] && !toggled[1], "as at boot: the view is off, analog goes");
    g_gate = (gate_t){ 0 };
    TAP_VLV(&vlv_mgr);
    CHECK(toggled[1] == 1, "digital: the tap passes");
    PUSH_STATE(&vst_mgr, 1, 0);
    CHECK(see_through_clear() == SEE_THROUGH_WAIT && toggled[1] == 2 && toggled_self == &vlv_mgr,
          "analog asked with the view on: the tap's toggle, on the tap's manager");
    logged = 0;
    TAP_VLV(&vlv_mgr);
    CHECK(toggled[1] == 2 && logged == 1, "a tap meanwhile is ignored");
    CHECK(see_through_clear() == SEE_THROUGH_WAIT && toggled[1] == 2, "toggled once");
    _ZN10VstManager22pushVirtualLvStateToEWE20LIVEVIEW_VST_STATE_t19VST_SWITCH_RESULT_E(&vst_mgr, 0, 0);
    CHECK(g_state == 1, "the virtual lv push only goes to the log: its numbers are not known");
    PUSH_STATE(&vst_mgr, 0, 0);
    CHECK(see_through_clear() == SEE_THROUGH_WAIT && toggled[1] == 2, "off: a moment for the planes, no toggle");
    g_gate = (gate_t){ 0 };
    PUSH_TYPE(&vst_mgr, 0);
    PUSH_STATE(&vst_mgr, 1, 0);
    CHECK(see_through_clear() == SEE_THROUGH_WAIT && toggled[0] == 1 && toggled_self == &vst_mgr, "the plain view: its own toggle");
    g_gate = (gate_t){ 0 };
    g_toggle[0] = NULL;
    CHECK(see_through_clear() == SEE_THROUGH_REFUSE && toggled[0] == 1, "no toggle: refused at once");
    PUSH_STATE(&vst_mgr, 0, 0);
    g_gate = (gate_t){ 0 };
    fake_analog = 1;

    /* ---- the record button ---- */
    CHECK(record_wanted(BY_QUICK_BAR, 0, 0) == 1 && record_wanted(BY_QUICK_BAR, 0, 1) == 0, "a press starts, the next one stops");
    CHECK(record_wanted(BY_RC, 0, 0) == 1, "the remote's button too");
    CHECK(record_wanted(BY_QUICK_BAR, 1, 0) == -1, "a long press (photo or video) does nothing");
    CHECK(record_wanted(BY_MOTOR_UP, 0, 0) == -1 && record_wanted(BY_MOTOR_OFF, 0, 1) == -1, "no aircraft's motors");

    /* ---- the recorder's source: write-back for analog, then DJI's own again ---- */
    {
        const char *saved = g_source_note;
        char note[] = "/tmp/tg-source-XXXXXX";
        int fd = mkstemp(note);
        if (fd < 0) return 1;
        close(fd); unlink(note); g_source_note = note;
        void *rm = fake_rec_get(), *ms = &stream;
        H = &(tg_host){ .log = count_log };
        R.instance = &rm; R.state = fake_rec_state; R.get = fake_rec_get; R.start = fake_rec_start; R.stop = fake_rec_stop;
        M.get = fake_stream_get;
        int warnings = g_warned;
        source_start(&ms);              /* e.g. N3 without the setter */
        select_mode(1);
        CHECK(!M.instance && g_warned == warnings + 1 && !stream.reads && !stream.writes, "missing symbols: warn and leave the source alone");
        M.set = fake_stream_set; source_start(&ms);
        fake_analog = 0; record_step(1, NULL);
        CHECK(!stream.reads && digital_passes(), "the UI declined analog: stay digital");
        rm = NULL; select_mode(1);
        rm = fake_rec_get(); ms = NULL; select_mode(1);
        CHECK(!stream.reads && !stream.writes, "no recorder or no media service: wait");
        CHECK(record_press(BY_QUICK_BAR, 0) && !rec_starts, "an early press cannot start on wireless");
        ms = &stream; stream.type = 1;
        select_mode(1); select_mode(1);
        CHECK(rec_starts == 1, "an early press reaches an already-selected panel exactly once");
        select_mode(0); stream.type = 0;
        fake_analog = 1;
        record_press(BY_RC, 0); select_mode(0);
        CHECK(!M.until, "leaving analog cancels a waiting press");
        fake_analog = 1; record_press(BY_RC, 0); F_SET(M.until, 1);
        select_mode(1); select_mode(0);
        CHECK(rec_starts == 1, "an expired press never starts a later recording");
        fake_analog = 1;
        record_press(BY_RC, 0); record_press(BY_QUICK_BAR, 0);
        select_mode(1);
        CHECK(rec_starts == 1, "the second press cancels the first before confirmation");
        rec_fail = 0;
        CHECK(record_press(BY_RC, 0) && rec_state == RECORDING, "analog recording started");
        select_mode(1);
        rec_state = IDLE;              /* DJI stopped it without a press */
        stream.start_o4 = 1; select_mode(0);
        CHECK(rec_state == STARTING, "an O4 start during restoration never inherits the old stop");
        stream.start_o4 = 0; rec_fail = 1; F_SET(F.armed, 0);
        rec_state = IDLE; select_mode(1);
        stream.writes = 0; stream.on_read = 1; select_mode(0);
        CHECK(!stream.writes && rec_state == STARTING && M.restore, "O4 started during the source read: defer the write");
        stream.on_read = 0; rec_state = IDLE; select_mode(0);
        stream.writes = 0;
        ms = &stream; rec_state = RECORDING; select_mode(1);
        rec_state = IDLE; F_SET(F.pending, now_ns(CLOCK_MONOTONIC)); select_mode(1);
        CHECK(!stream.writes, "neither an O4 recording nor a pending start loses its source");
        CHECK(record_active() && !record_runs(), "a pending start is a recording to the power watch");
        F_SET(F.pending, 0); select_mode(1);
        CHECK(!record_active(), "and an idle recorder without one is not");
        CHECK(M.ready && stream.type == 1 && stream.writes == 1, "panel confirmed before starting");

        pthread_t a, b;
        R.start = overlapping_start;
        if (pthread_create(&a, NULL, press_rec, NULL)) return 1;
        step_to(0, 1);
        if (pthread_create(&b, NULL, press_rec, NULL)) return 1;
        pthread_join(a, NULL);
        select_mode(0);
        CHECK(start_pending() && digital_passes(), "A's failure cannot release B's source or block digital presses");
        CHECK(record_active(), "nor hide B's start from the power watch");
        step_to(3, 0); pthread_join(b, NULL);
        R.start = fake_rec_start;
        CHECK(observed == 1 && F_GET(F.pending), "B starts on the panel and gets its own settle time");
        select_mode(0);
        for (rec_state = STARTING; rec_state <= STOPPING; rec_state++) select_mode(0);
        CHECK(!M.ready && stream.type == 1 && stream.writes == 1, "wait for the recording to finish before restoring");
        F_SET(F.armed, 0); rec_state = IDLE;
        stream.reject = 1; select_mode(0);
        CHECK(stream.type == 1 && stream.writes == 2 && digital_passes(), "O4 can start even after a failed restore");
        stream.reject = 0; select_mode(0);
        CHECK(stream.type == 0 && stream.writes == 3 && digital_passes(), "restore on retry, manual and motor events stay with DJI");

        stream.writes = 0; stream.type = 1;
        select_mode(1);
        CHECK(M.ready, "already on write-back: ready to record");
        select_mode(0);
        CHECK(!stream.writes && stream.type == 1, "preserve DJI's pre-existing panel selection");
        stream.type = 0; stream.reject = 1; select_mode(1);
        CHECK(!M.ready && !M.restore && !source_owed(), "a rejected switch never claims the panel");
        stream.reject = 0; stream.writes = 0;
        stream.type = 0; select_mode(1); stream.type = 2; select_mode(0);
        CHECK(!M.restore && stream.writes == 1 && stream.type == 2, "another owner changed the source: give up immediately");
        /* the pilot turns DJI's Camera View Recording off while in analog (seen on the goggles: no file) */
        stream.type = 1; select_mode(1); stream.type = 0;
        rec_fail = 0; rec_starts = 0;
        CHECK(record_press(BY_RC, 0) && !rec_starts, "the source changed since: not started on wireless");
        select_mode(1);
        CHECK(rec_starts == 1 && stream.type == 1 && rec_state == RECORDING, "switched again, then started once");
        CHECK(record_press(BY_RC, 0) && rec_state == IDLE, "and stopped");
        F_SET(F.armed, 0); F_SET(F.pending, 0); rec_fail = 1;
        select_mode(0);
        CHECK(stream.type == 0 && !source_owed(), "the pilot's new setting is back in O4");
        rec_starts = 0; fake_analog = 1; record_press(BY_RC, 0);
        CHECK(F_GET(M.until), "REC held for a source check");
        stream.on_read = 1; select_mode(1);
        CHECK(!F_GET(M.until) && !M.ready, "busy during the source read cancels the held press");
        stream.on_read = 0; rec_state = IDLE; select_mode(1);
        CHECK(M.ready && !rec_starts, "becoming idle again cannot replay that press");
        select_mode(0);
        stream.type = 0; stream.unacknowledged = 1;
        select_mode(1);
        CHECK(M.ready && stream.type == 1 && source_owed(), "read back even after a failed notification");
        M.checked = M.ready = M.restore = 0;    /* UI restarted on this boot */
        select_mode(0);
        CHECK(stream.type == 0 && !source_owed(), "restore across a UI restart and remove the note");
        stream.unacknowledged = 0;
        CHECK(!files_replace(note, "previous-boot", 13), "write an old note");
        M.checked = 0; stream.type = 1; select_mode(0);
        CHECK(stream.type == 1 && access(note, F_OK) != 0, "a previous boot owns nothing");

        for (int unreadable = 0; unreadable <= 1; unreadable++) {
            stream.type = 0; select_mode(1);
            stream.unreadable = unreadable; stream.reject = 1;
            stream.reads = stream.writes = 0; warnings = g_warned;
            for (int i = 0; i < 10; i++) { select_mode(0); CHECK(digital_passes(), "O4 always goes to DJI"); }
            CHECK(!M.restore && !source_owed() && g_warned == warnings + 1, "warn once, then stop restoring");
            CHECK(unreadable ? stream.reads == 3 && !stream.writes : stream.writes == 3, "three attempts at most");
            stream.reject = stream.unreadable = 0;
        }
        F_SET(F.pending, now_ns(CLOCK_MONOTONIC) - (TG_RECORD_SETTLE_MS + 1) * 1000000LL);
        R.state = fake_stale_stop;
        rate_step(rm);
        CHECK(F_GET(F.pending), "a stale STOPPING sample cannot clear a newer start");
        R.state = fake_rec_state;
        F_SET(F.pending, now_ns(CLOCK_MONOTONIC) - (TG_RECORD_SETTLE_MS + 1) * 1000000LL);
        rate_step(rm);
        CHECK(!F_GET(F.pending), "an unchanged pending start still times out");
        R.instance = NULL; rec_fail = 0; stream.writes = 0;
        source_start(&ms);
        select_mode(1);
        CHECK(record_press(BY_RC, 0) && rec_state == RECORDING, "getInstance alone still permits a start");
        CHECK(record_press(BY_RC, 0) && rec_state == IDLE, "getInstance alone still permits a stop");
        select_mode(0);
        CHECK(!stream.writes && !start_pending(), "no recorder instance symbol: leave the source to DJI");
        fake_analog = 1;
        memset(&R, 0, sizeof R); memset(&M, 0, sizeof M); memset(&F, 0, sizeof F);
        g_source_note = saved; unlink(note); H = NULL;
    }

    /* ---- Back pushed twice: the pushes ---- */
    {
        long long first = 0;
        CHECK(!quickkey_twice(&first, 1000, 0, 500) && quickkey_twice(&first, 1400, 0, 500), "two pushes close together");
        CHECK(!quickkey_twice(&first, 1500, 0, 500), "a third is a first again");
        CHECK(!quickkey_twice(&first, 2500, 0, 500), "too far apart");
        CHECK(!quickkey_twice(&first, 2600, 3600, 500) && !quickkey_twice(&first, 3000, 3600, 500) && !quickkey_twice(&first, 3599, 3600, 500), "in a menu and just after it: nothing");
        CHECK(!quickkey_twice(&first, 3700, 3600, 500) && quickkey_twice(&first, 4000, 3600, 500), "then two count again");
        const long long wall = 1798000000000;
        CHECK(quickkey_at(wall - 30, wall, 5000) == 4970, "a push's time on the clock the pause goes by");
        CHECK(!quickkey_twice(&first, quickkey_at(wall - 300, wall, 5000), 6000, 500) && !quickkey_twice(&first, quickkey_at(wall, wall, 5000), 6000, 500), "so in a menu it is before the end of the pause");
    }

    /* ---- another mod asks for a recording: the file ---- */
    {
        char dir[] = "/tmp/tg-ask-XXXXXX";
        CHECK(mkdtemp(dir) != NULL, "a directory");
        snprintf(g_rec, sizeof g_rec, "%s/rec-toggle", dir);
        snprintf(g_rec_taken, sizeof g_rec_taken, "%s.taken", g_rec);
        CHECK(rec_request() == REC_ASK_NONE, "no file: nothing");
        put(g_rec, "on");
        CHECK(rec_request() == REC_ASK_START && access(g_rec, F_OK) && access(g_rec_taken, F_OK), "on: a start, and the file is gone");
        CHECK(rec_request() == REC_ASK_NONE, "once");
        put(g_rec, "off");
        CHECK(rec_request() == REC_ASK_STOP, "off: a stop");
        const char *const bad[] = { "", "o", "ON", "on\n", "only", "offf", "toggle", "off and more than fits" };
        for (size_t i = 0; i < sizeof bad / sizeof *bad; i++) {
            put(g_rec, bad[i]);
            CHECK(rec_request() == REC_ASK_NONE && access(g_rec, F_OK), "anything else: nothing, and the file is gone");
        }
        mkdir(g_rec, 0700);             /* read() fails, for root too */
        CHECK(rec_request() == REC_ASK_NONE, "one that cannot be read: nothing");
        put(g_rec, "on");
        CHECK(rec_request() == REC_ASK_START, "and it is not in the way of the next");
        rmdir(dir);
    }

    /* ---- and what the recorder does ---- */
    {
        void *ms = &stream;
        const char *saved = g_source_note;
        g_source_note = "/nonexistent/recorder.source";
        const tg_host host = { .log = count_log };
        H = &host;
        memset(&stream, 0, sizeof stream); stream.type = SOURCE_PANEL;
        D.instance = D.manager; D.state = IDLE; D.start_slow = 0; D.start_fails = 0;
        R.instance = &D.instance; R.get = rec_get; R.start = counted_start; R.stop = rec_stop; R.state = rec_get_state;
        M.get = fake_stream_get; M.set = fake_stream_set; source_start(&ms);
        fake_analog = 1;
#define SETTLED(s) do { D.state = (s); F_SET(F.pending, 0); F_SET(F.armed, 0); } while (0)

        record_request(REC_ASK_START); record_step(1, NULL);
        CHECK(!asked_starts && ui.fn, "the worker only posts it");
        ui_run();
        CHECK(asked_starts == 1 && D.state == STARTING && g_ours, "on: started on the UI thread, as ours");
        ask_round(REC_ASK_START); D.state = RECORDING; ask_round(REC_ASK_START);
        CHECK(asked_starts == 1 && D.state == RECORDING && !g_ask, "on again: goes on");
        ask_round(REC_ASK_STOP);
        CHECK(D.state == STOPPING && !g_ask, "off: stopped");
        ask_round(REC_ASK_STOP); SETTLED(IDLE); ask_round(REC_ASK_STOP);
        CHECK(D.state == IDLE && asked_starts == 1 && !g_ask, "off again: nothing");
        D.state = RECORDING; D.stop_fails = -1; ask_round(REC_ASK_STOP);
        CHECK(D.state == RECORDING && g_ask == REC_ASK_STOP, "off that the recorder refuses: kept");
        D.stop_fails = 0; ask_round(REC_ASK_NONE);
        CHECK(D.state == STOPPING && !g_ask, "and stopped the next round");
        SETTLED(IDLE); D.start_fails = -1; ask_round(REC_ASK_START); D.start_fails = 0; ask_round(REC_ASK_NONE);
        CHECK(asked_starts == 2 && D.state == IDLE && !g_ask, "on that it refuses: not tried again");
        asked_starts = 1;

        D.state = STOPPING; ask_round(REC_ASK_START); ask_round(REC_ASK_NONE);
        CHECK(asked_starts == 1 && g_ask == REC_ASK_START, "on while it stops: kept");
        SETTLED(IDLE); ask_round(REC_ASK_NONE);
        CHECK(asked_starts == 2 && D.state == STARTING && !g_ask, "and started once it has");
        D.state = STOPPING; ask_round(REC_ASK_START); ask_round(REC_ASK_STOP); SETTLED(IDLE); ask_round(REC_ASK_NONE);
        CHECK(asked_starts == 2 && D.state == IDLE, "on, then off while it stops: no start");

        /* the recorder took a start and still says idle */
        D.start_slow = 1; ask_round(REC_ASK_START); ask_round(REC_ASK_START);
        CHECK(asked_starts == 3 && D.state == IDLE, "on twice before it shows: one start");
        ask_round(REC_ASK_STOP);
        CHECK(g_ask == REC_ASK_STOP, "off before it shows: kept");
        D.state = RECORDING; ask_round(REC_ASK_NONE);
        CHECK(D.state == STOPPING && !g_ask, "and stopped when it does");
        D.start_slow = 0; SETTLED(IDLE);

        /* the source has to be switched first */
        stream.type = SOURCE_WIRELESS;
        ask_round(REC_ASK_START);
        CHECK(asked_starts == 3 && g_ask == REC_ASK_START && !M.ready, "on with the source on wireless: held");
        CHECK(record_active() && !start_pending() && !record_runs(), "one asked for that waits is a recording to the power watch");
        g_ask_at -= (TG_RECORD_SETTLE_MS + 1) * 1000000LL;
        CHECK(!record_active(), "but not for good");
        ui.refuses = 1; ask_round(REC_ASK_START); ui.refuses = 0;
        CHECK(asked_starts == 3 && g_ask == REC_ASK_START && M.ready, "on again: still wanted, also when the UI takes nothing now");
        ask_round(REC_ASK_NONE);
        CHECK(asked_starts == 4 && D.state == STARTING, "then one start");
        SETTLED(IDLE); stream.type = SOURCE_WIRELESS;
        ask_round(REC_ASK_START); ask_round(REC_ASK_STOP); ask_round(REC_ASK_NONE);
        CHECK(M.ready && asked_starts == 4 && D.state == IDLE, "off meanwhile: no start");
        stream.type = SOURCE_WIRELESS; record_press(BY_QUICK_BAR, 0);
        CHECK(F_GET(M.until), "a press held for the source");
        ask_round(REC_ASK_STOP);
        CHECK(M.ready && asked_starts == 4 && D.state == IDLE, "off cancels it in the round that switches");
        stream.type = SOURCE_WIRELESS; record_press(BY_QUICK_BAR, 0); ask_round(REC_ASK_START);
        CHECK(asked_starts == 5 && D.state == STARTING && !g_ask, "on does not cancel it, nor start twice");
        SETTLED(IDLE); stream.type = SOURCE_WIRELESS;
        ask_round(REC_ASK_START); record_press(BY_QUICK_BAR, 0); record_press(BY_QUICK_BAR, 0); ask_round(REC_ASK_NONE); ask_round(REC_ASK_NONE);
        CHECK(M.ready && asked_starts == 5 && D.state == IDLE, "the pilot's presses are newer than an on that is held");

        /* one that comes while the one before is carried out */
        record_request(REC_ASK_START); record_step(1, NULL);
        g_meanwhile = asks_to_stop; ui_run();
        CHECK(asked_starts == 6 && g_ask == REC_ASK_STOP, "a newer one is not lost");
        ask_round(REC_ASK_NONE);
        CHECK(D.state == STOPPING && !g_ask, "and carried out next");
        SETTLED(IDLE);
        record_request(REC_ASK_START); record_step(1, NULL); record_request(REC_ASK_STOP); record_step(1, NULL);
        ui_run();
        CHECK(asked_starts == 6 && D.state == IDLE, "off before the UI took on: no start");

        /* analog off */
        D.state = STOPPING; ask_round(REC_ASK_START);
        record_step(1, NULL); fake_analog = 0; record_step(0, NULL); ui_run();
        SETTLED(IDLE); ask_round(REC_ASK_START); fake_analog = 1; ask_round(REC_ASK_NONE); ask_round(REC_ASK_NONE);
        CHECK(asked_starts == 6 && D.state == IDLE && !g_ask, "analog ends or is off: dropped, not kept for the next time");
        record_request(REC_ASK_START); record_step(0, NULL); ask_round(REC_ASK_NONE);
        CHECK(asked_starts == 6 && !g_ask, "also when the UI is analog already and the service does not run yet");
        ask_round(REC_ASK_START); D.state = RECORDING;
        record_request(REC_ASK_START); fake_analog = 0; record_step(0, NULL); ui_run();
        CHECK(D.state == STOPPING && asked_starts == 7, "analog ends: ours stops, whatever is asked");

        /* ---- Back pushed twice: the file, then a press on the UI thread ---- */
        char press[] = "/tmp/tg-press-XXXXXX";
        close(mkstemp(press));
        snprintf(g_press, sizeof g_press, "%s", press);
        fake_analog = 1; SETTLED(IDLE); record_step(1, NULL); asked_starts = 0;       /* the source is the panel */
        press_step(1);
        CHECK(!asked_starts && ui.fn && access(press, F_OK), "Back twice: taken, and left to the UI thread");
        ui_run();
        CHECK(asked_starts == 1 && g_auto == AUTO_OUT, "a press of the pilot's: a start");
        press_step(1);
        CHECK(!ui.fn, "once");
        D.state = RECORDING; put(press, ""); press_step(1); ui_run();
        CHECK(D.state == STOPPING, "again: a stop");
        SETTLED(IDLE); put(press, ""); press_step(0); press_step(1);
        CHECK(!ui.fn && access(press, F_OK), "analog off: dropped");

        /* ---- recording by itself ---- */
        static const char lock[] = "state=viewing\nlink=1\nvideo=1\nstandard=NTSC\n", weak[] = "state=viewing\nlink=0\nvideo=1\nstandard=NTSC\n",
                          none[] = "state=viewing\nlink=0\nvideo=0\nstandard=NTSC\n";
#define AFRESH() do { fake_analog = 1; SETTLED(IDLE); F_SET(g_ask, REC_ASK_NONE); g_gone = 0; record_auto(0, NULL); asked_starts = 0; } while (0)
        AFRESH(); record_auto(0, lock); record_step(1, lock); ui_run();
        CHECK(!asked_starts, "the setting off: nothing");
        auto_rounds(weak, 3);
        CHECK(!asked_starts, "a picture without a lock: not yet");
        auto_rounds(lock, 1);
        CHECK(asked_starts == 1 && g_auto == AUTO_OWN, "locked: a start");
        D.state = RECORDING; auto_rounds(lock, 3); auto_rounds(weak, 3 * AUTO_GONE); auto_rounds(none, AUTO_GONE - 1); auto_rounds(lock, 1);
        CHECK(D.state == RECORDING && asked_starts == 1, "a weak picture, or none for under 5 s: goes on");
        auto_rounds(none, AUTO_GONE - 1);
        CHECK(D.state == RECORDING, "the time starts anew");
        auto_rounds(none, 1);
        CHECK(D.state == STOPPING, "gone for 5 s: stopped");
        auto_rounds(lock, 1);
        CHECK(asked_starts == 1, "a lock while it stops: held");
        SETTLED(IDLE); auto_rounds(lock, 1);
        CHECK(asked_starts == 2, "and started once it has");

        D.state = RECORDING; record_press(BY_QUICK_BAR, 0); SETTLED(IDLE); auto_rounds(lock, 3); auto_rounds(weak, 3 * AUTO_GONE); auto_rounds(lock, 3);
        CHECK(asked_starts == 2 && D.state == IDLE, "stopped by the pilot: stays so with the picture there");
        auto_rounds(none, AUTO_GONE); auto_rounds(lock, 1);
        CHECK(asked_starts == 3, "until it has been gone");
        D.state = RECORDING; record_press(BY_QUICK_BAR, 0); SETTLED(IDLE); record_press(BY_QUICK_BAR, 0); D.state = RECORDING;
        auto_rounds(none, 2 * AUTO_GONE); auto_rounds(lock, 3); auto_rounds(none, 2 * AUTO_GONE);
        CHECK(D.state == RECORDING && asked_starts == 4, "one the pilot started is not stopped, nor after another lock");

        AFRESH(); auto_rounds(none, AUTO_GONE); record_press(BY_QUICK_BAR, 0); D.state = IDLE; auto_rounds(none, 1); auto_rounds(lock, 1);
        CHECK(asked_starts == 1 && g_auto == AUTO_OUT, "a press the recorder does not show yet is the pilot's too");
        AFRESH(); auto_rounds(lock, 1); D.state = RECORDING; record_request(REC_ASK_STOP); auto_rounds(lock, 1); SETTLED(IDLE); auto_rounds(lock, 3);
        CHECK(asked_starts == 1 && D.state == IDLE, "stopped by another mod: stays so");
        AFRESH(); auto_rounds(lock, 1); D.state = RECORDING; record_request(REC_ASK_START); auto_rounds(none, 2 * AUTO_GONE);
        CHECK(asked_starts == 1 && D.state == RECORDING, "another mod asks for the one that runs: not stopped any more");
        AFRESH(); auto_rounds(none, AUTO_GONE); stream.type = SOURCE_WIRELESS; record_press(BY_QUICK_BAR, 0);
        CHECK(F_GET(M.until) && !asked_starts, "a press held for the source");
        record_auto(1, none); record_auto(1, lock); record_step(1, lock); ui_run(); D.state = RECORDING; auto_rounds(none, 2 * AUTO_GONE);
        CHECK(asked_starts == 1 && D.state == RECORDING, "is the pilot's when the picture locks meanwhile: not stopped");
        AFRESH(); record_request(REC_ASK_START); auto_rounds(lock, 1); D.state = RECORDING; auto_rounds(none, 2 * AUTO_GONE);
        CHECK(asked_starts == 1 && D.state == RECORDING, "started by another mod: not stopped");

        AFRESH(); auto_rounds(lock, 1); D.state = RECORDING; D.stop_fails = -1; auto_rounds(none, AUTO_GONE + 2);
        CHECK(D.state == RECORDING && g_ask == REC_ASK_STOP, "a stop the recorder refuses: kept");
        auto_rounds(lock, 1); D.stop_fails = 0; auto_rounds(lock, 3);
        CHECK(D.state == RECORDING && !g_ask && g_auto == AUTO_OWN, "the picture back before it stopped: goes on, still its own");
        auto_rounds(none, AUTO_GONE);
        CHECK(D.state == STOPPING, "and stopped when that is gone");
        AFRESH(); auto_rounds(lock, 1); D.state = RECORDING; D.stop_fails = -1; auto_rounds(none, AUTO_GONE); D.stop_fails = 0;
        record_auto(0, none); record_step(1, none); ui_run();
        CHECK(D.state == RECORDING && !g_ask, "the setting off: its refused stop is not tried again");
        AFRESH(); D.state = STOPPING; auto_rounds(lock, 1); record_auto(0, lock); SETTLED(IDLE); record_step(1, lock); ui_run();
        CHECK(!asked_starts && !g_ask, "nor its held start");
        AFRESH(); D.state = STOPPING; record_request(REC_ASK_START); record_auto(0, lock); SETTLED(IDLE); record_step(1, lock); ui_run();
        CHECK(asked_starts == 1, "another mod's is");
        AFRESH(); { __typeof__(R.instance) had = R.instance; R.instance = NULL; auto_rounds(lock, 1); R.instance = had; }
        CHECK(!g_ask && g_auto == AUTO_READY, "no manager: hands off");
        AFRESH(); auto_rounds(lock, 1); D.state = RECORDING; auto_rounds(NULL, AUTO_GONE);
        CHECK(D.state == STOPPING, "no picture shown at all, as during a video of the Album: gone too");
        AFRESH(); auto_rounds(lock, 1); D.state = RECORDING; fake_analog = 0; record_auto(0, NULL); record_step(0, NULL); SETTLED(IDLE);
        fake_analog = 1; auto_rounds(lock, 1);
        CHECK(asked_starts == 2, "analog off and on: ready again");
        fake_analog = 0; record_auto(0, NULL); record_step(0, NULL);

        SETTLED(IDLE); fake_analog = 1; g_ours = 0;
        memset(&R, 0, sizeof R); memset(&M, 0, sizeof M); memset(&F, 0, sizeof F); memset(&stream, 0, sizeof stream); memset(&D, 0, sizeof D);
        g_source_note = saved; H = NULL;
    }

    /* ---- a recording's frame period: whole fields, from the frames and the time between the presses ---- */
    const double ntsc = 1001 / 60000.0;
    CHECK(fabs(record_period(466.727, 13982, ntsc) - 2 * ntsc) < 1e-12, "7 min 47 s: every second field (measured)");
    CHECK(fabs(record_period(7.584, 217, ntsc) - 2 * ntsc) < 1e-12, "8 s, the start's delay in it: still two");
    CHECK(fabs(record_period(20.4, 1020, 1 / 50.0) - 1 / 50.0) < 1e-12, "PAL, every field");
    CHECK(fabs(record_period(60.3, 3597, ntsc) - ntsc) < 1e-12, "a minute of every field");
    CHECK(fabs(record_period(60.3, 3560, ntsc) - ntsc) < 1e-12 && record_period(60.3, 3400, ntsc) == 0, "some lost: still every field; many: left as it is");
    CHECK(fabs(record_period(144.190, 8572, ntsc) - ntsc) < 1e-12 && fabs(record_period(175.408, 10440, ntsc) - ntsc) < 1e-12 &&
          fabs(record_period(97.865, 5793, ntsc) - ntsc) < 1e-12, "Goggles N3: 1.2 s of delay (measured)");
    CHECK(fabs(record_period(129.630, 7829, ntsc) - ntsc) < 1e-12, "Goggles 3: a second more of frames than of time (measured)");
    CHECK(fabs(record_period(3600, 215345, ntsc) - ntsc) < 1e-12, "an hour on the N3, 0.17 % of the frames lost: every field");
    CHECK(fabs(record_period(150 * ntsc + 1.75, 150, ntsc) - ntsc) < 1e-12, "the shortest, the longest delay: every field");
    CHECK(fabs(record_period(300 * ntsc, 150, ntsc) - 2 * ntsc) < 1e-12, "the shortest, no delay: every second field");
    CHECK(record_period(100 * ntsc * 10 - 0.6, 1000, ntsc) == 0, "more frames than fields: no delay does that");
    CHECK(record_period(4.5, 135, ntsc) == 0, "too short to tell");
    CHECK(record_period(100, 2400, ntsc) == 0, "2.5 fields a frame: no whole number");
    CHECK(record_period(100, 1000, ntsc) == 0, "6 fields a frame: not a rate of ours");
    CHECK(record_period(300, 8090, ntsc) == 0, "a tenth of the frames lost: left as DJI stamped them");
    CHECK(record_period(100, 3000, 0) == 0 && record_period(0, 3000, ntsc) == 0, "nothing known");

    /* ---- which files are this recording's: after the last one before it, or written since it began ---- */
    {
        char root[] = "/tmp/rec-XXXXXX", dir[128], f[192], paths[REC_FILES_MAX][560], names[REC_FILES_MAX][64];
        CHECK(mkdtemp(root) != NULL, "a DCIM");
        snprintf(dir, sizeof dir, "%s/100MEDIA", root); mkdir(dir, 0700);
        const time_t start = time(NULL);
        const char *files[] = { "DJI_0001.MOV", "DJI_0002.MOV", "DJI_0003.MOV", "notes.txt" };
        for (int i = 0; i < 4; i++) {
            snprintf(f, sizeof f, "%s/%s", dir, files[i]);
            FILE *o = fopen(f, "w"); if (o) fclose(o);
            struct timespec ts[2] = { { start - (i ? 0 : 60), 0 }, { start - (i ? 0 : 60), 0 } };   /* 0001: a minute old */
            utimensat(AT_FDCWD, f, ts, 0);
        }
        g_dcim = root; g_last[0] = 0;
        int n = ours(paths, names, start);
        CHECK(n == 2 && strstr(names[0] + strlen(names[0]) - 12, "DJI_000") && strcmp(names[0], names[1]), "the two written since, not the old one or other files");
        snprintf(g_last, sizeof g_last, "100MEDIA/DJI_0002.MOV");    /* 0002 retimed just now: its mtime is new again */
        n = ours(paths, names, start);
        CHECK(n == 1 && !strcmp(names[0], "100MEDIA/DJI_0003.MOV"), "a quick second recording: only its own file");
        /* goggles whose clock went back when they were switched on: the files of before are newer than the recording's */
        g_last[0] = 0; D.state = IDLE; F_SET(F.pending, 0); F_SET(F.armed, 0);
        newest_step(D.manager, 1);
        CHECK(!strcmp(g_last, "100MEDIA/DJI_0003.MOV"), "the last file before a recording");
        snprintf(f, sizeof f, "%s/DJI_0004.MOV", dir);
        FILE *mine = fopen(f, "w"); if (mine) fclose(mine);
        const struct timespec back[2] = { { start - 1600, 0 }, { start - 1600, 0 } };
        utimensat(AT_FDCWD, f, back, 0);
        n = ours(paths, names, start - 1610);
        CHECK(n == 1 && !strcmp(names[0], "100MEDIA/DJI_0004.MOV"), "only the recording's own file, whatever the others' times");
        F_SET(F.armed, 1); newest_step(D.manager, 1);
        CHECK(!strcmp(g_last, "100MEDIA/DJI_0003.MOV"), "not looked for while its times are still to be put right");
        F_SET(F.armed, 0); F_SET(F.pending, 1); newest_step(D.manager, 1);
        CHECK(!strcmp(g_last, "100MEDIA/DJI_0003.MOV"), "nor while one starts");
        F_SET(F.pending, 0); newest_step(D.manager, 1);
        CHECK(!strcmp(g_last, "100MEDIA/DJI_0004.MOV"), "and at once when all is quiet");
        g_last[0] = 0;
        for (int i = 4; i <= 4 + REC_FILES_MAX; i++) {
            snprintf(f, sizeof f, "%s/DJI_%04d.MOV", dir, i);
            FILE *o = fopen(f, "w"); if (o) fclose(o);
        }
        CHECK(ours(paths, names, start) == -1, "more files than we take: none");
        char cmd[160]; snprintf(cmd, sizeof cmd, "rm -rf %s", root);
        CHECK(system(cmd) == 0, "cleaned up");
        g_dcim = TG_RECORD_DCIM; g_last[0] = 0;
    }

    /* ---- the recorder's frame rate: 59.94 while analog is on with NTSC, DJI's otherwise ---- */
    {
        const uint32_t dn = DJI50, dd = 65536, pn = TG_RECORD_PAL_FPS_NUM, pd = TG_RECORD_PAL_FPS_DEN, nn = TG_RECORD_NTSC_FPS_NUM, nd = TG_RECORD_NTSC_FPS_DEN;
        uint32_t n = 0, d = 0;
        const int N = RECORD_NTSC, P = RECORD_PAL;
        CHECK(record_rate(1, N, 1, 1, dn, dd, &n, &d) == 1 && n == nn && d == nd, "a start with NTSC: the grid of 59.94");
        CHECK(record_rate(1, N, 1, 1, nn, nd, &n, &d) == 0, "already so: no call");
        CHECK(record_rate(1, P, 1, 1, dn, dd, &n, &d) == 0, "a start with PAL: 50 fits");
        CHECK(record_rate(1, P, 1, 1, DJI60, dd, &n, &d) == 1 && n == pn && d == pd, "a start with PAL, DJI's at 60: 50");
        CHECK(record_rate(1, P, 1, 1, 50, 1, &n, &d) == 0, "50 in other words");
        CHECK(record_rate(0, 0, 1, 0, pn, pd, &n, &d) == 1 && n == DJI60 && record_rate(0, 0, 1, 1, pn, pd, &n, &d) == 0, "our 50 goes back too, not for a start pending");
        CHECK(record_rate(1, P, 1, 1, nn, nd, &n, &d) == 1 && n == pn && d == pd, "a start with PAL after NTSC: 50");
        CHECK(record_rate(1, 0, 1, 1, dn, dd, &n, &d) == 0 && record_rate(1, 0, 1, 1, nn, nd, &n, &d) == 0,
              "a start with the standard not known (picture paused): as it is");
        CHECK(record_rate(0, N, 1, 0, nn, nd, &n, &d) == 1 && n == DJI60 && d == dd,
              "idle with no start pending: DJI's back, analog on or not (also what a crash left)");
        CHECK(record_rate(0, N, 1, 0, dn, dd, &n, &d) == 0, "DJI's own 50 is not taken for ours");
        CHECK(record_rate(0, N, 1, 1, nn, nd, &n, &d) == 0, "a start pending: kept for it");
        CHECK(record_rate(0, 0, 0, 0, nn, nd, &n, &d) == 0, "not while starting, recording or stopping");
        CHECK(record_rate(1, N, 1, 1, 0, 0, &n, &d) == 0 && record_rate(0, 0, 1, 0, 0, 0, &n, &d) == 0, "a rate not read");
    }

    /* ---- a recording of ours takes every field: from before its start until the recorder is idle again ---- */
    {
        const tg_host host = { .log = count_log };
        const char *ntsc_on = "state=viewing\nstandard=NTSC\n", *pal_on = "state=viewing\nstandard=PAL\n";
        H = &host;
        R.get = rec_get; R.start = rec_start; R.stop = rec_stop; R.state = rec_get_state; R.instance = &D.instance;
        P.get = rec_get_param; P.set = rec_set_param;
        *(void **)(D.manager + RM_HANDLE) = D.manager;
        D.instance = D.manager; D.state = IDLE; D.num = DJI60; D.den = 65536;

        /* the first rounds come before record_start */
        g_full = 1; D.gives_back = 0;
        H = NULL; D.full = 1; D.full_result = CAPTURE_UNKNOWN;
        record_step(0, NULL);
        CHECK(D.gives_back == 1 && !g_full, "code we do not know, and no log yet: left alone");
        H = &host; g_full = 1; D.full_result = 0; D.gives_back = 0;
        record_step(0, NULL);
        CHECK(!D.full && D.gives_back == 1, "left over from a session that ended while recording: given back, analog or not");
        record_step(1, ntsc_on); record_step(1, ntsc_on);
        CHECK(D.gives_back == 1, "and not asked again");

        CHECK(record_press(BY_QUICK_BAR, 0) == 1 && D.full_at_start && is_ntsc(D.num, D.den), "NTSC: every field and 59.94 before the start");
        record_step(1, ntsc_on);
        D.state = RECORDING; record_step(1, ntsc_on);
        CHECK(D.full, "kept while recording");
        record_press(BY_QUICK_BAR, 0); record_step(1, ntsc_on);
        CHECK(D.full, "kept while stopping");
        D.state = IDLE; record_step(1, ntsc_on);
        CHECK(!D.full && D.num == DJI60, "idle: both given back");

        D.start_slow = 1; record_press(BY_QUICK_BAR, 0);
        record_step(1, ntsc_on); record_step(1, ntsc_on);
        CHECK(D.state == IDLE && D.full && is_ntsc(D.num, D.den), "the recorder is still idle after the press: both kept");
        D.start_slow = 0; D.state = RECORDING; record_step(1, ntsc_on);
        D.state = IDLE; record_step(1, ntsc_on);
        CHECK(!D.full && D.num == DJI60, "and given back after");

        record_step(1, pal_on); record_press(BY_QUICK_BAR, 0);
        CHECK(D.full_at_start && D.num == TG_RECORD_PAL_FPS_NUM && D.den == TG_RECORD_PAL_FPS_DEN, "PAL: every field on a grid of 50, DJI's was 60");
        record_step(1, pal_on); D.state = RECORDING; record_step(1, pal_on);
        CHECK(D.full && D.num == TG_RECORD_PAL_FPS_NUM, "kept while recording");
        record_step(0, NULL);
        CHECK(D.state == STOPPING && !D.full, "analog ends: the recording stops, the capture is DJI's at once");
        D.state = IDLE; record_step(0, NULL);
        CHECK(D.num == DJI60, "and the rate, its 60 and not our 50");

        record_step(1, ntsc_on);
        D.num = DJI50; D.den = 65536;   /* another O4 stream meanwhile */
        record_press(BY_QUICK_BAR, 0); record_step(1, ntsc_on); D.state = IDLE; record_step(1, ntsc_on);
        CHECK(D.num == DJI50, "DJI's rate is read again at each start");

        record_step(1, ntsc_on); D.set_fails = 1; record_press(BY_QUICK_BAR, 0);
        CHECK(D.state == STARTING && !D.full_at_start, "the rate does not change: recorded, every second field");
        D.set_fails = 0; record_step(1, ntsc_on); D.state = IDLE; record_step(1, ntsc_on);

        record_step(1, "state=paused\n"); record_press(BY_QUICK_BAR, 0);
        CHECK(D.state == STARTING && !D.full_at_start, "the standard not known: every second field");
        record_step(1, ntsc_on); D.state = IDLE; record_step(1, ntsc_on);

        record_press(BY_QUICK_BAR, 0); record_step(1, ntsc_on); record_press(BY_QUICK_BAR, 0);
        g_meanwhile = stops_and_is_pressed; record_step(1, ntsc_on);    /* the worker saw STOPPING, then came a new start */
        CHECK(D.full && is_ntsc(D.num, D.den) && F_GET(F.pending), "a start while the worker looks at the stop before it keeps every field and its rate");
        D.start_slow = 0; D.state = RECORDING; record_step(1, ntsc_on); D.state = IDLE; record_step(1, ntsc_on);
        CHECK(!D.full && !F_GET(F.pending), "and gives them back after");

        F_SET(F.armed, 0); record_press(BY_QUICK_BAR, 0); D.state = RECORDING; record_step(1, ntsc_on);
        g_meanwhile = is_stopped; retime_step(D.manager);       /* the stop came while the worker looked */
        CHECK(F_GET(F.armed) && F_GET(F.t1), "a stop while the worker looks is no new recording");
        D.state = RECORDING; retime_step(D.manager);
        CHECK(F_GET(F.armed), "nor is a recorder that still says so after it");
        F_SET(F.t1, F_GET(F.t1) - 2000000000LL); retime_step(D.manager);
        CHECK(!F_GET(F.armed), "but one of DJI's own is, which began after it: its file is not ours to change");
        F_SET(F.t1, 0); F_SET(F.armed, 1); D.state = RECORDING; record_press(BY_QUICK_BAR, 0);
        D.state = IDLE; record_press(BY_QUICK_BAR, 0); D.state = RECORDING; retime_step(D.manager);
        CHECK(!F_GET(F.armed), "a new one before the files got their times: left as they are");
        D.state = IDLE; record_step(1, ntsc_on); record_step(1, ntsc_on);

        D.start_fails = -1; record_press(BY_QUICK_BAR, 0);
        record_step(1, ntsc_on);
        CHECK(D.full && F_GET(F.pending), "a failure cannot release the preceding start while it is settling");
        D.state = RECORDING; record_step(1, ntsc_on); D.state = IDLE; record_step(1, ntsc_on);
        record_press(BY_QUICK_BAR, 0);
        CHECK(D.full, "a start that fails");
        record_step(1, ntsc_on);
        CHECK(!D.full, "is given back at once");
        D.start_fails = 0;

        D.full_result = CAPTURE_UNKNOWN; record_press(BY_QUICK_BAR, 0);
        CHECK(D.state == STARTING, "code we do not know: recorded all the same");
        record_step(1, ntsc_on); D.state = IDLE; D.gives_back = 0; record_step(1, ntsc_on); record_step(1, ntsc_on);
        CHECK(D.gives_back == 1, "and nothing to give back");

        D.full_result = CAPTURE_OK; record_press(BY_QUICK_BAR, 0); record_step(1, ntsc_on);
        D.state = IDLE; D.full_result = CAPTURE_LATER; record_step(1, ntsc_on);
        D.full_result = CAPTURE_OK;
        for (int i = 0; i <= RATE_PAUSE; i++) record_step(1, ntsc_on);
        CHECK(!D.full, "not possible at once: tried again");
        g_full = 1; g_full_pause = RATE_PAUSE; record_press(BY_QUICK_BAR, 0); record_step(1, ntsc_on); D.state = IDLE; record_step(1, ntsc_on);
        CHECK(!D.full, "a new start does not wait for an old try");

        /* ---- a session that ends while recording: the next one knows DJI's rate ---- */
        char note[] = "/tmp/tg-rate-XXXXXX";
        const int fd = mkstemp(note);
        CHECK(fd >= 0, "a file"); close(fd); unlink(note);
        g_note = note;
#define NEW_SESSION() do { memset(&P, 0, sizeof P); P.get = rec_get_param; P.set = rec_set_param; F_SET(F.pending, 0); D.state = IDLE; } while (0)
        NEW_SESSION(); D.num = DJI48; D.den = 65536; record_press(BY_QUICK_BAR, 0);
        CHECK(is_ntsc(D.num, D.den) && !access(note, F_OK), "DJI's rate is written down while ours is set");
        NEW_SESSION(); record_step(0, NULL);
        CHECK(D.num == DJI48 && access(note, F_OK), "the next session gives back DJI's 48, and the note goes");

        NEW_SESSION(); D.num = DJI60; record_step(1, pal_on); record_press(BY_QUICK_BAR, 0);
        NEW_SESSION(); record_step(0, NULL);
        CHECK(D.num == DJI60 && access(note, F_OK), "PAL too");

        NEW_SESSION(); D.num = DJI60; record_step(1, pal_on); record_press(BY_QUICK_BAR, 0); unlink(note);
        NEW_SESSION(); record_step(0, NULL);
        CHECK(D.num == DJI60 && D.den == 65536, "our 50 without a note: known as ours, 60");

        g_note = "/nonexistent/recorder.rate";
        NEW_SESSION(); D.num = DJI48; g_warned = 0; record_step(1, pal_on); record_press(BY_QUICK_BAR, 0);
        CHECK(D.full_at_start && g_warned, "the note cannot be written: said, and recorded all the same");
        record_step(1, pal_on); D.state = RECORDING; record_step(1, pal_on); D.state = IDLE; record_step(1, pal_on);
        CHECK(D.num == DJI48 && D.den == 65536, "this session still gives DJI's back");
        g_note = note;

        NEW_SESSION(); record_step(1, ntsc_on); record_press(BY_QUICK_BAR, 0);
        NEW_SESSION(); D.num = DJI48; D.den = 65536; record_step(0, NULL);
        CHECK(D.num == DJI48 && access(note, F_OK), "DJI set its own meanwhile: that one stays");

        NEW_SESSION(); D.num = DJI48; record_step(1, ntsc_on); record_press(BY_QUICK_BAR, 0);
        FILE *nf = fopen(note, "w"); fputs("3145728 65536 another-boot\n", nf); fclose(nf);
        NEW_SESSION(); record_step(0, NULL);
        CHECK(D.num == DJI60, "a note of another boot does not count: 60");

        NEW_SESSION(); D.num = DJI48; record_step(1, ntsc_on); record_press(BY_QUICK_BAR, 0);
        record_step(1, ntsc_on); D.state = RECORDING; record_step(1, ntsc_on);
        D.num = DJI50; D.den = 65536;   /* an O4 stream came before ours was over */
        D.state = IDLE; record_step(1, ntsc_on); record_step(1, ntsc_on);
        CHECK(D.num == DJI50 && access(note, F_OK), "DJI's 50 set during our recording is not overwritten");

        NEW_SESSION(); D.num = DJI60; record_step(1, pal_on); record_press(BY_QUICK_BAR, 0);
        record_step(1, pal_on); D.state = RECORDING; record_step(1, pal_on);
        D.num = DJI50; D.den = 65536;
        D.state = IDLE; record_step(1, pal_on); record_step(1, pal_on);
        CHECK(D.num == DJI50 && D.den == 65536 && access(note, F_OK), "nor with PAL, where ours is 50 too");
        unlink(note);
        memset(&R, 0, sizeof R); memset(&P, 0, sizeof P); F_SET(F.armed, 0);
    }

    /* ---- what the message box says ---- */
    char msg[STOCK_UI_MESSAGE];
    test_no_signal("state=viewing\nvideo=0\nchannel=R6\nfreq_mhz=5843\n", msg, sizeof msg);
    CHECK(!strcmp(msg, "No video signal on R6 (5843 MHz). Check the video transmitter or select another channel in "
#if TG_TUNE_LAYOUT == 2
                 "tinkerglass > Mods > Analog FPV"), "no signal: says where");
#else
                 "More > tinkerglass > Mods > Analog FPV"), "no signal: says where");
#endif
    test_no_signal("state=viewing\nvideo=1\nchannel=R6\nfreq_mhz=5843\n", msg, sizeof msg);
    CHECK(!msg[0], "a picture: says nothing");
    test_no_signal("state=paused\nvideo=0\n", msg, sizeof msg);
    CHECK(!msg[0], "the list is open: says nothing");
    test_no_signal("state=starting\n", msg, sizeof msg);
    CHECK(!msg[0], "starting: says nothing");

    /* ---- Home's status ---- */
    char home[TG_HOME_STATUS_MAX];
    const char *tuned = "mode=1\nlocked=1\nband=R\nchannel=4\nfreq_mhz=5806\n";
    /* analog that was on last takes the radio once the UI has its aircraft type, or after TYPE_WAIT_S without one */
    CHECK(!test_resume_due(0, 0) && test_resume_due(0, 1), "it waits for the UI's aircraft type, and goes as soon as it is there");
    CHECK(!test_resume_due(TYPE_WAIT_S * 1000 / POLL_MS - 1, 0) && test_resume_due(TYPE_WAIT_S * 1000 / POLL_MS, 0), "without one it goes all the same, after TYPE_WAIT_S");
    CHECK(!stock_ui_type_ready(0, 0, 0) && !stock_ui_type_ready(0, 1, 1), "while the UI's symbols are still looked up the type is not there yet");
    CHECK(stock_ui_type_ready(1, 0, 0) && !stock_ui_type_ready(1, 1, 0) && stock_ui_type_ready(1, 1, 1), "once looked up: there where this UI cannot tell, else when the UI has it");
    CHECK(test_home(home, sizeof home, "", "", 0, 0, 0, 0) > 0 &&
          !strcmp(home, "pid=7\nstart=9\ntone=grey\nvalue=Off\ndetail=No channel yet\nshort=Off\npill=picture grey -\n"), "off, nothing remembered");
    test_home(home, sizeof home, "mode=0\nlocked=1\nband=R\nchannel=4\nfreq_mhz=5806\n", "", 0, 0, 0, 0);
    CHECK(strstr(home, "tone=grey\nvalue=Off\ndetail=R5  \xc2\xb7  5806 MHz\n"), "off: the remembered channel");
    test_home(home, sizeof home, tuned, "", 0, 0, 1, 0);
    CHECK(strstr(home, "detail=O4 armed\n"), "off while an O4 aircraft is armed");
    test_home(home, sizeof home, tuned, "", 0, 1, 0, 0);
    CHECK(strstr(home, "tone=amber\nvalue=Starting\xe2\x80\xa6\n"), "analog was on last: starting until the service runs");
    test_home(home, sizeof home, tuned, "state=starting\nlink=0\n", 1, 0, 0, 0);
    CHECK(strstr(home, "tone=amber\nvalue=Starting\xe2\x80\xa6\n") && strstr(home, "pill=picture amber -\n"), "the service starts the radio");
    test_home(home, sizeof home, "scan_bands=1\n", "state=searching\nlink=0\n", 1, 0, 0, 0);
    CHECK(strstr(home, "value=Searching\ndetail=Common bands\n"), "a search");
    test_home(home, sizeof home, "", "state=searched\nlink=0\n", 1, 0, 0, 0);
    CHECK(strstr(home, "tone=blue\nvalue=Pick a channel\n"), "searched: waits for a pick");
    test_home(home, sizeof home, tuned, "state=paused\nlink=0\n", 1, 0, 0, 0);
    CHECK(strstr(home, "tone=blue\nvalue=R5  \xc2\xb7  5806 MHz\ndetail=Paused\n"), "the list is open");
    test_home(home, sizeof home, tuned, "state=viewing\nlink=1\nvideo=1\nsignal_db=-62\nchannel=B3\nfreq_mhz=5771\nstandard=NTSC\n", 1, 0, 0, 0);
    CHECK(strstr(home, "tone=green\nvalue=B3  \xc2\xb7  5771 MHz\ndetail=NTSC  \xc2\xb7  -62 dB\nshort=B3\npill=picture green -\n"), "a picture: what is tuned, not what is remembered");
    test_home(home, sizeof home, tuned, "state=viewing\nlink=0\nvideo=0\nchannel=R5\nfreq_mhz=5806\n", 1, 0, 0, 0);
    CHECK(strstr(home, "tone=amber\nvalue=R5  \xc2\xb7  5806 MHz\ndetail=No video\n"), "no video");
    test_home(home, sizeof home, tuned, "state=audience\nlink=0\n", 1, 0, 0, 0);
    CHECK(strstr(home, "tone=blue\nvalue=Audience\ndetail=Several channels\nshort=Audience\npill=picture blue -\n"), "the audience has the radio");
    test_home(home, sizeof home, tuned, "state=parked\nlink=0\nvideo=0\nchannel=R5\nfreq_mhz=5806\n", 1, 0, 0, 0);
    CHECK(strstr(home, "tone=blue\nvalue=Radio parked\ndetail=R5  \xc2\xb7  5806 MHz\nshort=Parked\npill=picture blue -\n"), "parked: the channel it comes back to");
    test_home(home, sizeof home, tuned, "state=parked\nlink=0\n", 0, 0, 0, 0);
    CHECK(strstr(home, "tone=grey\nvalue=Off\n"), "a parked status left by a service that is gone: off");
    CHECK(test_works("state=parked\nlink=0\n"), "a park is a service that works");
    test_home(home, sizeof home, tuned, "state=digital\nlink=0\n", 1, 0, 0, 0);
    CHECK(strstr(home, "value=Stopping\xe2\x80\xa6\n"), "the service on its way out");
    test_home(home, sizeof home, tuned, "", 0, 0, 0, 1);
    CHECK(strstr(home, "tone=red\nvalue=Failed\ndetail=Back to O4\n"), "the service gave up");

    if (fails) { printf("%d FAILURE(S)\n", fails); return 1; }
    printf("entry_test: OK (freshness + armed + the entry table + tune)\n");
    return 0;
}
