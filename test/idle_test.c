// SPDX-License-Identifier: AGPL-3.0-or-later
/* idle_test: synthetic traces through the detector, 100 Hz attitude and a 250 ms tick, as on the goggles.
 * Noise figures are the hub's head attitude measured on Goggles 3: yaw noise 0.001 degree rms over 1 s, pitch and roll
 * within 0.12 degree over 5 minutes, yaw creep up to 0.43 deg/s. */
#include "../idle.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define PI 3.14159265358979
#define HZ 100
#define TICK_SAMPLES 25         /* 250 ms */
#define NEAR(a, b, tol) (fabs((a) - (b)) <= (tol))

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint64_t g_rng = 0x9e3779b97f4a7c15ULL;
static double urand(void)
{
    g_rng = (g_rng * 6364136223846793005ULL) + 1442695040888963407ULL;
    return ((double)(g_rng >> 11U) + 0.5) / 9007199254740992.0;
}
static double gauss(void) { return sqrt(-2 * log(urand())) * cos(2 * PI * urand()); }

typedef struct { double yaw, pitch, roll; } ypr;

static idle_quat to_quat(const ypr *a)
{
    const double r = PI / 180 / 2;
    const double cy = cos(a->yaw * r);
    const double sy = sin(a->yaw * r);
    const double cp = cos(a->pitch * r);
    const double sp = sin(a->pitch * r);
    const double cr = cos(a->roll * r);
    const double sr = sin(a->roll * r);
    return (idle_quat){ .w = (float)((cr * cp * cy) + (sr * sp * sy)), .x = (float)((sr * cp * cy) - (cr * sp * sy)),
                        .y = (float)((cr * sp * cy) + (sr * cp * sy)), .z = (float)((cr * cp * sy) - (sr * sp * cy)) };
}

enum head_kind { H_NONE, H_DESK, H_DESK_CREEP, H_DESK_FAST_CREEP, H_WORN_CALM, H_WORN_FROZEN, H_MOVING, H_DESK_HALF_RATE };

/* The attitude at t seconds; 0: no sample at this step */
static int head(enum head_kind kind, ypr *a, double t)
{
    a->yaw = 30 + (0.001 * gauss());
    a->pitch = -5 + (0.05 * sin(2 * PI * t / 300)) + (0.001 * gauss());
    a->roll = 1 + (0.05 * cos(2 * PI * t / 300)) + (0.001 * gauss());
    switch (kind) {
    case H_NONE: return 0;
    case H_DESK: return 1;
    case H_DESK_HALF_RATE: return llround(t * HZ) % 2 == 0;
    case H_DESK_CREEP: a->yaw += 0.43 * t; return 1;
    case H_DESK_FAST_CREEP: a->yaw += 1.2 * t; return 1;      /* 2.4 degrees a window: over creep_max, under move_deg */
    case H_WORN_FROZEN: return 1;           /* the worst case: a tracker that holds a living head as still as a desk */
    case H_WORN_CALM:
        /* breathing, sway and the pulse (in-ear BCG peaks at 0.03 deg/s, arXiv 2501.06744) */
        a->pitch += (0.3 * sin(2 * PI * 0.25 * t)) + (0.005 * sin(2 * PI * 1.2 * t));
        a->roll += 0.2 * sin((2 * PI * 0.1 * t) + 1);
        a->yaw += 0.4 * sin(2 * PI * 0.07 * t);
        return 1;
    case H_MOVING:
        a->yaw += 20 * sin(2 * PI * 0.2 * t);
        a->pitch += 5 * sin(2 * PI * 0.13 * t);
        return 1;
    default: return 0;
    }
}

typedef struct {
    enum head_kind head;
    int prox;                       /* constant */
    int prox_flap_away_s;           /* > 0: away this long, then near prox_flap_near_s, again and again */
    int prox_flap_near_s;
    double lock_from;               /* seconds */
    double lock_to;                 /* 0: never locked */
    int flying;
    int recording;
    int hold;
    double recording_to, hold_to;   /* > 0: recording, or a hold, until then */
    double key_at[4];
    double head_switch_at;          /* > 0: then head2 */
    double prox_near_at;            /* > 0: proximity near from then on */
    double prox_away_from;          /* > 0: proximity away from then until prox_away_to, near before and after */
    double prox_away_to;
    int64_t t0_ms;                  /* the detector's clock at the start: the goggles have been up that long */
    double gap_from, gap_to;        /* no attitude samples between these */
    double lock_at;                 /* > 0: locked from then on */
    double flying_at;               /* > 0: flying from then on */
    enum head_kind head2;
    idle_params p;
} scene;

typedef struct {
    double first[IDLE_STATES];                /* first time in each state, -1 never */
    int max_state;
    int end_state;
    int woke_by_key;
    double active_after_lock;       /* seconds from lock_from to ACTIVE, -1 never */
    int prev;                       /* the state of the tick before */
    int warn_from, deep_from;       /* the state before the first WARN and the first DEEP, -1 never */
    unsigned cancelled, expired, hooks;
    const char *why;
} result;

static int g_steps_skipped;         /* over every run: WARN not from IDLE, DEEP not from WARN */
static void on_expired(void *ctx) { ((result *)ctx)->hooks++; }

static void feed_imu(idle_t *d, const scene *s, long i)
{
    const double t = (double)i / HZ;
    enum head_kind kind = s->head;
    if (s->head_switch_at > 0 && t >= s->head_switch_at) {
        kind = s->head2;
    }
    ypr a;
    if (!head(kind, &a, t) || (t >= s->gap_from && t < s->gap_to)) {
        return;
    }
    const idle_sample smp = { .t_ms = s->t0_ms + ((int64_t)i * (1000 / HZ)), .q = to_quat(&a) };
    idle_imu(d, &smp);
}

static idle_inputs inputs(const scene *s, long i)
{
    const double t = (double)i / HZ;
    idle_inputs in = { .now_ms = s->t0_ms + ((int64_t)i * (1000 / HZ)), .prox = s->prox, .flying = s->flying, .recording = s->recording,
                       .hold = s->hold };
    in.locked = (s->lock_to > 0 && t >= s->lock_from && t < s->lock_to) || (s->lock_at > 0 && t >= s->lock_at);
    in.flying = s->flying || (s->flying_at > 0 && t >= s->flying_at);
    in.recording = s->recording || t < s->recording_to;
    in.hold = s->hold || t < s->hold_to;
    if (s->prox_near_at > 0 && t >= s->prox_near_at) {
        in.prox = IDLE_PROX_NEAR;
        return in;
    }
    if (s->prox_away_from > 0) {
        in.prox = IDLE_PROX_NEAR;
        if (t >= s->prox_away_from && t < s->prox_away_to) {
            in.prox = IDLE_PROX_AWAY;
        }
        return in;
    }
    if (s->prox_flap_away_s <= 0) {
        return in;
    }
    const long per = s->prox_flap_away_s + s->prox_flap_near_s;
    in.prox = IDLE_PROX_NEAR;
    if ((long)t % per < s->prox_flap_away_s) {
        in.prox = IDLE_PROX_AWAY;
    }
    return in;
}

static void record_tick(result *r, const scene *s, const idle_inputs *in, int st)
{
    const double t = (double)(in->now_ms - s->t0_ms) / 1000;
    if (r->first[st] < 0) {
        r->first[st] = t;
    }
    if (st > r->max_state) {
        r->max_state = st;
    }
    if (in->locked && st == IDLE_ACTIVE && r->active_after_lock < 0) {
        r->active_after_lock = t - s->lock_from;
    }
    if (r->prev == IDLE_WARN && st == IDLE_DEEP) {
        r->expired++;
    }
    if (r->prev == IDLE_WARN && st < IDLE_WARN) {
        r->cancelled++;
    }
    if (st == IDLE_WARN && r->prev != IDLE_WARN) {
        g_steps_skipped += r->prev != IDLE_IDLE;
        if (r->warn_from < 0) {
            r->warn_from = r->prev;
        }
    }
    if (st == IDLE_DEEP && r->prev != IDLE_DEEP) {
        g_steps_skipped += r->prev != IDLE_WARN;
        if (r->deep_from < 0) {
            r->deep_from = r->prev;
        }
    }
    r->prev = st;
}

static result run(const scene *s, double seconds)
{
    idle_t d;
    result r = { .first = { -1, -1, -1, -1, -1 }, .max_state = IDLE_ACTIVE, .active_after_lock = -1, .warn_from = -1, .deep_from = -1 };
    idle_init(&d, &s->p, s->t0_ms);
    d.expired = on_expired;
    d.ctx = &r;
    const long steps = lround(seconds * HZ);
    for (long i = 0; i <= steps; i++) {
        feed_imu(&d, s, i);
        for (int k = 0; k < 4; k++) {
            if (s->key_at[k] > 0 && i == lround(s->key_at[k] * HZ)) {
                r.woke_by_key |= idle_key(&d, s->t0_ms + ((int64_t)i * (1000 / HZ)));
            }
        }
        if (i % TICK_SAMPLES) {
            continue;
        }
        const idle_inputs in = inputs(s, i);
        record_tick(&r, s, &in, idle_tick(&d, &in));
    }
    r.end_state = d.state;
    r.why = d.why;
    return r;
}

static scene base(void) { return (scene){ .p = IDLE_PARAMS_DEFAULT }; }

static void desk_still(void)
{
    scene s = base();
    s.head = H_DESK;
    s.prox = IDLE_PROX_AWAY;
    result r = run(&s, 900);
    CHECK(NEAR(r.first[IDLE_STILL], 60, 0.3), "desk: STILL at 60 s, got %.2f", r.first[IDLE_STILL]);
    CHECK(NEAR(r.first[IDLE_IDLE], 120, 0.3), "desk: IDLE at 120 s, got %.2f", r.first[IDLE_IDLE]);
    CHECK(NEAR(r.first[IDLE_DEEP], 660, 0.3), "desk: DEEP at 660 s (after a 60 s WARN), got %.2f", r.first[IDLE_DEEP]);

    s.head = H_DESK_CREEP;
    r = run(&s, 900);
    CHECK(NEAR(r.first[IDLE_DEEP], 660, 0.3), "desk with 0.43 deg/s yaw creep: DEEP at 660 s, got %.2f", r.first[IDLE_DEEP]);

    s.head = H_DESK;
    s.prox = IDLE_PROX_UNKNOWN;
    r = run(&s, 900);
    CHECK(NEAR(r.first[IDLE_IDLE], 120, 0.3) && NEAR(r.first[IDLE_DEEP], 660, 0.3),
          "desk, proximity unknown: the IMU alone allows IDLE and DEEP, got %.2f %.2f", r.first[IDLE_IDLE], r.first[IDLE_DEEP]);

    s.prox = IDLE_PROX_NEAR;
    r = run(&s, 1800);
    CHECK(r.max_state == IDLE_STILL, "desk, proximity near (face down): never below STILL, got %s", IDLE_STATE_NAME[r.max_state]);

    s.prox = IDLE_PROX_UNKNOWN;
    s.head = H_DESK_HALF_RATE;
    r = run(&s, 1800);
    CHECK(r.max_state == IDLE_STILL, "a 50 Hz stream proves no desk: never below STILL, got %s", IDLE_STATE_NAME[r.max_state]);
}

static void head_moving(void)
{
    scene s = base();
    s.head = H_MOVING;
    s.prox = IDLE_PROX_NEAR;
    result r = run(&s, 1800);
    CHECK(r.max_state == IDLE_ACTIVE, "worn, moving: ACTIVE, got %s", IDLE_STATE_NAME[r.max_state]);
    s.prox = IDLE_PROX_AWAY;       /* swinging on the neck */
    r = run(&s, 1800);
    CHECK(r.max_state == IDLE_ACTIVE, "away but moving: ACTIVE, got %s", IDLE_STATE_NAME[r.max_state]);
    s.head = H_WORN_CALM;           /* a calm living head, away: not on a desk, so never DEEP */
    r = run(&s, 1800);
    CHECK(r.max_state == IDLE_IDLE, "away, calm head: IDLE at most, got %s", IDLE_STATE_NAME[r.max_state]);
}

static void worn_with_signal(void)
{
    const enum head_kind heads[] = { H_WORN_CALM, H_WORN_FROZEN, H_NONE };
    const int proxes[] = { IDLE_PROX_NEAR, IDLE_PROX_UNKNOWN };
    for (int h = 0; h < 3; h++) {
        for (int k = 0; k < 2; k++) {
            scene s = base();
            s.head = heads[h];
            s.prox = proxes[k];
            s.lock_from = 0;
            s.lock_to = 1e9;
            result r = run(&s, 1800);
            CHECK(r.max_state == IDLE_ACTIVE, "signal, worn (head %d, prox %d): ACTIVE for 30 min, got %s", (int)heads[h], proxes[k],
                  IDLE_STATE_NAME[r.max_state]);
        }
    }
    /* proximity wrongly away on a pilot's head that the tracker holds still */
    scene s = base();
    s.head = H_WORN_FROZEN;
    s.prox = IDLE_PROX_AWAY;
    s.lock_from = 0;
    s.lock_to = 1e9;
    result r = run(&s, 1800);
    CHECK(r.max_state == IDLE_STILL, "signal, proximity falsely away, frozen head: STILL at most, got %s", IDLE_STATE_NAME[r.max_state]);

    /* the signal goes in flight (range edge), proximity falsely away, calm head: no IDLE for 10 min */
    s = base();
    s.head = H_WORN_CALM;
    s.prox = IDLE_PROX_AWAY;
    s.lock_from = 0;
    s.lock_to = 300;
    r = run(&s, 899);
    CHECK(r.max_state == IDLE_STILL, "signal lost, false away, calm head: STILL for lock_memory, got %s", IDLE_STATE_NAME[r.max_state]);
    /* the same with a frozen tracker: IDLE idle_ms after the loss, DEEP only after lock_memory */
    s.head = H_WORN_FROZEN;
    r = run(&s, 1200);
    CHECK(NEAR(r.first[IDLE_IDLE], 300 + 120, 0.3) && r.first[IDLE_DEEP] >= 300 + 600 - 0.3,
          "signal lost, frozen: IDLE at 420 s, DEEP >= 900 s, got %.2f %.2f", r.first[IDLE_IDLE], r.first[IDLE_DEEP]);
}

static void signal_while_idle(void)
{
    scene s = base();
    s.head = H_DESK;
    s.prox = IDLE_PROX_AWAY;
    s.lock_from = 700;
    s.lock_to = 1e9;
    result r = run(&s, 800);
    CHECK(NEAR(r.first[IDLE_DEEP], 660, 0.3), "DEEP before the signal, got %.2f", r.first[IDLE_DEEP]);
    CHECK(NEAR(r.active_after_lock, 0, 0.01), "signal in DEEP: ACTIVE on the same tick, got %.2f s", r.active_after_lock);
    CHECK(r.end_state == IDLE_STILL, "signal, away: STILL again after 60 s, got %s", IDLE_STATE_NAME[r.end_state]);
    s.lock_from = 200;
    r = run(&s, 250);
    CHECK(NEAR(r.first[IDLE_IDLE], 120, 0.3) && NEAR(r.active_after_lock, 0, 0.01), "signal in IDLE: ACTIVE on the same tick, got %.2f",
          r.active_after_lock);
}

static void key_while_idle(void)
{
    scene s = base();
    s.head = H_DESK;
    s.prox = IDLE_PROX_AWAY;
    s.key_at[0] = 300.005;          /* in IDLE */
    s.key_at[1] = 1200.005;         /* in DEEP */
    result r = run(&s, 1300);
    CHECK(r.woke_by_key, "a key press in IDLE wakes at once");
    CHECK(NEAR(r.first[IDLE_DEEP], 300 + 660, 0.3), "DEEP 660 s after the key, got %.2f", r.first[IDLE_DEEP]);
    CHECK(r.end_state == IDLE_STILL, "after the second key: STILL again by 1300 s, got %s", IDLE_STATE_NAME[r.end_state]);

    idle_t d;
    idle_params p = IDLE_PARAMS_DEFAULT;
    idle_init(&d, &p, 0);
    d.state = IDLE_DEEP;
    CHECK(idle_key(&d, 5) == 1 && d.state == IDLE_ACTIVE, "idle_key returns the wake before any tick");
    CHECK(idle_key(&d, 6) == 0, "a key while ACTIVE is no wake");
}

static void proximity_flapping(void)
{
    scene s = base();
    s.head = H_WORN_FROZEN;
    s.lock_from = 0;
    s.lock_to = 1e9;
    s.prox_flap_away_s = 5;
    s.prox_flap_near_s = 5;
    result r = run(&s, 1800);
    CHECK(r.max_state == IDLE_ACTIVE, "signal, worn, proximity flapping: ACTIVE, got %s", IDLE_STATE_NAME[r.max_state]);

    s = base();
    s.head = H_DESK;
    s.prox_flap_away_s = 20;
    s.prox_flap_near_s = 1;
    r = run(&s, 1800);
    CHECK(r.max_state == IDLE_ACTIVE, "desk, a near edge every 21 s: each one is use, ACTIVE, got %s", IDLE_STATE_NAME[r.max_state]);
    s.prox_flap_away_s = 200;
    r = run(&s, 1800);
    CHECK(r.max_state == IDLE_IDLE, "desk, a near blip every 201 s: IDLE, never DEEP, got %s", IDLE_STATE_NAME[r.max_state]);
}

static void imu_and_guards(void)
{
    scene s = base();
    s.head = H_NONE;
    s.prox = IDLE_PROX_AWAY;
    result r = run(&s, 1800);
    CHECK(r.max_state == IDLE_IDLE, "no IMU, away: IDLE, never DEEP, got %s", IDLE_STATE_NAME[r.max_state]);
    s.prox = IDLE_PROX_UNKNOWN;
    r = run(&s, 1800);
    CHECK(r.max_state == IDLE_STILL, "no IMU, no proximity: STILL at most, got %s", IDLE_STATE_NAME[r.max_state]);

    s = base();
    s.head = H_DESK;
    s.prox = IDLE_PROX_AWAY;
    s.flying = 1;
    r = run(&s, 1800);
    CHECK(r.max_state == IDLE_ACTIVE, "flying: ACTIVE, got %s", IDLE_STATE_NAME[r.max_state]);
    s.flying = 0;
    s.recording = 1;
    r = run(&s, 1800);
    CHECK(r.max_state == IDLE_STILL, "recording: STILL at most, got %s", IDLE_STATE_NAME[r.max_state]);
    s.recording = 0;
    s.hold = 1;
    r = run(&s, 1800);
    CHECK(r.max_state == IDLE_STILL, "a hold: STILL at most, got %s", IDLE_STATE_NAME[r.max_state]);

    /* picked up from the desk in DEEP: the first sample past move_deg wakes */
    s = base();
    s.head = H_DESK;
    s.prox = IDLE_PROX_AWAY;
    s.head_switch_at = 700;
    s.head2 = H_MOVING;
    r = run(&s, 701);
    CHECK(NEAR(r.first[IDLE_DEEP], 660, 0.3) && r.end_state == IDLE_ACTIVE, "picked up in DEEP: ACTIVE within 1 s, got %s",
          IDLE_STATE_NAME[r.end_state]);
}

/* WARN: only from IDLE, cancelled by every input that is use, and its end calls the power-off hook */
static void warn_before_deep(void)
{
    scene s = base();
    s.head = H_DESK;
    s.prox = IDLE_PROX_AWAY;
    result r = run(&s, 700);
    CHECK(NEAR(r.first[IDLE_WARN], 600, 0.3) && NEAR(r.first[IDLE_DEEP], 660, 0.3), "WARN at 600 s, DEEP at 660 s, got %.2f %.2f",
          r.first[IDLE_WARN], r.first[IDLE_DEEP]);
    CHECK(r.warn_from == IDLE_IDLE && r.deep_from == IDLE_WARN, "WARN from IDLE, DEEP from WARN, got %d %d", r.warn_from, r.deep_from);
    CHECK(r.expired == 1 && r.hooks == 1 && r.cancelled == 0, "one WARN ran out and called the hook once, got %u %u %u", r.expired,
          r.hooks, r.cancelled);
    r = run(&s, 659);
    CHECK(r.hooks == 0 && r.end_state == IDLE_WARN, "no hook before the WARN is whole, got %u %s", r.hooks, IDLE_STATE_NAME[r.end_state]);

    /* each wake input in the middle of the WARN: ACTIVE, no DEEP, no hook */
    const char *names[] = { "a key", "a move", "proximity near", "a signal", "flying" };
    for (int k = 0; k < 5; k++) {
        s = base();
        s.head = H_DESK;
        s.prox = IDLE_PROX_AWAY;
        if (k == 0) {
            s.key_at[0] = 630.005;
        }
        if (k == 1) {
            s.head_switch_at = 630;
            s.head2 = H_MOVING;
        }
        if (k == 2) {
            s.prox_near_at = 630;
        }
        if (k == 3) {
            s.lock_at = 630;
        }
        if (k == 4) {
            s.flying_at = 630;
        }
        r = run(&s, 631);
        CHECK(r.end_state == IDLE_ACTIVE && r.first[IDLE_DEEP] < 0 && r.hooks == 0 && r.cancelled == 1,
              "%s cancels the WARN: got %s, deep %.2f, hooks %u, cancelled %u", names[k], IDLE_STATE_NAME[r.end_state],
              r.first[IDLE_DEEP], r.hooks, r.cancelled);
    }
}

/* The rules' inputs at their edges: a stream that stops, a short away, a start long after boot, a long worn flight,
 * and WARN only from IDLE */
static void edges(void)
{
    /* the attitude stream stops after the desk was confirmed: no desk any more, so no WARN and no DEEP */
    scene s = base();
    s.head = H_DESK;
    s.prox = IDLE_PROX_AWAY;
    s.head_switch_at = 300;
    s.head2 = H_NONE;
    result r = run(&s, 1200);
    CHECK(r.max_state == IDLE_IDLE && r.first[IDLE_WARN] < 0, "the stream stops: IDLE at most, got %s", IDLE_STATE_NAME[r.max_state]);

    /* a 10 s gap in the stream just before WARN is due: the desk is confirmed anew after it, WARN comes later */
    s = base();
    s.head = H_DESK;
    s.prox = IDLE_PROX_AWAY;
    s.gap_from = 590;
    s.gap_to = 600;
    r = run(&s, 700);
    CHECK(r.first[IDLE_WARN] >= 625, "a gap resets the desk: WARN after a new confirmation, got %.2f", r.first[IDLE_WARN]);

    /* away from the start, short tiers: IDLE only once away has lasted away_confirm */
    s = base();
    s.head = H_DESK;
    s.prox = IDLE_PROX_AWAY;
    s.p.still_ms = 5000;
    s.p.idle_ms = 10000;
    s.p.lock_memory_ms = 10000;
    r = run(&s, 60);
    CHECK(NEAR(r.first[IDLE_IDLE], 30, 0.3), "away from the start: IDLE when away is confirmed at 30 s, got %.2f", r.first[IDLE_IDLE]);

    /* away for 20 s when IDLE is due, near around it: away is not confirmed, never IDLE */
    s = base();
    s.head = H_DESK;
    s.prox_away_from = 110;
    s.prox_away_to = 130;
    r = run(&s, 140);
    CHECK(r.first[IDLE_IDLE] < 0, "a 20 s away blip: no IDLE, got %.2f", r.first[IDLE_IDLE]);

    /* a start long after the goggles' boot counts as a lock: with a calm head away, IDLE only after lock_memory */
    s = base();
    s.t0_ms = 5000000;
    s.head = H_WORN_CALM;
    s.prox = IDLE_PROX_AWAY;
    r = run(&s, 590);
    CHECK(r.max_state == IDLE_STILL, "start at 5000 s, calm head away: STILL until lock_memory, got %s", IDLE_STATE_NAME[r.max_state]);

    /* worn with a signal for 30 min, then lost, off the face and on a desk: the time counts from the loss */
    s = base();
    s.head = H_WORN_FROZEN;
    s.lock_from = 0;
    s.lock_to = 1800;
    s.prox_near_at = 0;
    s.prox_away_from = 1800;
    s.prox_away_to = 1e9;
    r = run(&s, 2000);
    CHECK(r.first[IDLE_IDLE] >= 1800 + 120 - 0.3, "a long worn flight: IDLE 120 s after it ends, got %.2f", r.first[IDLE_IDLE]);

    /* a recording, a hold or a lock off the face that ends is use: IDLE comes idle_ms after the end */
    static const char *const ENDS[] = { "a recording", "a hold", "a lock" };
    for (int k = 0; k < 3; k++) {
        s = base();
        s.head = H_DESK;
        s.prox = IDLE_PROX_AWAY;
        if (k == 0) {
            s.recording_to = 600;
        }
        if (k == 1) {
            s.hold_to = 600;
        }
        if (k == 2) {
            s.lock_to = 600;
        }
        r = run(&s, 900);
        CHECK(NEAR(r.first[IDLE_IDLE], 720, 0.3), "%s that ends at 600 s: IDLE at 720 s, got %.2f",
              ENDS[k], r.first[IDLE_IDLE]);
    }

    /* worn 30 min with a tracker that reads desk-still, then taken off: taking them off is use, IDLE idle_ms later */
    s = base();
    s.head = H_WORN_FROZEN;
    s.prox_away_from = 1800;
    s.prox_away_to = 1e9;
    r = run(&s, 2000);
    CHECK(NEAR(r.first[IDLE_IDLE], 1800 + 120, 0.3), "taken off at 1800 s: IDLE at 1920 s, got %.2f", r.first[IDLE_IDLE]);

    /* a yaw creep past creep_max is no desk: away, IDLE at most */
    s = base();
    s.head = H_DESK_FAST_CREEP;
    s.prox = IDLE_PROX_AWAY;
    r = run(&s, 900);
    CHECK(r.max_state == IDLE_IDLE, "a fast creep: IDLE at most, got %s", IDLE_STATE_NAME[r.max_state]);

    /* the inputs allow DEEP while the state is STILL: one step to IDLE, not WARN */
    idle_t d;
    const idle_params p = IDLE_PARAMS_DEFAULT;
    idle_init(&d, &p, 0);
    for (int64_t t = 0; t <= 700000; t += 10) {
        const idle_sample smp = { .t_ms = t, .q = { .w = 1.0F } };
        idle_imu(&d, &smp);
        if (t % 250 == 0 && t < 700000) {
            const idle_inputs in = { .now_ms = t, .prox = IDLE_PROX_AWAY };
            idle_tick(&d, &in);
        }
    }
    d.state = IDLE_STILL;
    const idle_inputs in = { .now_ms = 700000, .prox = IDLE_PROX_AWAY };
    CHECK(idle_tick(&d, &in) == IDLE_IDLE, "STILL steps to IDLE, not WARN");
}

static idle_quat pitch_deg(double deg)
{
    const double h = deg * PI / 360.0;
    return (idle_quat){ .w = (float)cos(h), .y = (float)sin(h) };
}

/* Quiet windows that alternate with windows between the two tilt limits never add up to a desk */
static void hysteresis(void)
{
    const idle_params p = IDLE_PARAMS_DEFAULT;
    idle_t d;
    idle_init(&d, &p, 0);
    int desk = 0;
    int deepest = IDLE_ACTIVE;
    for (int64_t t = 10; t <= 1200000; t += 10) {
        const int64_t in_win = (t - 10) % 4000;         /* windows are 2 s from the first sample at 10 ms */
        const double tilt = in_win >= 2500 && in_win < 3500 ? 0.1 : 0.0;      /* every second window: 0.1 degree */
        const idle_sample smp = { .t_ms = t, .q = pitch_deg(tilt) };
        idle_imu(&d, &smp);
        if (t % 250) {
            continue;
        }
        const idle_inputs in = { .now_ms = t, .prox = IDLE_PROX_UNKNOWN };
        const int st = idle_tick(&d, &in);
        deepest = st > deepest ? st : deepest;
        desk |= idle_desk(&d, t);
    }
    CHECK(!desk && deepest == IDLE_STILL, "alternating quiet and in-between windows: no desk, STILL at most, got desk %d, %s", desk,
          IDLE_STATE_NAME[deepest]);
}

int main(void)
{
    desk_still();
    head_moving();
    worn_with_signal();
    signal_while_idle();
    key_while_idle();
    proximity_flapping();
    imu_and_guards();
    warn_before_deep();
    edges();
    hysteresis();
    CHECK(g_steps_skipped == 0, "in every run WARN came only from IDLE and DEEP only from WARN, %d times not", g_steps_skipped);
    printf("%s: %d checks, %d failed\n", g_fail ? "FAIL" : "ok", g_checks, g_fail);
    return g_fail != 0;
}
