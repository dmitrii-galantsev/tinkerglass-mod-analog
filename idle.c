// SPDX-License-Identifier: AGPL-3.0-or-later
/* idle.c: the detector of idle.h. */
#include "idle.h"

#include <math.h>

#define DEG (180.0F / 3.14159265358979F)

void idle_init(idle_t *d, const idle_params *p, int64_t now_ms)
{
    *d = (idle_t){ .p = *p, .state = IDLE_ACTIVE, .why = "start", .last_use = now_ms, .prox = IDLE_PROX_UNKNOWN };
    /* a lock just before the start (the worker restarted in flight) is not known: assume one */
    d->last_lock = now_ms;
}

/* World up in the body frame (tg_hub_imu maps body to world, yaw about world z): a yaw turn leaves it alone, so the
 * tracker's yaw creep does not move it. */
static void up(const idle_quat *q, float g[3])
{
    g[0] = 2.F * ((q->x * q->z) - (q->w * q->y));
    g[1] = 2.F * ((q->y * q->z) + (q->w * q->x));
    g[2] = 1.F - (2.F * ((q->x * q->x) + (q->y * q->y)));
}

/* Angle between two attitudes, degrees; atan2 keeps the hundredths of a degree that acos loses in float */
static float qangle(const idle_quat *a, const idle_quat *b)
{
    /* conj(a) * b */
    const float w = (a->w * b->w) + (a->x * b->x) + (a->y * b->y) + (a->z * b->z);
    const float x = (a->w * b->x) - (a->x * b->w) - (a->y * b->z) + (a->z * b->y);
    const float y = (a->w * b->y) + (a->x * b->z) - (a->y * b->w) - (a->z * b->x);
    const float z = (a->w * b->z) - (a->x * b->y) + (a->y * b->x) - (a->z * b->w);
    return 2.F * atan2f(sqrtf((x * x) + (y * y) + (z * z)), fabsf(w)) * DEG;
}

static float vangle(const float a[3], const float b[3])
{
    const float cx = (a[1] * b[2]) - (a[2] * b[1]);
    const float cy = (a[2] * b[0]) - (a[0] * b[2]);
    const float cz = (a[0] * b[1]) - (a[1] * b[0]);
    const float dot = (a[0] * b[0]) + (a[1] * b[1]) + (a[2] * b[2]);
    return atan2f(sqrtf((cx * cx) + (cy * cy) + (cz * cz)), dot) * DEG;
}

static void window_start(idle_t *d, int64_t t, const idle_quat *q)
{
    d->q0 = *q;
    up(q, d->g0);
    d->win_t0 = t;
    d->win_n = 1;
    d->tilt_max = 0;
    d->full_max = 0;
    d->have_win = 1;
}

static void desk_lost(idle_t *d)
{
    d->desk = 0;
    d->desk_run_ms = 0;
}

static int use(idle_t *d, int64_t t, const char *why)
{
    if (t > d->last_use) {
        d->last_use = t;
    }
    if (d->state == IDLE_ACTIVE) {
        return 0;
    }
    if (d->state == IDLE_WARN) {
        d->warns_cancelled++;
    }
    d->state = IDLE_ACTIVE;
    d->why = why;
    return 1;
}

/* A whole window: does it say desk-still? */
static void window_end(idle_t *d, int64_t t)
{
    const int want = d->p.win_ms / 10 * d->p.win_fill_pct / 100;    /* 100 Hz */
    if (d->win_n < want) {                                          /* a starved stream proves nothing */
        desk_lost(d);
        return;
    }
    if (d->tilt_max > d->p.desk_exit_deg || d->full_max > d->p.creep_max_deg) {
        desk_lost(d);
        return;
    }
    if (d->tilt_max >= d->p.desk_enter_deg) {
        if (!d->desk) {                                             /* between the two: only an established desk stays */
            d->desk_run_ms = 0;
        }
        return;
    }
    d->desk_run_ms += t - d->win_t0;
    if (d->desk_run_ms >= d->p.desk_confirm_ms) {
        d->desk = 1;
    }
}

int idle_imu(idle_t *d, const idle_sample *s)
{
    const int64_t t = s->t_ms;
    if (d->last_imu && t - d->last_imu > d->p.imu_stale_ms) {
        desk_lost(d);
        d->have_win = 0;
    }
    d->last_imu = t;
    if (!d->have_win) {
        window_start(d, t, &s->q);
        return 0;
    }
    float g[3];
    up(&s->q, g);
    const float full = qangle(&d->q0, &s->q);
    const float tilt = vangle(d->g0, g);
    if (full >= d->p.move_deg) {
        desk_lost(d);
        d->moves++;
        window_start(d, t, &s->q);
        return use(d, t, "moved");
    }
    d->win_n++;
    d->tilt_max = fmaxf(d->tilt_max, tilt);
    d->full_max = fmaxf(d->full_max, full);
    if (t - d->win_t0 < d->p.win_ms) {
        return 0;
    }
    window_end(d, t);
    window_start(d, t, &s->q);
    return 0;
}

int idle_key(idle_t *d, int64_t t_ms)
{
    d->keys++;
    return use(d, t_ms, "key");
}

int idle_lock_quiet(const idle_t *d, int64_t now_ms)
{
    return now_ms - d->last_lock >= d->p.lock_memory_ms;
}

int idle_desk(const idle_t *d, int64_t now_ms)
{
    if (!d->last_imu || now_ms - d->last_imu > d->p.imu_stale_ms) {
        return 0;
    }
    return d->desk;
}

/* Edges of the slow inputs */
static void observe(idle_t *d, const idle_inputs *in)
{
    const int64_t now = in->now_ms;
    if (in->prox == IDLE_PROX_AWAY && d->prox != IDLE_PROX_AWAY) {
        d->away_since = now;
    }
    if (in->prox == IDLE_PROX_NEAR && d->prox == IDLE_PROX_AWAY) {
        d->near_edges++;
        use(d, now, "put on");
    }
    d->prox = in->prox;
    if (in->locked && !d->locked) {
        d->lock_edges++;
        use(d, now, "signal");
    }
    d->locked = in->locked;
    if (in->locked) {
        d->last_lock = now;
    }
}

/* Locked or flying: ACTIVE or STILL, -1 when the signal does not decide */
static int ceiling_signal(idle_t *d, const idle_inputs *in, int away, const char **why)
{
    if (in->flying) {
        *why = "flying";
        use(d, in->now_ms, *why);
        return IDLE_ACTIVE;
    }
    if (!in->locked) {
        return -1;
    }
    if (!away) {
        *why = "signal, worn";
        use(d, in->now_ms, *why);
        return IDLE_ACTIVE;
    }
    if (in->hold || in->recording || !d->p.locked_idle || !idle_desk(d, in->now_ms)) {
        *why = "signal, away";
        return IDLE_STILL;
    }
    *why = "signal, away, desk";
    return IDLE_IDLE;
}

/* The deepest state the inputs allow, and why */
static int ceiling(idle_t *d, const idle_inputs *in, const char **why)
{
    const int64_t now = in->now_ms;
    const int away = d->prox == IDLE_PROX_AWAY && now - d->away_since >= d->p.away_confirm_ms;
    const int desk = idle_desk(d, now);
    const int64_t since_lock = now - d->last_lock;
    const int top = ceiling_signal(d, in, away, why);
    if (top >= 0) {
        return top;
    }
    if (in->hold) {
        *why = "hold";
        return IDLE_STILL;
    }
    if (in->recording) {
        *why = "recording";
        return IDLE_STILL;
    }
    if (!away && !(d->prox == IDLE_PROX_UNKNOWN && desk)) {
        *why = "worn";
        return IDLE_STILL;
    }
    if (since_lock < d->p.lost_hold_ms) {
        *why = "signal lost";
        return IDLE_STILL;
    }
    if (!desk && since_lock < d->p.lock_memory_ms) {
        *why = "signal lost, not on a desk";
        return IDLE_STILL;
    }
    if (!desk) {
        *why = "not on a desk";
        return IDLE_IDLE;
    }
    if (since_lock < d->p.lock_memory_ms) {
        *why = "signal lost";
        return IDLE_IDLE;
    }
    *why = "away, on a desk";
    return IDLE_DEEP;
}

static int by_time(const idle_t *d, int64_t now)
{
    const int64_t since = now - d->last_use;
    if (since >= d->p.deep_ms) {
        return IDLE_DEEP;
    }
    if (since >= d->p.idle_ms) {
        return IDLE_IDLE;
    }
    if (since >= d->p.still_ms) {
        return IDLE_STILL;
    }
    return IDLE_ACTIVE;
}

/* DEEP only through a whole WARN; a WARN that the inputs no longer allow is cancelled */
static int warn_gate(idle_t *d, int next, const idle_inputs *in, const char **why)
{
    const int64_t now = in->now_ms;
    if (next < IDLE_DEEP) {
        if (d->state == IDLE_WARN) {
            d->warns_cancelled++;
        }
        return next;
    }
    if (d->state == IDLE_DEEP) {
        return IDLE_DEEP;
    }
    if (d->state < IDLE_IDLE) {                 /* one tier at a time: WARN only from IDLE */
        return IDLE_IDLE;
    }
    if (d->state != IDLE_WARN) {
        d->warn_until = now + d->p.warn_ms;
        d->warns++;
        *why = "warning";
        return IDLE_WARN;
    }
    if (now < d->warn_until) {
        return IDLE_WARN;
    }
    d->warns_expired++;
    *why = "warning ran out";
    if (d->expired) {
        d->expired(d->ctx);
    }
    return IDLE_DEEP;
}

int idle_tick(idle_t *d, const idle_inputs *in)
{
    observe(d, in);
    const char *why = "";
    const int top = ceiling(d, in, &why);
    int next = by_time(d, in->now_ms);
    const char *next_why = "no use";
    if (top < next) {
        next = top;
        next_why = why;
    }
    next = warn_gate(d, next, in, &next_why);
    if (next != d->state && next != IDLE_ACTIVE) {
        d->why = next_why;
    }
    d->state = next;
    return next;
}
