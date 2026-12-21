// SPDX-License-Identifier: AGPL-3.0-or-later
/* idle: is anybody using the goggles while analog is on? A pure detector: the caller feeds head attitude samples
 * (tg_hub_imu), key presses and, every tick, the slower inputs (signal lock, proximity, flying, recording, holds), and
 * gets a state. No clock, no files, no threads: every time comes in as an argument.
 *
 * States step down one at a time and come back to ACTIVE at once. What each state may do is the caller's (levers):
 *   ACTIVE  nothing saved
 *   STILL   only what nobody can see or hear (restore within 100 ms)
 *   IDLE    the picture goes and, once lock_memory_ms has passed without a lock (idle_lock_quiet), the radio is
 *           parked: no signal is heard, keys, motion and proximity wake it (the picture is back after a radio load)
 *   WARN    a warning a person nearby can hear, warn_ms long, before DEEP: the only way into DEEP
 *   DEEP    the goggles switch off
 *
 * The rules that keep a pilot's view:
 *   - a locked signal with the goggles worn, or proximity unknown, is ACTIVE, whatever the head does
 *   - flying (an armed O4 aircraft) is ACTIVE
 *   - a locked signal, recording or a hold never go below STILL
 *   - IDLE needs proximity away for AWAY_CONFIRM, or, with proximity unknown, a desk-still IMU; DEEP needs both a
 *     desk-still IMU and no lock for LOCK_MEMORY
 *   - an input that is missing counts as use: no IMU is never desk-still, no proximity reading is never away
 */
#ifndef ANALOG_IDLE_H
#define ANALOG_IDLE_H
#include <stdint.h>

enum idle_state { IDLE_ACTIVE, IDLE_STILL, IDLE_IDLE, IDLE_WARN, IDLE_DEEP, IDLE_STATES };
enum idle_prox { IDLE_PROX_UNKNOWN, IDLE_PROX_NEAR, IDLE_PROX_AWAY };

typedef struct {
    float move_deg;             /* attitude change from the window's first sample that is a move (use) */
    int win_ms;                 /* IMU window */
    int win_fill_pct;           /* samples a window needs, % of 100 Hz, to say anything about stillness */
    float desk_enter_deg;       /* a window's tilt range under this, ... */
    float desk_exit_deg;        /* ... over this ends desk-still */
    float creep_max_deg;        /* full attitude range a desk window may have: the tracker's yaw creep */
    int desk_confirm_ms;        /* desk windows in a row before the IMU says desk-still */
    int imu_stale_ms;           /* no sample this long: the IMU says nothing */
    int away_confirm_ms;        /* proximity away this long before it counts */
    int still_ms, idle_ms, deep_ms;     /* since the last use */
    int lost_hold_ms;           /* after a lock: no IDLE this long */
    int lock_memory_ms;         /* after a lock: no DEEP this long, and IDLE only desk-still */
    int locked_idle;            /* 1: a locked signal with proximity away may go to IDLE once desk-still */
    int warn_ms;                /* WARN before DEEP */
} idle_params;

#define IDLE_PARAMS_DEFAULT { \
    .move_deg = 3.0F, .win_ms = 2000, .win_fill_pct = 75, \
    .desk_enter_deg = 0.05F, .desk_exit_deg = 0.20F, .creep_max_deg = 2.0F, .desk_confirm_ms = 30000, \
    .imu_stale_ms = 1000, .away_confirm_ms = 30000, \
    .still_ms = 60000, .idle_ms = 120000, .deep_ms = 600000, \
    .lost_hold_ms = 60000, .lock_memory_ms = 600000, .locked_idle = 0, .warn_ms = 60000 }

/* The test switch's fast tiers (power_switch.h POWER_FAST): the lock memory 1 min, WARN 2 min after IDLE; the warning
 * itself keeps its length */
#define IDLE_FAST_LOCK_MEMORY_MS 60000
#define IDLE_FAST_DEEP_MS        240000

/* One tg_hub_imu sample: its quaternion and t_us / 1000 */
typedef struct { float w, x, y, z; } idle_quat;
typedef struct {
    int64_t t_ms;
    idle_quat q;
} idle_sample;

/* What the caller reads every tick (250 ms in the entry worker) */
typedef struct {
    int64_t now_ms;
    int locked;                 /* analog.status video=1 or link=1 */
    int prox;                   /* enum idle_prox; UNKNOWN when DJI's proximity is disabled or unreadable */
    int flying;                 /* analog's `flying` file: an armed O4 aircraft */
    int recording;              /* record_runs() */
    int hold;                   /* anything else that is use: a menu, popup or console open (ui_busy, popup.lock),
                                 * a host link session */
} idle_inputs;

typedef struct {
    idle_params p;
    int state;
    const char *why;            /* the rule that set the state (static string) */
    /* IMU */
    int have_win;
    idle_quat q0;
    float g0[3];
    int64_t win_t0, last_imu;
    int win_n;
    float tilt_max, full_max;
    int64_t desk_run_ms;        /* desk windows in a row, ms */
    int desk;
    /* events and inputs */
    int64_t last_use, last_lock, away_since;
    int64_t warn_until;         /* WARN ends here, in DEEP */
    int prox, locked;
    unsigned moves, keys, near_edges, lock_edges;   /* counters for the bench log */
    unsigned warns, warns_cancelled, warns_expired;
    void (*expired)(void *ctx); /* called when a WARN runs out, before DEEP: the caller's power-off */
    void *ctx;
} idle_t;

void idle_init(idle_t *d, const idle_params *p, int64_t now_ms);
/* 1: the sample was a move that woke the detector (the caller restores at once) */
int idle_imu(idle_t *d, const idle_sample *s);
/* A key press (EV_KEY value 1). 1: it woke the detector. */
int idle_key(idle_t *d, int64_t t_ms);
/* Every tick: the new state. A WARN that runs out calls d->expired first. */
int idle_tick(idle_t *d, const idle_inputs *in);
/* 1 once lock_memory_ms has gone by without a lock (and since the start, which counts as one): a radio that can no
 * longer hear may be parked only then, as DEEP may only begin then */
int idle_lock_quiet(const idle_t *d, int64_t now_ms);
/* 1 while the IMU says desk-still (for logs) */
int idle_desk(const idle_t *d, int64_t now_ms);

static const char *const IDLE_STATE_NAME[] = { "active", "still", "idle", "warn", "deep" };
#endif
