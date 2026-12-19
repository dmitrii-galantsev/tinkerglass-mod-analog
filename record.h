/* record — the goggles' recorder while the radio is analog (record.c). */
#ifndef ANALOG_RECORD_H
#define ANALOG_RECORD_H

#include <stdint.h>

#include "tg.h"

void record_start(const tg_host *host);         /* after the build check */
int record_runs(void);                          /* any thread */
/* Bracket the whole invocation, including a call through to DJI. */
void record_input_begin(void);
void record_input_end(void);
int record_press(int trigger, int long_press);  /* any thread, including the return to digital; 0: pass to DJI */
#define RECORD_BY_QUICK_BAR 1
/* What the request file asks: nothing, the other of what the recorder does (Back twice), a start, a stop */
enum { REC_ASK_NONE, REC_ASK_OTHER, REC_ASK_START, REC_ASK_STOP };
/* Entry worker, every round: what runs when analog ends is stopped, and a recording of ours that is over gets its frame
 * times; `status`: analog.status while analog is on, else NULL; `ask`: REC_ASK_* */
void record_step(int analog, const char *status, int auto_on, int ask);

/* A press or the motors, as DJI numbers what triggers a recording: 1 start, 0 stop, -1 nothing */
int record_wanted(int trigger, int long_press, int running);

/* Auto recording (the setting auto_rec). Zeroed but `armed` 1 to begin with. `on`: the setting; `running`: the recorder
 * records; the rest is analog.status, `viewing` for a picture. 1: start one, 0: stop the one it started, -1: nothing */
typedef struct { int armed, mine; long long lost; } record_auto_t;
int record_auto(record_auto_t *a, int on, int running, int viewing, int link, int video, long long now_ms);

/* The time between a recording's frames: a whole number of camera fields (`field` s) that makes `frames` last `wall` s,
 * within the contract's slack (the start's and the stop's delay); 0 when too short or none does */
double record_period(double wall, unsigned frames, double field);

/* The recorder's frame rate wanted: 1 and `to` when it is to change. At a start of ours (`start`), the camera's grid
 * (`standard`: RECORD_NTSC, RECORD_PAL, 0 not known: as it is); else DJI's (60 here: the caller knows better), when it is
 * one of ours, only while the recorder is idle and no start of ours is pending */
#define RECORD_NTSC 1
#define RECORD_PAL 2
int record_rate(int start, int standard, int idle, int pending, uint32_t num, uint32_t den, uint32_t *to_num, uint32_t *to_den);

#endif
