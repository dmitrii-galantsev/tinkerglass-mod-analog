/* record — the goggles' recorder while the radio is analog (record.c). */
#ifndef ANALOG_RECORD_H
#define ANALOG_RECORD_H

#include <stdint.h>

#include "tg.h"

void record_start(const tg_host *host);         /* after the build check */
int record_runs(void);                          /* any thread */
int record_active(void);                        /* any thread: runs, or a start that was asked for or that DJI does not show yet */
int record_press(int trigger, int long_press);  /* any thread, while analog; 0: not ours */
#define RECORD_BY_QUICK_BAR 1
/* Entry worker, before record_step: another mod asks for a recording to run or not to. The last one counts; it is
 * carried out on the UI thread as soon as the recorder can, and dropped when analog is off */
enum { REC_ASK_NONE, REC_ASK_START, REC_ASK_STOP };
void record_request(int ask);
/* Entry worker, after record_request: recording by itself. `on`: analog and the setting auto_rec; `status` as below */
void record_auto(int on, const char *status);
/* Entry worker, every round: what runs when analog ends is stopped, and a recording of ours that is over gets its frame
 * times; `status`: analog.status while analog is on, else NULL */
void record_step(int analog, const char *status);

/* A press or the motors, as DJI numbers what triggers a recording: 1 start, 0 stop, -1 nothing */
int record_wanted(int trigger, int long_press, int running);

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
