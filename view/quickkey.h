// SPDX-License-Identifier: AGPL-3.0-or-later
/* quickkey.c: the joystick pushed up over the picture opens the quick bar, Back pushed twice starts or stops a
 * recording. Started with the lease (screen.c). */
#ifndef ANALOG_QUICKKEY_H
#define ANALOG_QUICKKEY_H
/* A press at `now` (ms): 1 when it is the second within `window` of the first. One before `quiet` counts for nothing and
 * forgets the first: a menu has the buttons, or had them just now */
static inline int quickkey_twice(long long *first, long long now, long long quiet, int window)
{
    if (now < quiet) { *first = 0; return 0; }
    if (*first && now >= *first && now - *first <= window) { *first = 0; return 1; }
    *first = now;
    return 0;
}
/* A push's time, from the wall clock that input events carry to the monotonic one */
static inline long long quickkey_at(long long event, long long wall, long long mono) { return mono - (wall - event); }
void quickkey_start(void);
void quickkey_stop(void);
#endif
