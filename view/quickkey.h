// SPDX-License-Identifier: AGPL-3.0-or-later
/* quickkey.c: the joystick pushed up over the picture opens the quick bar, Back pushed twice starts or stops a
 * recording. Started with the lease (screen.c). */
#ifndef ANALOG_QUICKKEY_H
#define ANALOG_QUICKKEY_H
/* A press at `now` (ms): 1 when it is the second within `window` of the first. One while a menu has the buttons
 * (`taken`) counts for nothing and forgets the first. */
static inline int quickkey_twice(long long *first, long long now, int taken, int window)
{
    if (taken) { *first = 0; return 0; }
    if (*first && now >= *first && now - *first <= window) { *first = 0; return 1; }
    *first = now;
    return 0;
}
void quickkey_start(void);
void quickkey_stop(void);
#endif
