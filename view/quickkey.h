// SPDX-License-Identifier: AGPL-3.0-or-later
/* quickkey.c: the joystick pushed up over the picture opens the quick bar, Back pushed twice starts or stops a
 * recording. Started with the lease (screen.c). */
#ifndef ANALOG_QUICKKEY_H
#define ANALOG_QUICKKEY_H
/* A push at `at` (ms): 1 when it is the second within half a second */
static inline int quickkey_twice(long long *first, long long at)
{
    const int twice = *first && at >= *first && at - *first <= 500;
    *first = twice ? 0 : at;
    return twice;
}
/* Before the lease is claimed. 1: Back can be read; if not it must stay the UI's, or it would do nothing at all */
int quickkey_open(void);
void quickkey_start(void);
/* Also without a start: closes what quickkey_open opened */
void quickkey_stop(void);
#endif
