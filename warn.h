// SPDX-License-Identifier: AGPL-3.0-or-later
/* The warning before the goggles switch off or drop the radio (idle.h WARN): what is played when. Each beep is two of
 * the Move button click, one round (250 ms) apart: no louder than a click at the Sounds mod's volume, silent with its Off.
 * One beep every WARN_SPARSE_MS, then every WARN_FAST_MS over the last WARN_FAST_FOR_MS: with 60 s, at 0, 10, 20, 30,
 * 40, 50, 52, 54, 56 and 58 s. */
#ifndef ANALOG_WARN_H
#define ANALOG_WARN_H
#include <stdint.h>

#define WARN_SPARSE_MS   10000
#define WARN_FAST_MS     2000
#define WARN_FAST_FOR_MS 10000
#define WARN_CLICK       "15-MoveFocus.wav"     /* the quietest button sound in every set of the Sounds mod */

/* Beep k's time from the warning's start, -1 after the last */
static inline int64_t warn_beep_ms(int k, int warn_ms)
{
    const int sparse = (warn_ms - WARN_FAST_FOR_MS + WARN_SPARSE_MS - 1) / WARN_SPARSE_MS;
    if (k < 0) {
        return -1;
    }
    if (k < sparse) {
        return (int64_t)k * WARN_SPARSE_MS;
    }
    const int64_t t = (int64_t)(warn_ms - WARN_FAST_FOR_MS) + ((int64_t)(k - sparse) * WARN_FAST_MS);
    return t < warn_ms ? t : -1;
}

static inline int warn_beeps(int warn_ms)
{
    int k = 0;
    while (warn_beep_ms(k, warn_ms) >= 0) {
        k++;
    }
    return k;
}
#endif
