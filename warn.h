// SPDX-License-Identifier: AGPL-3.0-or-later
/* The warning before the goggles switch off (idle.h WARN): what is played when. Each beep is two clicks, one round
 * (250 ms) apart: DJI's own click note (buzzer.json B_DI) played by us through its buzzer player at Warning volume.
 * One beep every WARN_SPARSE_MS, then every WARN_FAST_MS over the last WARN_FAST_FOR_MS: with 60 s, at 0, 10, 20, 30,
 * 40, 50, 52, 54, 56 and 58 s. */
#ifndef ANALOG_WARN_H
#define ANALOG_WARN_H
#include <math.h>
#include <stdint.h>

#define WARN_SPARSE_MS   10000
#define WARN_FAST_MS     2000
#define WARN_FAST_FOR_MS 10000
#define WARN_HZ          2730
#define WARN_NOTE_MS     50
#define WARN_DUTY        8                      /* % at Warning volume 100: DJI's click */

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

/* The duty that sounds `volume` % as loud as DJI's click once the Sounds mod has scaled it by `sounds` % (its
 * gs_buzzer_playback wrapper; 100 without it): a piezo follows the PWM's fundamental, sin(pi * duty), which peaks at
 * 50 % (the Sounds mod's snd_duty). 0 for volume 0. */
static inline int warn_duty(int volume, int sounds)
{
    if (volume <= 0) {
        return 0;
    }
    if (sounds <= 0) {
        sounds = 100;
    }
    const double a = sin(M_PI * WARN_DUTY / 100.0) * volume / sounds;
    if (a >= 1.0) {
        return 50;
    }
    const int d = (int)lround(asin(a) / M_PI * 100.0);
    if (d < 1) {
        return 1;
    }
    return d;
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
