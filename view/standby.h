// SPDX-License-Identifier: AGPL-3.0-or-later
/* standby.c: the service's child while standby is engaged (lever L1, power.h). The picture has ended and left the
 * radio loaded and tuned (radio_close_tuned); this child keeps it so and listens on the channel in short bursts. A
 * signal heard ends it with STANDBY_HEARD, and the service starts the picture again.
 *
 * Bursts: every TG_POWER_BURST_MS a stream at the picture's bandwidth (another one would need a radio reload, service.c
 * `spent`), with the radio's own gain (IQP_F_FAST_GAIN) from GAIN_START, TG_POWER_SETTLE_MS of samples for that gain
 * to settle, then TG_POWER_LISTEN_MS decoded for line syncs. 1 s: the idle detector's deepest state may take 2 s to give
 * the picture back (idle.h), and the picture starts about a second after its radio is tuned (README.md). */
#ifndef ANALOG_STANDBY_H
#define ANALOG_STANDBY_H

#define STANDBY_HEARD 7                 /* the child's exit code: a signal on the channel */
#define STANDBY_HITS  2                 /* bursts in a row with lines that make a signal; the second follows at once */

/* The bursts in a row that heard a signal, after one with `lines` on time */
static inline int standby_hits(int hits, int lines, int need)
{
    if (lines < need) {
        return 0;
    }
    return hits + 1;
}

/* 0 when stopped, STANDBY_HEARD, 1 when the radio refuses, SCAN_DEAF (scan.h) when it gives no samples */
int standby_run(int mhz, const char *status, const char *name, const volatile int *stop);
#endif
