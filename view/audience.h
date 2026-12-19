// SPDX-License-Identifier: AGPL-3.0-or-later
/* audience.c: the Audience child of Analog. It hops over up to eight analog channels with the search's own radio calls,
 * decodes one field of each with the light path, and publishes the tiles (run/analog/audience.sock), their status
 * (audience.status) and a mosaic on cast.sock. It owns the radio while it runs. */
#ifndef ANALOG_AUDIENCE_H
#define ANALOG_AUDIENCE_H

/* Hops until *stop or a pick. dir: analog_dir (analog.conf, analog.cmd, scan-results.txt); run: run/analog.
 * Returns 0 (asked to end, or picked), SCAN_DEAF (the radio gave nothing), or 1. */
int audience_run(const char *dir, const char *run, const volatile int *stop);

#endif
