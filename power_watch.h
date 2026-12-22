// SPDX-License-Identifier: AGPL-3.0-or-later
/* power_watch: power save on the UI's side, from the entry worker's 250 ms loop. While Power save (power_save) or Power
 * off after (power_off) is set and analog is on, the idle detector (idle.h) runs on the head attitude from core.hub,
 * DJI's proximity, keys, the signal lock, an armed aircraft, recording and DJI's own busy reasons, with one log line a
 * change of state. With Power save its IDLE state asks the service for the park (contract power.request_file); any use
 * takes the request back. With Power off after its WARN plays the warning at Warning volume (power_volume, warn.h), and
 * the end of a whole WARN that was heard switches the goggles off (power_off.h). Both Off: no thread, no sensor or key
 * read, nothing written here. */
#ifndef ANALOG_POWER_WATCH_H
#define ANALOG_POWER_WATCH_H

#include "tg.h"

void power_watch_start(const tg_host *host, const char *analog_dir);
/* analog: the service runs; status: analog.status, "" without one */
void power_watch_step(int analog, const char *status);
#endif
