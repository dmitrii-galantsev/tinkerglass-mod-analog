// SPDX-License-Identifier: AGPL-3.0-or-later
/* power_watch — power saving on the UI's side (power_watch.c), from the entry worker's 250 ms loop:
 *   - the idle detector (idle.h) with setting power_save = Log: head attitude from core.hub, DJI's proximity, keys, the
 *     signal lock, an armed aircraft, recording; it only logs each change of state with its reason
 *   - standby's wake: a key, proximity near, an armed aircraft or a move of the head while the service says standby is
 *     written to the wake file (contract power.wake_file), and the service starts the picture again
 *   - the test switch's UI levers (idle, panel) handed to stock_ui.c */
#ifndef ANALOG_POWER_WATCH_H
#define ANALOG_POWER_WATCH_H

#include "tg.h"

void power_watch_start(const tg_host *host, const char *analog_dir);
/* analog: the service runs; status: analog.status, "" without one */
void power_watch_step(int analog, const char *status);
#endif
