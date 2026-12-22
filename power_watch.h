// SPDX-License-Identifier: AGPL-3.0-or-later
/* power_watch — power saving on the UI's side (power_watch.c), from the entry worker's 250 ms loop:
 *   - the idle detector (idle.h) while Power save (power_save) or Power off after (power_off) is set: head attitude
 *     from core.hub, DJI's proximity, keys, the signal lock, an armed aircraft, recording; one log line a change of
 *     state. With Power save its IDLE state asks the service to park the radio and lower DDR (contract
 *     power.request_file); with Power off after its WARN plays the warning at Warning volume (power_volume), and the
 *     end of a whole WARN switches the goggles off (power_off.h)
 *   - a park's wake: a key, proximity near, an armed aircraft or a move of the head while the service says parked is
 *     written to the wake file (contract power.wake_file), and the service starts the radio and the picture again
 *   - the test switch's UI levers (idle, panel) handed to stock_ui.c */
#ifndef ANALOG_POWER_WATCH_H
#define ANALOG_POWER_WATCH_H

#include "tg.h"

void power_watch_start(const tg_host *host, const char *analog_dir);
/* analog: the service runs; status: analog.status, "" without one */
void power_watch_step(int analog, const char *status);
#endif
