// SPDX-License-Identifier: AGPL-3.0-or-later
/* load.c: our receive hook into the radio.
 *
 * The radio (Sparrow2) has no memory of its own: at every start the goggles send it its firmware over
 * USB. load.c does the same with the goggles' files (the O4 Air Unit Pro's images, whichever aircraft
 * DJI's service set up last), stops the radio's boot loader before the last step, adds the hook in RAM
 * the firmware leaves free, and lets it start. Nothing is written to the goggles' storage, and the next
 * stock start of the radio is without the hook. */
#ifndef ANALOG_LOAD_H
#define ANALOG_LOAD_H

/* Restarts the radio with the hook (several seconds). 0, or -1 (also when *stop becomes nonzero): then
 * the radio is to be restarted stock. */
int radio_load(const char *hook, const volatile int *stop);
/* Restarts the radio as the goggles do it themselves; wait: until it is back. */
int radio_stock(int wait);
/* Holds the radio in reset, out of its firmware and off USB, with DJI's service still stopped. radio_load() and
 * radio_stock() both start a held radio: their reset powers it on and releases it. 0, or -1. */
int radio_hold(void);
#endif
