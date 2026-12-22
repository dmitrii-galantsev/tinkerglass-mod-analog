// SPDX-License-Identifier: AGPL-3.0-or-later
/* ddr.c: DDR's clock (devfreq) lowered while the radio is parked. The service (service.c) owns it: it lowers it only
 * while parked, and puts it back before a picture starts, on its way out and in its crash handler. The value it found
 * is kept in a file with the boot it belongs to, so a service started after a killed one puts it back. */
#ifndef ANALOG_DDR_H
#define ANALOG_DDR_H

/* devfreq: the device's directory; saved: the file for the value to put back; boot: /proc/sys/kernel/random/boot_id;
 * low: the value while parked, 0 for none */
void ddr_init(const char *devfreq, const char *saved, const char *boot, long long low);
/* 0: lowered (or already); 1: left alone, and why is in the log; -1: failed, nothing changed */
int ddr_down(void);
/* 0: back (or never lowered); -1: the write failed, the saved file stays for the next try */
int ddr_back(void);
/* Async-signal-safe, for the crash handler */
void ddr_back_crash(void);
/* At the service's start: what a killed service left lowered since the goggles started goes back */
void ddr_recover(void);
#endif
