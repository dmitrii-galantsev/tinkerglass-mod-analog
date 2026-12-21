// SPDX-License-Identifier: AGPL-3.0-or-later
/* power.c: clocks lowered while standby listens: the CPU (lever L6, cpufreq) and DDR (devfreq). The service
 * (service.c) owns them: it lowers a clock only while the standby child runs, and puts it back before a picture starts,
 * on its way out and in its crash handler. The value it found is kept in a file with the boot it belongs to, so a
 * service started after a killed one puts it back.
 *
 * Panel power (L5) is a lever of the UI (stock_ui.c); radio power-off (L9) is not here: the radio's power pins are DJI's
 * service's to switch (load.c). */
#ifndef ANALOG_POWER_H
#define ANALOG_POWER_H

enum power_clock { POWER_CLK_CPU, POWER_CLK_DDR, POWER_CLKS };

/* governor, set, cur: the files to check for "userspace", to write and to read back; saved: the file for the value to
 * put back; boot: /proc/sys/kernel/random/boot_id; low: the value in standby, 0 for none */
void power_clock_init(int clk, const char *governor, const char *set, const char *cur, const char *saved, const char *boot,
                      long long low);
/* 0: lowered (or already); 1: left alone, and why is in the log; -1: failed, nothing changed */
int  power_down(int clk);
/* 0: back (or never lowered); -1: the write failed, the saved file stays for the next try */
int  power_back(int clk);
int  power_is_down(int clk);
/* Async-signal-safe: every clock back, for the crash handler */
void power_back_crash(void);
/* At the service's start: what a killed service left lowered since the goggles started goes back */
void power_recover(int clk);
#endif
