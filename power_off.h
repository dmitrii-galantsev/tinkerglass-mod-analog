// SPDX-License-Identifier: AGPL-3.0-or-later
/* power_off — a clean power-off, the way dji_charger asks for one at low battery (contract power.off_level,
 * power.sysmode_host_id): libsysmode_util.so's system power level 5 on an LPC client handle of our own. dji_sys then
 * plays DJI's shutdown tune and sets sys.powerctl itself; this code never writes it. Entry worker thread only: with
 * interface mode 1 the request returns without waiting for dji_sys's answer. */
#ifndef ANALOG_POWER_OFF_H
#define ANALOG_POWER_OFF_H

#include "tg.h"

/* 0: dji_sys took the request; -1: refused or failed, and why is in the log */
int power_off_request(const tg_host *host);
#endif
