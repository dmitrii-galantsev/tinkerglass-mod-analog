// SPDX-License-Identifier: AGPL-3.0-or-later
/* power_off — the power-off DJI's power key asks for (contract power.off_level, power.sysmode_client): libsysmode_util.so's
 * system power level 6 on dji_glasses' own sysmode client. dji_sys then plays DJI's shutdown tune and sets
 * sys.powerctl itself; this code never writes it. Entry worker thread only: with
 * interface mode 1 the request returns without waiting for dji_sys's answer. */
#ifndef ANALOG_POWER_OFF_H
#define ANALOG_POWER_OFF_H

#include "tg.h"

/* 0: dji_sys took the request; -1: refused or failed, and why is in the log */
int power_off_request(const tg_host *host);
#endif
