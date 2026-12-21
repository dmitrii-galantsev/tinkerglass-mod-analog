// SPDX-License-Identifier: AGPL-3.0-or-later
#include "power_off.h"

#include "gen/tg_analog_contract.h"
#include "tg_sym.h"

#ifndef POWER_OFF_SYM                   /* the host test hands in its own sysmode calls */
#define POWER_OFF_SYM(name) tg_sym(name)
#endif

int power_off_request(const tg_host *host)
{
    long (*client)(unsigned int) = NULL;
    int (*level)(long, unsigned int, int) = NULL;
    if (TG_POWER_SYSMODE_CLIENT == 0) {
        TG_LOG(host, TG_WARN, "power: no power-off: dji_glasses' sysmode client is not known on these goggles");
        return -1;
    }
    *(void **)&client = POWER_OFF_SYM("sysmode_get_lpc_client_handle");
    *(void **)&level = POWER_OFF_SYM("sysmode_set_system_power_level");
    if (!client || !level) {
        TG_LOG(host, TG_WARN, "power: no power-off: libsysmode_util.so's calls are missing");
        return -1;
    }
    const long handle = client(TG_POWER_SYSMODE_CLIENT);
    if (!handle) {
        TG_LOG(host, TG_WARN, "power: no power-off: no sysmode client 0x%x in this UI", (unsigned)TG_POWER_SYSMODE_CLIENT);
        return -1;
    }
    const int rc = level(handle, TG_POWER_OFF_LEVEL, 0);
    TG_LOG(host, rc == 0 ? TG_INFO : TG_WARN, "power: switching off: sysmode client 0x%x, system power level %d gave %d",
           (unsigned)TG_POWER_SYSMODE_CLIENT, TG_POWER_OFF_LEVEL, rc);
    return rc == 0 ? 0 : -1;
}
