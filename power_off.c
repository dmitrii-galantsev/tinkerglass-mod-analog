// SPDX-License-Identifier: AGPL-3.0-or-later
#include "power_off.h"

#include <stdint.h>

#include "gen/tg_analog_contract.h"
#include "tg_sym.h"

int power_off_request(const tg_host *host)
{
    void *(*create)(uint16_t *, uint16_t) = NULL;
    int (*mode)(void *, int) = NULL;
    int (*level)(void *, unsigned int, int) = NULL;
    static void *handle;
    static uint16_t id;                 /* the library may keep the pointer with the handle */
    if (TG_POWER_SYSMODE_HOST_ID == 0) {
        TG_LOG(host, TG_WARN, "power: no power-off: no free sysmode host id is known (contract power.sysmode_host_id)");
        return -1;
    }
    *(void **)&create = tg_sym("sysmode_create_lpc_client_handle");
    *(void **)&mode = tg_sym("sysmode_set_system_power_interface_mode");
    *(void **)&level = tg_sym("sysmode_set_system_power_level");
    if (!create || !mode || !level) {
        TG_LOG(host, TG_WARN, "power: no power-off: libsysmode_util.so's calls are missing");
        return -1;
    }
    if (!handle) {
        handle = create(&id, (uint16_t)TG_POWER_SYSMODE_HOST_ID);
        TG_LOG(host, TG_INFO, "power: sysmode client 0x%x: handle %s, id 0x%x", (unsigned)TG_POWER_SYSMODE_HOST_ID,
               handle ? "made" : "refused", (unsigned)id);
    }
    if (!handle) {
        return -1;
    }
    const int m = mode(handle, 1);
    const int rc = level(handle, TG_POWER_OFF_LEVEL, 0);
    TG_LOG(host, rc == 0 ? TG_INFO : TG_WARN, "power: switching off: interface mode 1 gave %d, system power level %d gave %d", m,
           TG_POWER_OFF_LEVEL, rc);
    return rc == 0 ? 0 : -1;
}
