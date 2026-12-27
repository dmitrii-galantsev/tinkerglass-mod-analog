/* stock_ui — DJI's UI while the radio is analog (stock_ui.c). */
#ifndef ANALOG_STOCK_UI_H
#define ANALOG_STOCK_UI_H

#include <stdint.h>
#include "tg.h"
#include "gen/tg_analog_contract.h"

/* The way to our page as the pilot walks it. The N3 has no More menu (ZV300Glasses_IsMoreMenuSupported is 0):
 * core.menu puts the console into its main menu. */
#if TG_TUNE_LAYOUT == 2
#define ANALOG_PAGE "tinkerglass > Mods > Analog FPV"
#else
#define ANALOG_PAGE "More > tinkerglass > Mods > Analog FPV"
#endif

/* After the build check; without it nothing here ever does anything. */
void stock_ui_start(const tg_host *host);
/* From the entry worker, every round: does the radio belong to the analog service? */
#define STOCK_UI_MESSAGE 160    /* bytes */
/* While analog: connecting, DJI's "Connecting to" line is about us; message, for its message box, "": none;
 * hud_battery: the HUD knows the goggles' battery, so DJI's may go while the HUD is on the screen */
void stock_ui_set(int analog, int connecting, int hud_battery, const char *message);
/* Any thread */
int stock_ui_analog(void);
/* Any thread: runs fn on the UI thread; -1: not now */
int stock_ui_post(void (*fn)(void *), void *arg);
/* until: how long a lost link still counts. A short gap must not open the way, a lost aircraft not close it for good. */
static inline int stock_ui_is_flying(int connected, int motors, int64_t now_ms, int64_t *until)
{
    if (connected) *until = motors ? now_ms + 10000 : 0;
    return now_ms < *until;
}
/* Any thread: DJI's IdleManager holds busy for a reason of its own (a PC on USB, a gallery, a calibration); read on
 * the UI thread each round */
int stock_ui_dji_busy(void);
/* Any thread: a connected O4 aircraft has its motors on, or had when the link went less than 10 s ago */
int stock_ui_flying(void);
/* UI thread: say why ANALOG was refused (the aircraft is armed) */
void stock_ui_refuse(void);
/* Any thread: the same with another reason, a string that stays */
void stock_ui_refuse_later(const char *why);
/* UI thread: the row of the ANALOG tile in Select Aircraft, -1 without one */
void stock_ui_row(int row);
/* UI thread: a new ResourcesBitmap with the ANALOG tile's picture, or NULL */
void *stock_ui_icon(void);
/* Any thread: the UI has the aircraft type from the radio's stock service; 1 also where this UI cannot tell,
 * 0 while its symbols are still being looked up (that waits for libew_gls.so, up to 40 s) */
int stock_ui_type_known(void);
static inline int stock_ui_type_ready(int looked_up, int can_tell, int known)
{
    return looked_up && (!can_tell || known);
}
/* aircraft_switch.c: the UI's symbols will never be looked up */
void stock_ui_no_lookup(void);
/* aircraft_switch.c: an aircraft was chosen. 1 = the entry worker will see it */
int request_digital(void);

#endif
