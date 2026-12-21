// SPDX-License-Identifier: AGPL-3.0-or-later
/* service.c: looks after the radio from the moment it leaves O4 until it is back there.
 *
 * Takes the commands from analog.cmd (README.md), loads the hook when the first one needs it, and runs
 * the picture, a scan or the audience as a child process. A child that dies or hangs is started again, the second
 * time with a fresh radio, as is a 10 MHz stream after a 20 MHz one and a search after one that got no
 * samples; when that does not help, and on every way out, the radio is restarted
 * stock. The file `radio` says that it is ours: if the service itself is killed, entry.c finds the
 * file without a service and starts another one. */
#ifndef ANALOG_SERVICE_H
#define ANALOG_SERVICE_H

#define SERVICE_LOCK  "service.lock"    /* held while a service runs */
#define VIEW_RESTART  3                 /* the picture's exit code for "start me again": a setting changed */
#define VIEW_STANDBY  6                 /* the picture's exit code after SIGUSR1: ended for standby, radio left tuned */
#define SERVICE_RADIO "radio"           /* the boot in which the radio was taken */
#define SERVICE_LIST  "list.lock"       /* held by the channel list while it is open: it needs the plane
                                         * the picture is on, so the picture makes room */

int service(const char *dir, const char *self, const char *hook, volatile int *stop);
#endif
