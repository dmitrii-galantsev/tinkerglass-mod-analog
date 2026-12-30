// SPDX-License-Identifier: AGPL-3.0-or-later
/* gfsk.c: DJI's 2.4 GHz link to its remotes, silent while analog is on.
 *
 * The module hops and transmits without a remote too. It also keeps the goggles' time while they are off: it is
 * put to sleep, not stopped. Only its agent knows how to set it up, and does so at each start: starting the agent
 * is all it takes to have it back. */
#ifndef ANALOG_GFSK_H
#define ANALOG_GFSK_H

/* 0 asleep; 1 held in reset, its clock is lost; -1: it works on as before */
int gfsk_quiet(void);
void gfsk_back(void);
int gfsk_agent_runs(void);
#endif
