// SPDX-License-Identifier: AGPL-3.0-or-later
/* trim.c: the panel's pixel clock, moved by parts per million so that the panel follows the camera (pace.h). */
#ifndef ANALOG_TRIM_H
#define ANALOG_TRIM_H
#include "../gen/tg_analog_contract.h"
int  trim_open(void);           /* 0: the clock can be moved, and runs at its own rate; -1: not the PLL that is known, nothing to do;
                                 * -2: it is, and could not be reached. Nothing was touched then */
void trim_set(double ppm);      /* to follow: faster by that much than its own rate and the base; within TRIM_MOST */
void trim_base(double ppm);     /* what the panel's mode needs to be near the camera's rate: TG_CLOCK_BASE_PPM or TG_CLOCK_PAL_BASE_PPM */
void trim_own(void);            /* its own rate, not following */
void trim_close(void);          /* its own rate again */
int  trim_back(void);           /* its own rate without having opened it, after a picture that did not end by itself: as trim_open */
#define TRIM_MOST ((double)TG_CLOCK_MOST_PPM)
#define TRIM_SPAN (TRIM_MOST + (TG_CLOCK_BASE_PPM < 0 ? -(TG_CLOCK_BASE_PPM) : TG_CLOCK_BASE_PPM))      /* the furthest from its own rate */
#endif
