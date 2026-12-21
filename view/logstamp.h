// SPDX-License-Identifier: AGPL-3.0-or-later
/* logstamp.c: every line the service and its children print to service.log starts with the monotonic clock,
 * `[12345.678] `: seconds and milliseconds of CLOCK_MONOTONIC, the clock radio.log and the picture's stamps use. Lines
 * DJI's libraries print (a `DUSS<nn> :` tag) go to service-dji.log beside it (contract.json "service_log"). */
#ifndef ANALOG_LOGSTAMP_H
#define ANALOG_LOGSTAMP_H
void logstamp_lines(void);      /* stdout line by line: a process that inherits the service's pipe calls it first */
int  logstamp_start(int lock);  /* after service admission; -1: stdout and stderr left as they were */
void logstamp_child(void);      /* in a child before exec: its stdout and stderr go to the children's pipes */
void logstamp_stop(void);       /* what was printed is in the file */
#endif
