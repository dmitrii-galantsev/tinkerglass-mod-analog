// SPDX-License-Identifier: AGPL-3.0-or-later
/* cast.h: the clean analog picture for Screen Cast, published in a shared-memory ring (contract "cast"). */
#ifndef ANALOG_CAST_H
#define ANALOG_CAST_H
#include <stdint.h>
#include "picture.h"

/* socket_path: a Unix stream socket to listen on for Screen Cast (run/analog/cast.sock).
 * wide: 16:9 picture shape (640x360); else 4:3 / Native 2x (640x480). 0 once listening, -1 when the
 * socket cannot be opened (the picture runs on without it). */
int  cast_open(const char *socket_path, int wide);
void cast_close(void);
/* 1 while a Screen Cast client is connected: when 0, cast_publish does nothing. */
int  cast_wanted(void);
/* One completed field as the decoder made it (no UI, HUD or menus; in cached memory, unlike the
 * panel's buffers, which cost 60 % of a core to read at 10 frames a second), at most fps a second,
 * or every field at fps_high when a viewer asked for it (idle_fps with no signal). Writes an NV12
 * frame into the ring; never waits for a reader. */
void cast_publish(const field_t *f, uint64_t pts_us, int live);
uint64_t cast_now_us(void);
#endif
