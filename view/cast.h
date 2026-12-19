// SPDX-License-Identifier: AGPL-3.0-or-later
/* cast.h: the clean analog picture for Screen Cast, published in a shared-memory ring (contract "cast"). */
#ifndef ANALOG_CAST_H
#define ANALOG_CAST_H
#include <stdint.h>
#include "screen.h"

/* socket_path: a Unix stream socket to listen on for Screen Cast (run/analog/cast.sock).
 * wide: 16:9 picture shape (640x360); else 4:3 / Native 2x (640x480). src_w x src_h: the picture's
 * size. 0 once listening, -1 when the socket cannot be opened (the picture runs on without it). */
int  cast_open(const char *socket_path, int wide, int src_w, int src_h);
void cast_close(void);
/* 1 while a Screen Cast client is connected: when 0, cast_publish does nothing. */
int  cast_wanted(void);
/* One completed field of the clean picture (no UI, HUD or menus), at most fps (or idle_fps with no
 * signal) a second. Copies a downscaled NV12 frame into the ring; never waits for a reader. */
void cast_publish(const screen_buf_t *b, int src_w, int src_h, uint64_t pts_us, int live);
uint64_t cast_now_us(void);
#endif
