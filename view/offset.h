// SPDX-License-Identifier: AGPL-3.0-or-later
/* offset.c: the receiver's DC offset. Left in, it beats with the picture (fine ripples whose width
 * follows the brightness). Of the radio's own correction radio.c leaves the slow part on; what stays of the offset
 * after that is measured here and taken out of the phases. */
#ifndef ANALOG_OFFSET_H
#define ANALOG_OFFSET_H
#include <stdint.h>

#define OFFSET_BLOCK 8192               /* samples at most: a frame, 0.53 ms */

/* Corrects n phase bytes, and follows the offset on the way. d: the offset (I, Q) as a part of the
 * signal's amplitude. Each antenna has its own. With `measure` 0 (no picture, so noise) it only corrects by what it knows. */
void offset_remove(uint8_t *ph, int n, int ant, int measure, float d[2]);
/* The same in two steps, for a caller that hands the corrected bytes on between them: measuring takes as long as all
 * the rest of a block's cleaning, in one block of eight, and the picture's rows need not wait for it. offset_map corrects
 * raw into ph (which may be raw) by what is known; offset_measure then follows the offset with the block's bytes as they
 * came, all of them in one call, and the next block is corrected by it (measured on a recording, 2026-12-18: 1.6 % of
 * the blocks then differ, by one step of 256 a turn). While offset_known is 0 every block moves the offset, and far: there
 * offset_measure comes first, as in offset_remove. */
void offset_map(const uint8_t *raw, uint8_t *ph, int n, int ant);
void offset_measure(const uint8_t *raw, int n, int ant, int measure, float d[2]);
int offset_known(int ant);
void offset_forget(int ant);
/* The gain changed: the offset, as a part of the signal, is another one; each antenna learns it again quickly */
void offset_regain(void);
#endif
