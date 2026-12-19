// SPDX-License-Identifier: AGPL-3.0-or-later
/* Where the kernel's own pages can lie, from /proc/iomem: "System RAM" without what is marked inside it (the kernel, reserved
 * parts). Reading a reserved part through /dev/mem can stop the goggles: nothing but these ranges is looked at. */
#ifndef ANALOG_RAM_FREE_H
#define ANALOG_RAM_FREE_H
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define RAM_LEAST 0x100000u     /* smaller pieces, and the first MiB, are left out: no 32 KiB in a row come from there */

static inline int ram_add(uint64_t r[][2], int n, int most, uint64_t from, uint64_t to)
{
    if (from < RAM_LEAST) from = RAM_LEAST;
    if (n >= most || to <= from || to - from < RAM_LEAST) return n;
    r[n][0] = from; r[n][1] = to;
    return n + 1;
}

/* Pairs of begin and end (the first byte after); returns how many */
static inline int ram_free(FILE *f, uint64_t r[][2], int most)
{
    char l[200];
    int n = 0, in = 0;
    uint64_t at = 0, end = 0;
    while (fgets(l, sizeof l, f)) {
        unsigned long long a, b;
        char name[120];
        if (sscanf(l, " %llx-%llx : %119[^\n]", &a, &b, name) != 3) continue;
        if (l[0] != ' ') {
            if (in) n = ram_add(r, n, most, at, end);
            in = !strcmp(name, "System RAM");
            at = a; end = (uint64_t)b + 1;
        } else if (in) {                /* at any depth: what is inside a part lies in it already */
            if (a > at) n = ram_add(r, n, most, at, a < end ? a : end);
            if ((uint64_t)b + 1 > at) at = (uint64_t)b + 1;
        }
    }
    return in ? ram_add(r, n, most, at, end) : n;
}
#endif
