// SPDX-License-Identifier: AGPL-3.0-or-later
/* The pixel clock is media0_pll / 10, a PLL with a fraction of 24 bits: 38.4 MHz * (M + F / 2^24) / N / P1 / P2. Only F is
 * written, one word; the kernel's own driver (dji_clk_pll, version 0x20) writes it the same way, without stopping the
 * PLL, and never does after boot (dji,no-change-rate). One step of F is 0.001 ppm. The same PLL is the reference of the
 * DSI link, the front camera's clock and the second display path: they move with it, by no more than crystals differ.
 * Where the registers are comes from the device tree; unless they read as the rate it names, to what a run that was
 * killed may have left, nothing is written. */
#include "trim.h"
#include "../gen/tg_analog_contract.h"
#include <fcntl.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/mman.h>
#include <unistd.h>

#define NODE TG_CLOCK_NODE "/"
enum { FRACTION_ON = 1u << 27 };

static struct { volatile uint32_t *reg; void *map; size_t size; double whole, own; } T;  /* whole: M; own: the fraction of its own rate, below 1 */

/* Big-endian words of a property */
static int words(const char *path, uint32_t *w, int n) {
    uint8_t b[32];
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    const ssize_t got = read(fd, b, sizeof b);
    close(fd);
    if (got != n * 4) return -1;
    for (int i = 0; i < n; i++) w[i] = (uint32_t)b[4 * i] << 24 | (uint32_t)b[4 * i + 1] << 16 | (uint32_t)b[4 * i + 2] << 8 | b[4 * i + 3];
    return 0;
}

int trim_open(void) {
    uint32_t reg[2], shift[4], version, rate, tcxo;
    if (words(NODE "reg", reg, 2) || words(NODE "dji,reg-shift", shift, 4) || words(NODE "dji,clk-version", &version, 1) ||
        words(NODE "dji,def-rate", &rate, 1) || words(TG_CLOCK_REFERENCE, &tcxo, 1) || version != TG_CLOCK_VERSION || !tcxo ||
        access(NODE TG_CLOCK_FIXED, F_OK) != 0 || (reg[0] & 0xfff) || reg[1] < 16 || reg[1] > 0x10000 || (shift[0] & 3) ||
        shift[0] > reg[1] - 16 || shift[2] != shift[0] + 8 || shift[3] != shift[0] + 12) {
        fprintf(stderr, "trim: no PLL as expected in the device tree\n");
        return -1;
    }
    const int fd = open(TG_CLOCK_MEM, O_RDWR | O_SYNC | O_CLOEXEC);
    void *m = fd < 0 ? MAP_FAILED : mmap(NULL, reg[1], PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)reg[0]);
    if (fd >= 0) close(fd);
    if (m == MAP_FAILED) { perror("trim: " TG_CLOCK_MEM); return -2; }
    volatile uint32_t *r = (volatile uint32_t *)((uint8_t *)m + shift[0]);
    const uint32_t a = r[0], f = r[2] & 0xffffff;
    const uint32_t M = a & 0xfff, N = a >> 12 & 0x3f, P1 = a >> 18 & 7, P2 = a >> 21 & 7;
    /* its own rate is the device tree's, whatever a run that was killed left in F */
    const double own = N && P1 && P2 ? (double)rate * N * P1 * P2 / tcxo - M : -1;
    const double now = N && P1 && P2 ? (double)tcxo * (M + f / 16777216.0) / N / P1 / P2 : 0;
    const double span = (M + own) * TRIM_SPAN * 1e-6;       /* M stays as it is over the whole range */
    if (!(a & FRACTION_ON) || own < span || own > 1 - span || fabs(now / rate - 1) > 2 * TRIM_SPAN * 1e-6) {
        fprintf(stderr, "trim: the PLL reads %08x %08x, not %u Hz: left alone\n", a, r[2], rate);
        munmap(m, reg[1]);
        return -1;
    }
    T.reg = r; T.map = m; T.size = reg[1]; T.whole = M; T.own = own;
    trim_own();                         /* a run that was killed may have left it moved */
    return 0;
}

static void put(double ppm) {
    if (!T.reg) return;
    const double f = ((T.whole + T.own) * (1 + ppm * 1e-6) - T.whole) * 16777216.0;
    if (f < 0 || f >= 16777215.5) return;
    const uint32_t was = T.reg[2], is = (was & 0xff000000u) | (uint32_t)lround(f);
    if (is != was) T.reg[2] = is;
}

static double g_base = TG_CLOCK_BASE_PPM;
void trim_base(double ppm) { if (fabs(ppm) + TRIM_MOST <= TRIM_SPAN) g_base = ppm; }
void trim_set(double ppm) { if (fabs(ppm) <= TRIM_MOST) put(g_base + ppm); }
void trim_own(void) { put(0); }

void trim_close(void) {
    if (!T.reg) return;
    trim_own();
    munmap(T.map, T.size);
    T.reg = NULL;
}

int trim_back(void) { const int rc = trim_open(); if (rc == 0) trim_close(); return rc; }
