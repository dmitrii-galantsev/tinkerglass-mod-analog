// SPDX-License-Identifier: GPL-3.0-or-later
/* Scan-slot simulation adapted from OpenN3Display v0.4.2, Copyright (C) 2026 nitinbngowda. */
#include "../hook/n3_scan_slot.h"
#include <stdio.h>
#include <stdlib.h>

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

typedef struct { uint32_t bw_word, slot0, slot1, t, cur_nf, cur_bw; } l1c_t;

static void l1c_step(l1c_t *l)
{
    l->t++;
    if (l->t % 480u) return;
    const uint32_t s = (l->t / 480u) & 1u;
    l->cur_nf = s ? (l->slot1 & 0xffffu) : (l->slot0 >> 16);
    l->cur_bw = n3_slot_bw(l->bw_word, s);
}

static uint32_t tune(l1c_t *l, uint32_t nf, int det, uint32_t *ms)
{
    const uint32_t nf0 = det ? n3_slot0_nf(l->bw_word, nf, l->cur_nf) : nf;
    const uint32_t lim = n3_tune_wait_ms(nf0 != nf);
    l->slot0 = (l->slot0 & 0xffffu) | (nf0 << 16);
    l->slot1 = (l->slot1 & 0xffff0000u) | nf;
    for (*ms = 0u; *ms < lim && l->cur_nf != nf; (*ms)++) l1c_step(l);
    const uint32_t got = l->cur_nf;
    l->slot0 = (l->slot0 & 0xffffu) | (nf << 16);
    return got;
}

int main(void)
{
    CHECK(n3_slot_bw(0x00050402u, 0u) == 4u && n3_slot_bw(0x00050402u, 1u) == 5u);
    CHECK(n3_slots_differ(0x00050402u) && !n3_slots_differ(0x00040402u));
    for (uint32_t nf = 0x08ecu; nf <= 0x0adfu; nf++) {
        CHECK(n3_slot0_nf(0x00040402u, nf, 0x0a77u) == nf);
        for (uint32_t cur = nf - 2u; cur <= nf + 2u; cur++) {
            uint32_t p = n3_slot0_nf(0x00050402u, nf, cur);
            CHECK(p != nf && p != cur && p >= 0x08ecu && p <= 0x0adfu);
        }
    }
    CHECK(n3_tune_wait_ms(0) == 800u && n3_tune_wait_ms(1) >= 960u);
    for (uint32_t slot = 0u; slot < 2u; slot++)       /* to the other slot at once, and there for its whole turn */
        for (uint32_t ms = 1u; ms < 480u; ms++) CHECK((n3_slot_ms(slot) + ms) / 10u % 96u / 48u == 1u - slot);

    int fast[2] = { 0, 0 }, n = 1000;
    srand(3);
    for (int det = 0; det < 2; det++) {
        for (int k = 0; k < n; k++) {
            l1c_t l = { 0x00050402u, 0x0a000200u, 0x00010856u, (uint32_t)rand() % 960u, 0x0856u, 5u };
            uint32_t nf = 0x08edu + (uint32_t)rand() % 0x1f0u, ms = 0u;
            for (int j = rand() % 1000; j > 0; j--) l1c_step(&l);
            (void)tune(&l, nf + 1u, det, &ms);
            for (int j = rand() % 40; j > 0; j--) l1c_step(&l);
            uint32_t got = tune(&l, nf, det, &ms);
            CHECK(got == nf && ms < n3_tune_wait_ms(det));
            fast[det] += (l.cur_bw == 5u);
        }
    }
    CHECK(fast[1] == n && fast[0] > n / 4 && fast[0] < 3 * n / 4);
    if (fails) { printf("%d check(s) failed\n", fails); return 1; }
    printf("n3_scan_slot: OK (20 MHz slot %d/%d before, %d/%d now)\n", fast[0], n, fast[1], n);
    return 0;
}
