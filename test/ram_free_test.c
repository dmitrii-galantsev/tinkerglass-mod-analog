// SPDX-License-Identifier: AGPL-3.0-or-later
/* Only memory the kernel hands out may be looked at through /dev/mem: nothing it calls reserved, however the parts lie */
#include <stdio.h>
#include "../view/ram_free.h"

static int g_fails;
static void check(const char *name, const char *text, const uint64_t want[][2], int wants) {
    uint64_t r[8][2];
    FILE *f = fmemopen((void *)(uintptr_t)text, strlen(text), "r");
    const int n = ram_free(f, r, 8);
    fclose(f);
    int ok = n == wants;
    for (int i = 0; ok && i < n; i++) ok = r[i][0] == want[i][0] && r[i][1] == want[i][1];
    if (ok) return;
    g_fails++;
    printf("FAIL %s: %d parts", name, n);
    for (int i = 0; i < n; i++) printf(" %llx-%llx", (unsigned long long)r[i][0], (unsigned long long)r[i][1]);
    printf("\n");
}

int main(void) {
    check("parts inside", "00000000-3fffffff : System RAM\n  00080000-00ffffff : Kernel code\n  01000000-0100ffff : reserved\n"
          "  01200000-01ffffff : Kernel data\n  10000000-1fffffff : reserved\nf0000000-f000ffff : a device\n",
          (const uint64_t[][2]){ { 0x1010000, 0x1200000 }, { 0x2000000, 0x10000000 }, { 0x20000000, 0x40000000 } }, 3);
    check("parts within parts, and over each other", "40000000-7fffffff : System RAM\n  48000000-4fffffff : reserved\n    49000000-490fffff : more\n"
          "  4c000000-57ffffff : reserved\n  50000000-500fffff : reserved\n",
          (const uint64_t[][2]){ { 0x40000000, 0x48000000 }, { 0x58000000, 0x80000000 } }, 2);
    check("reserved to the end, and past it", "00000000-0fffffff : System RAM\n  08000000-0fffffff : reserved\n20000000-2fffffff : System RAM\n  28000000-3fffffff : reserved\n",
          (const uint64_t[][2]){ { 0x100000, 0x8000000 }, { 0x20000000, 0x28000000 } }, 2);
    check("reserved from the first byte", "20000000-2fffffff : System RAM\n  20000000-20ffffff : reserved\n", (const uint64_t[][2]){ { 0x21000000, 0x30000000 } }, 1);
    check("small pieces between", "00000000-0fffffff : System RAM\n  00200000-002fffff : reserved\n  00380000-0fffffff : reserved\n", (const uint64_t[][2]){ { 0x100000, 0x200000 } }, 1);
    check("devices only", "00000000-0fffffff : a device\n  00000000-0000ffff : its part\n", NULL, 0);
    check("addresses hidden from us", "00000000-00000000 : System RAM\n  00000000-00000000 : Kernel code\n", NULL, 0);
    check("nothing", "\n", NULL, 0);
    if (g_fails) printf("%d failed\n", g_fails); else printf("ok\n");
    return g_fails != 0;
}
