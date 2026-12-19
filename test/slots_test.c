// SPDX-License-Identifier: AGPL-3.0-or-later
/* field_slot_free (view/fields.h): Screen Cast's copy keeps its field's slot until it is done, so the decoder does not
 * begin a field there; without a copy only the scaler's lag counts. */
#include <stdio.h>
#include "../view/fields.h"

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

int main(void) {
    CHECK(field_slot_free(0, 0, 0, 0) && field_slot_free(2, 0, 0, 0) && !field_slot_free(3, 0, 0, 0));
    CHECK(field_slot_free(5, 4, 1, 3) && !field_slot_free(6, 4, 1, 3) && field_slot_free(6, 4, 0, 3));
    CHECK(!field_slot_free(7, 4, 1, 3) && field_slot_free(7, 5, 1, 5));
    CHECK(field_slot_free(1u, 0xffffffffu, 1, 0xffffffffu) && !field_slot_free(1u, 0xffffffffu, 1, 0xfffffffeu));   /* wraps */
    if (fails) return 1;
    puts("slots: ok");
    return 0;
}
