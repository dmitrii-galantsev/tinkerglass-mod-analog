// SPDX-License-Identifier: AGPL-3.0-or-later
/* The decoder's ring of growing fields (view.c): when the next one may begin */
#ifndef ANALOG_FIELDS_H
#define ANALOG_FIELDS_H

#define FIELDS 3

/* begun, taken: fields begun by the decoder and finished by the scaler. casting: Screen Cast still copies field `cast`,
 * whose slot the next field would take once FIELDS more have begun. */
static inline int field_slot_free(unsigned begun, unsigned taken, int casting, unsigned cast) {
    if (begun - taken >= FIELDS) return 0;
    return !casting || begun - cast < FIELDS;
}
#endif
