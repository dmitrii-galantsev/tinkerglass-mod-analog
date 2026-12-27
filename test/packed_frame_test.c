// SPDX-License-Identifier: AGPL-3.0-or-later
/* The AP writes a complete packed USB frame to a fixed output allocation. */
#include <assert.h>
#include "../view/iq_pack.h"

static void check(uint32_t fmt, uint32_t request, uint32_t overhead, uint32_t width, uint32_t cap)
{
    uint32_t n = request;
    const uint32_t bytes = iqp_packed_frame(fmt, &n);
    /* Independent byte calculation, wide even for a full-width request. */
    uint64_t want = request ? request : 32752u;
    want = ((want * width + overhead) / 1024u) * 1024u;
    if (want < 1024u) want = 1024u;
    if (want > cap) want = cap;
    assert(bytes == want && bytes <= 65536u);
    assert(n <= UINT16_MAX && n * width + overhead == bytes);
    assert(iqp_payload_fits(fmt, n, bytes));
    assert(iqp_payload_fits(fmt, n / 2, bytes));
    assert(!iqp_payload_fits(fmt, n, bytes - 1));
}

static void all_formats(uint32_t request)
{
    check(IQP_FMT_PHASE8, request, 16, 1, 65536);
    check(IQP_FMT_PH8X2, request, 20, 2, 65536);
    check(IQP_FMT_IQ8X4, request, 16, 8, 31744);
}

int main(void)
{
    for (uint32_t n = 0; n <= UINT16_MAX; n++) all_formats(n);
    all_formats(65536u);
    all_formats(0x80000000u);
    all_formats(UINT32_MAX);
    assert(!iqp_payload_fits(IQP_FMT_IQ8_MRC4, IQP_SMALL_N, IQP_SMALL_BYTES));
    assert(!iqp_payload_fits(0, 1, 1024));
    return 0;
}
