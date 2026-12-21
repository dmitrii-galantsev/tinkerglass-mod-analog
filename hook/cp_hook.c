// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * cp_hook.c — Volatile Sparrow2 CP (624 MHz Cortex-M7) offload hook: the four antennas combined into 8-bit I/Q (cp_mrc4.h).
 *
 * Loaded into free CP ITCM (0x0006e500, 6,912 B) by view/load.c via a 1-word branch patch in CP
 * FreeRTOS Idle (0x00004118). 100% volatile RAM; leaving analog reloads stock firmware.
 */
#include "../gen/tg_analog_contract.h"
#include <stdint.h>
#include <stddef.h>
#include "cp_offload.h"
#include "cp_mrc4.h"
#include "../view/fastgain.h"
#define HB_FN static inline __attribute__((unused))
#include "../view/headband.h"

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define SCB_DCIMVAC   0xe000ef5cu
#define SCB_DCCISW    0xe000ef74u
#define MPU_RNR       0xe000ed98u
#define MPU_RBAR      0xe000ed9cu
#define MPU_RASR      0xe000eda0u
#define COREDEBUG_DEM 0xe000edfcu
#define DWT_CTRL      0xe0001000u
#define DWT_CYCCNT    0xe0001004u
#define DWT_LAR       0xe0001fb0u

static cp_mrc4_t g_mrc __attribute__((aligned(32)));
#define mrc_reset cp_mrc4_reset

/* Clean+invalidate entire 8 KiB L1D (64 sets x 4 ways = 256 ops vs 4088 line invalidates) */
static __attribute__((noinline, minsize)) void cp_dcache_flush_all(void)
{
    __asm__ volatile("dsb sy" ::: "memory");
    for (uint32_t w = 0u; w < 4u; w++)
        for (uint32_t s = 0u; s < 64u; s++)
            REG32(SCB_DCCISW) = (w << 30) | (s << 5);
    __asm__ volatile("dsb sy\n\tisb sy" ::: "memory");
}

static __attribute__((noinline, minsize)) void cp_mpu_r10_set(int enable)
{
    REG32(MPU_RNR) = 10u;
    if (enable) {
        REG32(MPU_RBAR) = 0x73200000u | 0x10u | 10u;
        REG32(MPU_RASR) = 0x13028329u;  /* 2 MiB, SRD=0x83 -> caches ONLY 0x73280000..0x733bffff */
    } else {
        REG32(MPU_RASR) = 0u;
    }
    __asm__ volatile("dsb sy\n\tisb sy" ::: "memory");
}

static __attribute__((noinline, minsize)) void cp_init_mpu_dwt(void)
{
    cp_dcache_flush_all();
    cp_mpu_r10_set(0);

    /* R12: 0x61180000..0x611fffff (512 KiB) -> L1 D-Cached Write-Back WA (CP .bss + CP_OUT_ADDR) */
    REG32(MPU_RNR)  = 12u;
    REG32(MPU_RBAR) = 0x61180000u | 0x10u | 12u;
    REG32(MPU_RASR) = 0x030b0025u;

    /* R13 (overrides R12): 0x611ff000..0x611fffff (4 KiB cp_ctrl_t) -> Strictly Non-Cacheable */
    REG32(MPU_RNR)  = 13u;
    REG32(MPU_RBAR) = (CP_CTRL_ADDR & ~0xfffu) | 0x10u | 13u;
    REG32(MPU_RASR) = 0x13080017u;

    __asm__ volatile("dsb sy\n\tisb sy" ::: "memory");

    REG32(COREDEBUG_DEM) |= (1u << 24);
    REG32(DWT_LAR)        = 0xc5acce55u;
    REG32(DWT_CTRL)      |= 1u;
}

static __attribute__((noinline)) void cp_stream(void)
{
    cp_stream_t *const m = (cp_stream_t *)(uintptr_t)CP_STREAM_ADDR;
    const uint32_t base = m->base, len = m->len, ptr = m->ptr, dc = m->dc;
    const uint32_t stride = (m->flags & CP_FLG_STRIDE4) ? 4u : 2u, step = 4u * stride, need = IQP_SMALL_N * step;
#if TG_CP_LAYOUT == 2
    const uint32_t out = m->out;
    /* R11: the 64 KiB of registers with the ring's write pointer, as a device. Not known to be open to this core in the stock map,
     * unlike on the Goggles 3; nothing else uses the region (OpenN3Display puts RAM there) */
    REG32(MPU_RNR)  = 11u;
    REG32(MPU_RBAR) = (ptr & ~0xffffu) | 0x10u | 11u;
    REG32(MPU_RASR) = 0x1301001fu;
    __asm__ volatile("dsb sy\n\tisb sy" ::: "memory");
#else
    const uint32_t out = CP_OUT_ADDR;
#endif
    uint32_t off = m->off, k = 0u, lost = 0u, up = 0u, pos = 0u, fresh = 0u, at = off, have = 0u;
    for (;;) {
        for (;;) {
            if (m->stop) return;
            const uint32_t wr = REG32(ptr) - base;
            if (wr >= len) continue;
            /* added up, not the distance in the ring: that starts again every 3 ms, and while no slot is free more can go by */
            have += wr >= at ? wr - at : wr + len - at;
            at = wr;
            /* a cache line more than needed: the one being written is not read */
            if (have >= need + 64u && k - m->freed < CP_STREAM_SLOTS) break;
        }
        if (have > len / 4u * 3u) {
            const uint32_t skip = (have - len / 4u) / need;
            lost += skip * IQP_SMALL_N;
            off = (off + skip * need) % len;
            have -= skip * need;
            continue;
        }
        const uint32_t t0 = REG32(DWT_CYCCNT), s = k % CP_STREAM_SLOTS;
        uint8_t *const dst = (uint8_t *)(uintptr_t)(out + s * IQP_SMALL_BYTES + sizeof(struct iqp_frame_hdr) + IQP_IQ8_MRC4_PRELUDE);
        uint32_t full = 0u, looked = 0u, full2 = 0u, looked2 = 0u, one = (len - off) / step;
        if (one > IQP_SMALL_N) one = IQP_SMALL_N;
        pos += lost;
        const uint32_t changes = m->fresh;
        __asm__ volatile("dmb sy" ::: "memory");
        hb_marks_t mark = { m->look_from, m->look_to, m->fresh_from, changes != fresh };
        const uint32_t how = hb_how(&mark, pos, IQP_SMALL_N);
        if (!mark.fresh) fresh = changes;
        pos += IQP_SMALL_N;
        cp_mpu_r10_set(1);
        /* a few samples say too little for weights of their own */
        g_mrc.how = one < 512u ? CP_W_KEEP : how;
        uint32_t pk = cp_mrc4_run(&g_mrc, (const uint32_t *)(uintptr_t)(base + off), one, stride, dc, up, FG_TOP >> 4, dst, &full, &looked);
        if (one < IQP_SMALL_N) {
            /* the ring's end lies in it */
            g_mrc.how = IQP_SMALL_N - one < 512u ? CP_W_KEEP : how;
            const uint32_t pk2 = cp_mrc4_run(&g_mrc, (const uint32_t *)(uintptr_t)base, IQP_SMALL_N - one, stride, dc, up, FG_TOP >> 4,
                                             dst + 2u * one, &full2, &looked2);
            if (pk2 > pk) pk = pk2;
        }
        cp_mpu_r10_set(0);
        cp_dcache_flush_all();
        cp_piece_t *const p = &m->p[s];
        p->peak = pk; p->full = full + full2; p->looked = looked + looked2; p->up = up; p->lost = lost; p->how = how;
        for (int a = 0; a < 4; a++) p->ant_p[a] = (uint32_t)g_mrc.p[a];
        lost = 0u;
        up = cp_up(pk >> 4);
        off += need;
        have -= need;
        if (off >= len) off -= len;
        const uint32_t took = REG32(DWT_CYCCNT) - t0;
        if (took > m->most) m->most = took;
        __asm__ volatile("dsb sy" ::: "memory");
        m->made = ++k;
    }
}

#if TG_CP_LAYOUT == 2
/* A stack of its own, the idle task's may be small: the rest of the .bss page, up to the control page */
__attribute__((noreturn, used, minsize)) void cp_hook_main(void);
__attribute__((section(".text.entry"), naked, noreturn, used))
void cp_hook_idle(void)
{
    __asm__ volatile("movw r0, #0xf000\n\tmovt r0, #0x611f\n\tmov sp, r0\n\tb.w cp_hook_main\n\t");
}
_Static_assert(CP_CTRL_ADDR == 0x611ff000u, "the stack's top");
_Static_assert(sizeof(cp_mrc4_t) < 2048u, "leaves the stack 2 KiB of the page");
void cp_hook_main(void)
#else
__attribute__((section(".text.entry"), noreturn, used))
void cp_hook_idle(void)
#endif
{
    extern uint32_t __cp_bss_start, __cp_bss_end;
    for (uint32_t *p = &__cp_bss_start; p < &__cp_bss_end; p++) *p = 0u;

    cp_init_mpu_dwt();
    mrc_reset(&g_mrc);

    cp_ctrl_t *const c = (cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR;
    c->done_seq     = 0u;
    c->last_cycles  = 0u;
    c->out_peak     = 0u;
    c->out_full     = 0u;
    c->out_looked   = 0u;
    for (int i = 0; i < 4; i++) c->ant_p[i] = 0u;
    c->cp_heartbeat = 1u;
    __asm__ volatile("dsb sy" ::: "memory");
    c->cp_ready     = CP_READY_MAGIC;

    uint32_t last_done = 0u;
    uint32_t idle_spins = 0u;

    for (;;) {
        if (c->magic == CP_CTRL_MAGIC) {
            const uint32_t req = c->req_seq;
            if (req != last_done) {
                __asm__ volatile("dmb sy" ::: "memory");
                const uint32_t t0 = REG32(DWT_CYCCNT);
                const uint32_t op = c->op;
                if (op == CP_OP_RESET) {
                    cp_mrc4_reset(&g_mrc);
                } else if (op == CP_OP_STREAM) {
                    cp_stream();
                }
                c->last_cycles = REG32(DWT_CYCCNT) - t0;
                c->cp_heartbeat++;
                __asm__ volatile("dsb sy" ::: "memory");
                last_done   = req;
                c->done_seq = req;
                idle_spins  = 0u;
                continue;
            }
#if TG_CP_LAYOUT == 2
            /* never asleep: nothing wakes this core for the next job (analog-n3) */
            for (uint32_t w = 0u; w < 64u; w++) __asm__ volatile("nop" ::: "memory");
            continue;
#endif
            if (c->active_hint && idle_spins < 200000u) {
                idle_spins++;
                __asm__ volatile("nop" ::: "memory");
                continue;
            }
        }
        c->cp_heartbeat++;
#if TG_CP_LAYOUT == 2
        for (uint32_t w = 0u; w < 64u; w++) __asm__ volatile("nop" ::: "memory");
        continue;
#endif
        __asm__ volatile("wfi" ::: "memory");
        idle_spins = 0u;
    }
}
