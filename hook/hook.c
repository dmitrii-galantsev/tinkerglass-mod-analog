// SPDX-License-Identifier: MIT
// Copyright (c) 2026 LAP87 and contributors (https://github.com/LAP87/OpenDJI, sdr/s2_ap_hook.c)
/*
 * The receive hook: a task of ours in the radio's application core (Sparrow2, Cortex-M7), which sends
 * the receiver's samples over a USB channel the firmware leaves unused. Goggles 3, fw 01.00.1600.
 *
 * view/load.c puts it into free instruction RAM at 0x51000 and into the firmware's list of start
 * functions in place of omc_init, which it calls. Its data lives where the boot loader was. It only
 * receives: writes to the transmitter and to the cores' release registers are refused.
 *
 * Reduced from OpenDJI's hook to what view/radio.c uses; the protocol is the same, so OpenDJI's
 * s2_usb3_ctl works with it (ping, read, tune, streampk with under 65536 frames, restore).
 */
#include <stdint.h>
#include <stddef.h>
#include "../gen/tg_analog_contract.h"

#include "../view/iq_pack.h"
#include "../view/antenna.h"
#include "../view/fastgain.h"
#define HB_FN __attribute__((noinline, minsize)) static
#if TG_TUNE_LAYOUT == 2
#pragma clang diagnostic ignored "-Wunused-function"
#pragma clang diagnostic ignored "-Wunused-variable"
#endif
#include "../view/headband.h"
#include "cp_mrc4.h"
#include "cp_offload.h"
#if TG_TUNE_LAYOUT == 2
#include "n3_scan_slot.h"
#endif
#include "iq_pack_lut.h"

typedef int      (*omc_init_fn)(void);
typedef int      (*kal_task_create_fn)(void **handle, const void *attr);
typedef void     (*vtask_delay_fn)(uint32_t ticks);
typedef uint32_t (*xtask_tick_fn)(void);
typedef void    *(*dev_find_name_fn)(const char *name);
typedef void    *(*dev_open_id_fn)(uint32_t dev_id, uint16_t flags);
typedef int      (*dev_read_fn)(void *dev, uint32_t off, void *buf, uint32_t len);
typedef int      (*dev_write_fn)(void *dev, uint32_t off, const void *buf, uint32_t len);

/* The firmware's functions (Thumb: bit 0 set), per platform in contract.json ("radio"). */
#define STOCK_OMC_INIT   ((omc_init_fn)TG_SYMBOLS_OMC_INIT)
#define KAL_TASK_CREATE  ((kal_task_create_fn)TG_SYMBOLS_KAL_TASK_CREATE)
#define VTASK_DELAY      ((vtask_delay_fn)TG_SYMBOLS_VTASK_DELAY)
#define XTASK_GET_TICK   ((xtask_tick_fn)TG_SYMBOLS_XTASK_GET_TICK)
#define DEV_FIND_NAME    ((dev_find_name_fn)TG_SYMBOLS_DEV_FIND_NAME)
#define DEV_OPEN_ID      ((dev_open_id_fn)TG_SYMBOLS_DEV_OPEN_ID)
#define DEV_READ         ((dev_read_fn)TG_SYMBOLS_DEV_READ)
#define DEV_WRITE        ((dev_write_fn)TG_SYMBOLS_DEV_WRITE)

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
/* What runs once a request or less: small instead of fast, the image has 24 KiB */
#define COLD __attribute__((noinline, minsize))

/* Cortex-M7 MPU registers */
#define MPU_RNR   0xe000ed98u
#define MPU_RBAR  0xe000ed9cu
#define MPU_RASR  0xe000eda0u

/* The receiver's sample dump: its engine, and its control word in the physical layer core's RAM */
#define L1C_DUMP_BASE_PTR  TG_RADIO_L1C_DUMP_BASE_PTR
#define L1C_RXDFE_DUMP_CTL TG_RADIO_L1C_RXDFE_DUMP_CTL
#define IQ_DUMP_FALLBACK   TG_RADIO_IQ_DUMP_FALLBACK

#define ODJI_MAGIC           0x494a444fu
#define CMD_PING             1u
#define CMD_READ_MEM         4u     /* a0 address, a1 bytes */
#define CMD_W32_BATCH        8u     /* a0 pairs of address and value behind the request */
#define CMD_TUNE_5G          9u     /* a0 channel number */
#define CMD_RESTORE_DIGITAL  14u
#define READ_MAX             0x00100000u

/* The O4 search's channels and what is tuned, per platform in contract.json ("tune"). Layout 1
 * (Goggles 3): five words, channel in the low 16 bits of cur_nf. Layout 2 (Goggles N3): the scan
 * word and two slot words, channel in the high 16 bits of cur_nf (from analog-n3). */
#define TUNE_LAYOUT          TG_TUNE_LAYOUT
#define PK_N3                (TG_CP_LAYOUT == 2)     /* its USB requests, where the CP writes, what it reports */
#define TUNE_CUR_NF          TG_TUNE_CUR_NF
#define TUNE_CUR_NF_SHIFT    TG_TUNE_CUR_NF_SHIFT
#define TUNE_SCAN_BW         TG_TUNE_SCAN_BW
#define TUNE_SLOT_A          TG_TUNE_SLOT_A
#define TUNE_SLOT_BW         TG_TUNE_SLOT_BW
#define TUNE_SLOT_B          TG_TUNE_SLOT_B
#define TUNE_SLOT_B_BW       TG_TUNE_SLOT_B_BW
static const uint32_t tune_stock[5] = TG_TUNE_STOCK;
static inline uint32_t tune_cur_nf(void) { return (REG32(TUNE_CUR_NF) >> TUNE_CUR_NF_SHIFT) & 0xffffu; }
/* The four receivers: a counter of milliseconds while a window is open (of all four, also those whose radio chip is off),
 * the mean of I^2 + Q^2 over the last one */
#define RXDFE_TICKS(i)       (TG_RXDFE_TICKS_BASE + 0x1000u * (i))
#define RXDFE_POWER(i)       (TG_RXDFE_POWER_BASE + 0x1000u * (i))
/* The O4 search's hold word and receiver-count code words (Goggles 3 only; contract.json "search"). Two branches of
 * L1C's O4 search: its listening and candidate-found states. HOLD sends both to the search's own "keep listening"
 * exit, so it never stops the receiver. The search uses four antennas, but at 20 MHz two: one call computes that
 * for the receivers, so instead the number as configured (the same for O4's detector, which restarts the radio). */
#define SEARCH_HOLD_ON       TG_SEARCH_HOLD
#define SEARCH_BR            TG_SEARCH_BR
#define SEARCH_STOCK_W       TG_SEARCH_STOCK
#define SEARCH_HOLD_W        TG_SEARCH_HOLD_WORD
#define RX_COUNT             TG_SEARCH_RX_COUNT
#define RX_COUNT_STOCK       TG_SEARCH_RX_COUNT_STOCK
#define RX_COUNT_ALL         TG_SEARCH_RX_COUNT_ALL

/* Goggles N3 zero-seize gate flag (contract seize): 1 while the ring streams, 0 during tune/restore */
#if TG_SEIZE_ENABLE
#define SEIZE_FLAG TG_SEIZE_FLAG
#define SCB_DCCMVAC 0xe000ef68u  /* D-cache clean by MVA to PoC */
COLD static void seize_gate(uint32_t on)
{
    REG32(SEIZE_FLAG) = on;
    REG32(SCB_DCCMVAC) = SEIZE_FLAG;   /* in case the AP D-cache holds the flag: L1C must see it */
    __asm__ volatile("dsb sy\n\t" ::: "memory");
}
#else
#define seize_gate(on) ((void)(on))
#endif

struct __attribute__((packed)) odji_req {
    uint32_t magic;
    uint32_t cmd;
    uint32_t a0;
    uint32_t a1;
    uint32_t a2;
    uint32_t a3;
};

struct __attribute__((packed)) odji_rsp {
    uint32_t magic;
    uint32_t cmd;
    uint32_t status;
    uint32_t len;
};

/* kal_task_create's argument */
struct kal_task_attr {
    const char *name;
    void       *stack_buf;
    uint32_t    stack_size;
    uint32_t    priority;
    uint32_t    flags;
    void      (*entry)(void *);
    void       *arg;
    uint32_t    rsv[3];
};

static void    *g_task_handle;
static uint8_t  g_rx_buf[2048];
#if TG_CP_LAYOUT == 2
static uint8_t  g_stream_buf[65536] __attribute__((aligned(32)));     /* the CP writes it through its cache */
#else
static uint8_t  g_stream_buf[65536];
#endif
static uint32_t g_usb_wide;
/* test: the two-antenna frame on this task's own stack, when the firmware gave it one in DTCM (stores in a cycle,
 * nothing taken from the 8 KiB D-cache, the driver's copy 3.5 x cheaper from there) */
#define PK_FAST_LEN 32768u
static uint8_t *g_pk_fast;

static int usb_send_all(void *dev, const uint8_t *src, uint32_t len);

/* Map 0x73000000..0x733fffff (4 MiB SHARERAM/HARQRAM) RW via unused MPU region R12 */
static void map_shareram_mpu_r12(void)
{
    REG32(MPU_RNR)  = 12u;
    REG32(MPU_RBAR) = 0x73000000u | 0x10u | 12u;
    /* XN=1 (bit28), AP=3 full RW (bits26:24), TEX=0 C=0 B=0 S=0, SIZE=21 (4 MiB -> 0x2a), EN=1 */
    REG32(MPU_RASR) = 0x1308002bu;
#if TG_SEIZE_ENABLE
    /* The N3 zero-seize gate flag (L1C DTCM alias at 0x7124fff0) must be uncached: map its 4 KiB
     * page through region R14 normal non-cacheable, or a cached write/eviction hides it from L1C. */
    REG32(MPU_RNR)  = 14u;
    REG32(MPU_RBAR) = (TG_SEIZE_FLAG & ~0xfffu) | 0x10u | 14u;
    REG32(MPU_RASR) = 0x13080017u;      /* XN, AP full, non-cacheable, 4 KiB (SIZE 11), EN */
#endif
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

/* Receive only: no writes to the transmitter or to the cores' reset and release registers */
static int is_write_forbidden(uint32_t addr)
{
    if (addr >= 0x52080000u && addr < 0x520a0000u) return 1; /* TXDFETOP/TXDFE/TXSRP/TXBRP */
    if (addr >= 0x50013150u && addr < 0x50013160u) return 1; /* CP/TX core release regs */
    return 0;
}

static uint32_t get_live_dump_base(void)
{
    uint32_t base = REG32(L1C_DUMP_BASE_PTR);
    if (base < 0x50000000u || base > 0x53000000u || (base & 0xfffu) != 0u) {
        base = IQ_DUMP_FALLBACK;
    }
    return base;
}

/* Receive-only 5 GHz NF band validator (5.13-5.249 GHz & expanded Band 4: 5.4705-5.9695 GHz) */
static int is_valid_nf(uint32_t nf)
{
    if (nf >= 0x0810u && nf <= 0x0887u) return 1; /* 5130.0 .. 5249.0 MHz */
    if (nf >= 0x08ecu && nf <= 0x0adfu) return 1; /* 5470.5 .. 5969.5 MHz (all 48 analog FPV ch) */
    return 0;
}

#if SEARCH_HOLD_ON
/* Let the stock search run again: it is what carries out a tune or a bw change */
static void search_release(void)
{
    if (REG32(SEARCH_BR) == SEARCH_HOLD_W) {
        REG32(SEARCH_BR) = SEARCH_STOCK_W;
        __asm__ volatile("dsb sy\n\t" ::: "memory");
    }
}

/* Hold the search, but only on the channel and bw asked for (waiting up to wait_ms for the
 * radio to get there) and only if the firmware has the word we know. Otherwise nothing is
 * written and the stream runs with pauses. */
static int code_swap(uint32_t addr, uint32_t from, uint32_t to)
{
    if (REG32(addr) != from) return 0;
    REG32(addr) = to;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    return 1;
}
#else
/* Goggles N3: tune_5g_sync holds the search itself (n3_hold) */
static void search_release(void) {}
COLD static void search_hold(uint32_t wait_ms) { (void)wait_ms; }
#endif

static uint32_t g_rx_on;        /* the receivers that were on in the last millisecond, a bit each */
#if SEARCH_HOLD_ON
static uint32_t g_rx_asked;     /* requests since the search was let go */
#endif

/* The number of receivers, the bandwidth and the antennas' path modes are taken when the radio prepares a window, and the
 * next one is already prepared while one is open. Held too early, a window from before a change stays for the whole stream:
 * two antennas silent (their radio chip off, while the counters of all four went on), or every sample in the ring twice and
 * half of them lost. So two windows have to close first, each seen by its counter standing still (for some 8 ms). Measured
 * 2026-12-12 on fresh starts at 20 MHz: after none 0 of 3 right, after one 2 of 4, after two 8 of 8. */
#define WIN_PREPARED 2u
static uint32_t g_win_old;      /* windows that have to close before one can be held */
#if SEARCH_HOLD_ON
/* ms the counter has run, or stood still. Kept from one wait to the next: a pause across both counts once */
static struct { uint32_t was, on, still; } g_win;
COLD static void win_watch(void)
{
    const uint32_t t = REG32(RXDFE_TICKS(0u));
    if (t != g_win.was) { g_win.on++; g_win.still = 0u; }
    else { g_win.on = 0u; if (++g_win.still == 3u && g_win_old) g_win_old--; }
    g_win.was = t;
}
#endif

#if SEARCH_HOLD_ON
COLD static void search_hold(uint32_t wait_ms)
{
    if (REG32(SEARCH_BR) != SEARCH_STOCK_W) return;
    /* with four receivers at 20 MHz: in a window that has all of them on. While streaming there is no time to wait: the
     * stream looks at them every millisecond, and asks again with its next request. But not for ever: held with
     * two is better than the search's pauses. With old windows left, later: some 0.6 s, they have closed by then. */
    const uint32_t all = REG32(RX_COUNT) == RX_COUNT_ALL;
    uint32_t ms = 0u;
    if (wait_ms == 0u) {
        if (++g_rx_asked > (g_win_old ? 40u : 8u)) { g_win_old = 0u; g_win.on = 3u; }
        else g_win.on = g_rx_on == 0x0fu ? 3u : 0u;
    }
    while (((REG32(TUNE_CUR_NF) ^ REG32(TUNE_SCAN_BW)) & 0x00ffffffu) != 0u || g_win_old || (all && g_win.on < 3u)) {
        if (ms++ >= wait_ms) return;
        VTASK_DELAY(1);
        win_watch();
    }
    if (ms > 3u) VTASK_DELAY(35);   /* as in tune_5g_sync */
    REG32(SEARCH_BR) = SEARCH_HOLD_W;
    g_rx_asked = 0u;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
}
#endif

COLD static void pk_cal_align(void);
#if TUNE_LAYOUT == 2
/* L1C2's search changes between its two channel slots every 480 ms: held while a picture is received, free while tuning
 * (held, 2 of 4 tunes after a picture and 5 in a row after a fresh load did not leave their channel, 2026-12-18). The
 * hold is the search's own "same slot" branch. From OpenN3Display, as is the rule when to write it: in the middle of a
 * change it stops the L1 core for good, so only right after a channel was reached and has settled. */
static void n3_hold(uint32_t on)
{
    const uint32_t from = on ? TG_TUNE_HOLD_STOCK : TG_TUNE_HOLD_OURS, to = on ? TG_TUNE_HOLD_OURS : TG_TUNE_HOLD_STOCK;
    if (REG32(TG_TUNE_HOLD_AT) == from) REG32(TG_TUNE_HOLD_AT) = to;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
}
static uint32_t n3_held(void) { return REG32(TG_TUNE_HOLD_AT) == TG_TUNE_HOLD_OURS; }
static uint32_t n3_beside(uint32_t nf) { return is_valid_nf(nf + 1u) ? nf + 1u : nf - 1u; }
static uint32_t g_n3_nf;        /* the channel the goggles asked for: after a tune that failed the radio may be on the one beside it */
static uint32_t n3_wanted(void) { return is_valid_nf(g_n3_nf) ? g_n3_nf : tune_cur_nf(); }
#endif

COLD static uint32_t set_bw_code(uint32_t bw)
{
    search_release();
#if TUNE_LAYOUT == 2
    /* Goggles N3: the bandwidth is the high 16 bits of the scan word (analog-n3), for slot 1 only:
     * slot 0 stays at 10 MHz (n3_bandwidth) */
    const uint32_t cur = REG32(TUNE_SCAN_BW);
    REG32(TUNE_SCAN_BW) = (cur & 0x0000ffffu) | (bw << 16);
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    return REG32(TUNE_SCAN_BW);
#else
    uint32_t w_ab0 = (REG32(TUNE_SCAN_BW) & 0x0000ffffu) | (bw << 16);
    uint32_t w_ac4 = (REG32(TUNE_SLOT_B) & 0x0000ffffu) | (bw << 16);
    uint32_t w_ac8 = (REG32(TUNE_SLOT_B_BW) & 0x0000ffffu) | (bw << 16);
    REG32(TUNE_SCAN_BW)   = w_ab0;
    REG32(TUNE_SLOT_BW)   = bw;
    REG32(TUNE_SLOT_B)    = w_ac4;
    REG32(TUNE_SLOT_B_BW) = w_ac8;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    return REG32(TUNE_SCAN_BW);
#endif
}

COLD static void restore_digital_stock(void)
{
    seize_gate(0);
    search_release();
#if TUNE_LAYOUT == 2
    n3_hold(0u);
    const uint32_t cur = REG32(TUNE_SCAN_BW);
    REG32(TUNE_SCAN_BW) = (cur & 0x0000ffffu) | (5u << 16);
    REG32(TUNE_SLOT_A)  = tune_stock[1];
    REG32(TUNE_SLOT_BW) = tune_stock[2];
#else
    REG32(TUNE_SCAN_BW)   = tune_stock[0];
    REG32(TUNE_SLOT_A)    = tune_stock[1];
    REG32(TUNE_SLOT_BW)   = tune_stock[2];
    REG32(TUNE_SLOT_B)    = tune_stock[3];
    REG32(TUNE_SLOT_B_BW) = tune_stock[4];
#endif
    __asm__ volatile("dsb sy\n\t" ::: "memory");
}

COLD static uint32_t tune_5g_sync(uint32_t nf, uint32_t *out_ms)
{
    seize_gate(0);
    search_release();
#if TUNE_LAYOUT == 2
    if (tune_cur_nf() == nf) {
        /* there already: no change to hold after. Held, all is well; else by way of the channel next to it */
        if (n3_held()) { if (out_ms) *out_ms = 0u; return nf; }
        if (tune_5g_sync(n3_beside(nf), NULL) != n3_beside(nf)) { if (out_ms) *out_ms = 0u; return 0u; }
    }
    pk_cal_align();         /* align 5.8 GHz path modes to 2 */
    n3_hold(0u);            /* the search is what carries out a tune */
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    const uint32_t nf0 = n3_slot0_nf(REG32(TUNE_SCAN_BW), nf, tune_cur_nf());
    const uint32_t wait_ms = n3_tune_wait_ms(nf0 != nf);
    uint32_t w0 = (REG32(TUNE_SLOT_A) & 0x0000ffffu) | (nf0 << 16);
    uint32_t w1 = (REG32(TUNE_SLOT_BW) & 0xffff0000u) | nf;
    REG32(TUNE_SLOT_A)  = w0;
    REG32(TUNE_SLOT_BW) = w1;
#else
    const uint32_t wait_ms = 800u;
    uint32_t bw0 = REG32(TUNE_SCAN_BW) & 0xffff0000u;
    uint32_t bw1 = REG32(TUNE_SLOT_B_BW) & 0xffff0000u;
    uint32_t flg = REG32(TUNE_SLOT_A) & 0x0000ffffu;
    REG32(TUNE_SCAN_BW) = bw0 | nf;
    REG32(TUNE_SLOT_A)  = flg | (nf << 16);
    REG32(TUNE_SLOT_B)  = bw0 | nf;
    REG32(TUNE_SLOT_B_BW) = bw1 | nf;
#endif
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    uint32_t cur = 0u;
    uint32_t ms = 0u;
    for (; ms < wait_ms; ms++) {
        cur = tune_cur_nf();
        if (cur == nf) break;
#if TUNE_LAYOUT == 2
        /* again in case the search counted on at the same moment, or went to the neighbour first */
        if (ms % 40u == 0u) REG32(TG_TUNE_SLOT_MS_AT) = n3_slot_ms((REG32(TG_TUNE_SLOT_NOW_AT) >> 8) & 0xffu);
#endif
        VTASK_DELAY(1);
    }
#if TUNE_LAYOUT == 2
    if (nf0 != nf) {
        REG32(TUNE_SLOT_A) = (REG32(TUNE_SLOT_A) & 0x0000ffffu) | (nf << 16);
        __asm__ volatile("dsb sy\n\t" ::: "memory");
    }
#endif
    if (cur == nf && ms > 0u) {
        VTASK_DELAY(35); /* RFIC PLL/AGC stays muted ~15-30 ms after CUR_NF updates */
#if TUNE_LAYOUT == 2
        n3_hold(1u);
#endif
    }
    if (out_ms) *out_ms = ms;
    return cur;
}

/* ==== Packed continuous stream: one byte per sample (iq_pack.h) ====
 *
 * The ring fills at 122.88 MB/s per antenna and USB carries about 25 MB/s, so the ring
 * cannot be handed to USB as it is. Each sample is reduced to one byte
 * here and sent in frames: 15.36 MB/s at 15.36 MSPS.
 *
 * Measured on a G3 (fw 01.00.1600), 2026-12-07: the core runs at about 620 MHz with both
 * caches off (CCR = 0x00040200; CLIDR/CCSIDR: 8 KiB 4-way D-cache, 32-byte lines), and every
 * stock MPU region is non-cacheable or device, without a background region. So each access
 * to RAM is a bus transaction of roughly 30 cycles: the first packer took 70 cycles per
 * sample for IQ44 (one load, one byte store) and 106 for PHASE8 (one more load, the table),
 * 8.9 and 5.9 MSPS against the 15.36 needed.
 *
 * Hence: the phase table is a constant in ITCM (read in a cycle), output goes out a word
 * at a time, and with IQP_F_CACHED the D-cache is switched on for the duration of the
 * command with the ring and a frame buffer next to it as the only cacheable regions
 * (MPU R13..R15, which stock leaves unused). Stock code keeps running on its own
 * non-cacheable regions and never sees the cache; the ring area is not mapped by any stock
 * region at all.
 */
/* The ring is a whole number of 1 ms subframes: 122880 bytes at bw=4 (the DMA moves 30.72 M
 * words/s), twice that at bw=5 (measured 2026-12-08: 122.1 and 244.2 MB/s), so at bw=5 the
 * 8 subframe ring laps in 4 ms. L1C drives the dump per subframe; with a 1.5 MiB ring
 * (12.8 subframes) the stream measured 14.54 MSPS instead of 15.36 and
 * the video broke once per lap: a pause and a gain transient at every wrap. */
#define PK_SUBFRAME   122880u
/* Where the ring may live. Measured on the G3 with the capture stopped: stock keeps writing 16-bit I/Q to
 * 0x73200000..0x73277fff at 10 MHz (2026-12-07) and to twice that, 0x73200000..0x732effff, at 20 MHz (2026-12-09), and
 * from 0x733c0000 up, inside the "dump area" 0x731d8000..0x733bffff. A ring across stock's part carries its samples in
 * every lap: as 8-bit I/Q of four antennas they were 16 times too loud, torn lines every 4 ms and the gain pulled down.
 * 0x732f0000..0x733bffff is quiet at both: 6 subframes of ring and the frame buffer. */
#define PK_RING_BASE  TG_RING_BASE
#define PK_RING_MS    TG_RING_MS
#define PK_RING_MAX   (PK_RING_MS * PK_SUBFRAME)
#define PK_RING_LEN   g_pk_len
#define PK_OUT_CACHED TG_RING_OUT   /* frame buffer right after the ring, inside R13 (64 KiB) */

#define SCB_CCR       0xe000ed14u
#define SCB_CCSIDR    0xe000ed80u
#define SCB_CSSELR    0xe000ed84u
#define SCB_DCIMVAC   0xe000ef5cu
#define SCB_DCISW     0xe000ef60u
#define SCB_DCCMVAC   0xe000ef68u
#define SCB_DCCISW    0xe000ef74u
#define SCB_CCR_DC    (1u << 16)
#define DEMCR         0xe000edfcu
#define DWT_CTRL      0xe0001000u
#define DWT_CYCCNT    0xe0001004u
#define DWT_LAR       0xe0001fb0u

static uint32_t g_pk_len;       /* ring length of the current or last packed command */
static uint8_t  g_pk_armed;     /* ring left armed by the last packed stream (IQP_F_KEEP) */
static uint32_t g_pk_peak;      /* level of the last full frame */
static uint32_t g_pk_rd;        /* its read offset */
static uint32_t g_pk_stride;    /* ring words per sample it was read with */
static uint32_t g_pk_shift, g_pk_shift_b;     /* b: of the second antenna (IQP_FMT_PH8X2) */
static uint32_t g_pk_sub;       /* ring bytes of a 1 ms subframe at the bw of the stream */
static uint16_t g_pk_seq;

/* ---- Antennas ----
 * With ant mask 0x0f the ring gets one antenna's samples, the best one's. A change of the dump's mask written in the
 * middle of a subframe takes effect, to the sample, at the second boundary after it (measured; 2 of 24 were one
 * late). The frame before the change ends there. */
static struct {
    antenna_t a;
    uint32_t on;            /* the stream chooses */
    uint32_t sent;          /* the antenna of the samples at the read offset */
    uint32_t pending, at;   /* a change on its way, and the ring offset it takes effect at */
    uint32_t sub;           /* the subframe looked at last */
    uint32_t ticks[ANTENNAS];
    uint32_t x[ANTENNAS];   /* the meters as read last */
    uint32_t full;          /* what a meter reads at a peak of ANT_FULL, learnt from the frames (0: not yet) */
    uint32_t comb, mate;    /* IQP_F_COMBINE: the second antenna in the mask (the best itself: none) */
    uint32_t smate, next;   /* the second antenna of the samples at the read offset; of the change pending */
    uint32_t mode[ANTENNAS];/* path modes from the radio's start-up calibration: only antennas of one mode pair as [a b] */
    uint32_t dwell;         /* subframes left before a pair may change again */
    uint32_t miss;          /* receivers whose counter stood still at the last read, a bit each */
} g_pk_ant;
#define ANT_FULL 1650u      /* a peak 2 dB under full scale: 2 to 3 ms later it may clip */

#define DUMP_CTL(mask) (1u | (1u << 8) | ((mask) << 16))
#define PK_DWELL 40u        /* ms a combined pair stays */
/* An antenna's entry in L1C's calibration table, group 2: byte 2 its path mode (2 or 3), the start-up calibration's result
 * (read only; the gain session's static analysis and 10 radio starts, 2026-12-09) */
#define L1C_CAL_MODE(a) (TG_CAL_MODE_G2 + (a) * 0x1cu)

COLD static uint32_t pk_antenna_best(void)
{
    uint32_t x[ANTENNAS];
    for (uint32_t i = 0; i < ANTENNAS; i++) {
        const uint32_t t = REG32(RXDFE_TICKS(i));
        /* 0: it is off. Reads come about once a millisecond, with jitter: two in one tick are a miss, not off (one
         * such took a combined pair's mate for 40 ms, 8 % of frames, 2026-12-09) */
        const uint32_t bit = 1u << i;
        if (t != g_pk_ant.ticks[i]) { x[i] = REG32(RXDFE_POWER(i)) & 0xffffffu; g_pk_ant.miss &= ~bit; }
        else if (!(g_pk_ant.miss & bit)) { x[i] = g_pk_ant.x[i]; g_pk_ant.miss |= bit; }
        else x[i] = 0u;
        g_pk_ant.ticks[i] = t;
        g_pk_ant.x[i] = x[i];
    }
    g_rx_on = (x[0] ? 1u : 0u) | (x[1] ? 2u : 0u) | (x[2] ? 4u : 0u) | (x[3] ? 8u : 0u);
    return antenna_pick(&g_pk_ant.a, x);
}

/* The second antenna of a combined stream: the strongest of the others that does not clip; the one it has stays until
 * another is 1.5 dB better */
COLD static uint32_t pk_antenna_mate(uint32_t best, uint32_t cur)
{
    uint32_t s[ANTENNAS], pick = best;
    for (uint32_t i = 0; i < ANTENNAS; i++) {
        s[i] = (g_pk_ant.mode[i] != g_pk_ant.mode[best]) ? 0u : g_pk_ant.a.over[i] ? (g_pk_ant.x[i] >> 14) + 1u : g_pk_ant.x[i];
        if (i != best && s[i] && (pick == best || s[i] > s[pick])) pick = i;
    }
    if (pick == best) return best;      /* none of its mode on: it alone */
    if (cur != best && s[cur] && s[pick] / 5u * 5u <= (s[cur] / 5u) * 7u) return cur;
    return pick;
}

/* The dump's mask; the ring has the lower antenna of two in the first word of a sample */
static uint32_t pk_antenna_mask(void)
{
    g_pk_ant.next = g_pk_ant.comb ? g_pk_ant.mate : g_pk_ant.a.now;
    return (1u << g_pk_ant.a.now) | (1u << g_pk_ant.next);
}

/* A full frame of one antenna with this peak: what the meters read for a level, so that antenna_pick knows which
 * antennas clip. Only from levels where neither the samples' steps nor clipping bend the ratio. */
static void pk_antenna_scale(uint32_t peak)
{
    const uint32_t x = g_pk_ant.x[g_pk_ant.sent];
    if (peak < 300u || peak > 1400u || x < 4096u) return;
    const uint32_t full = (x >> 8) * ((ANT_FULL * ANT_FULL * 256u) / (peak * peak));   /* x (ANT_FULL / peak)^2 */
    g_pk_ant.full = g_pk_ant.full ? g_pk_ant.full - (g_pk_ant.full >> 4) + (full >> 4) : full;
    g_pk_ant.a.hi = g_pk_ant.full;
    g_pk_ant.a.lo = g_pk_ant.full / 2u;
}

/* Before the ring is armed: the mask to arm it with */
/* Two antennas pair cleanly ([a b] in the ring) only with the same path mode. The mode is the whole part of a delay the
 * radio's start-up I/Q calibration measures, the rest a 4-tap filter; all four come out at 4 +- 0.025 samples, so the
 * mode follows the sign of a tiny offset and differs between antennas and starts (~/goggles-fw/PATH-MODE.md). A mode 3
 * antenna is moved to mode 2 with its filter one tap later: the same delay. Into the result copy too, which the firmware
 * copies into the table again; a radio start brings the calibration back. Forced mode 2 on antenna 1 gave clean pairs
 * at once (2026-12-09). */
#define L1C_CAL_RESULT(a) (TG_CAL_RESULT_G2 + (a) * 0x24u)  /* group 2, + 0x90 receive mode, + 0x94.. taps, + 0xb0 valid */
COLD static void pk_cal_align(void)
{
    for (uint32_t i = 0; i < ANTENNAS; i++) {
        const uint32_t e = REG32(L1C_CAL_MODE(i));
#if PK_N3
        /* The N3 calibrates the two antennas its stock radio uses. The other two get noise for their I/Q correction
         * (+0x10: the imaginary, the real part, Q11; 48 to 205 for the real one, 1799 to 2031 on the first two), marked
         * as valid: Q all but gone, a mirror image as strong as the signal (2026-12-19). Theirs is then none at all */
        const uint32_t iq = REG32(L1C_CAL_MODE(i) + 0x10u);
        const int32_t im = (int16_t)(iq & 0xffffu), re = (int16_t)(iq >> 16);
        if (!(e & 0xffffu) && (re < 1536 || re > 2560 || im < -512 || im > 512)) {
            const uint32_t r = L1C_CAL_RESULT(i);
            if (REG32(r + 0xb0u)) { REG32(r + 0xa4u) = 0u; REG32(r + 0xa8u) = 2048u; }
            REG32(L1C_CAL_MODE(i) + 0x10u) = 2048u << 16;
            g_win_old = WIN_PREPARED;
        }
#endif
        if ((e & 0xffffu) || ((e >> 16) & 0xffu) != 3u) continue;    /* not calibrated, or mode 2 already */
        const uint32_t w1 = REG32(L1C_CAL_MODE(i) + 4u), w2 = REG32(L1C_CAL_MODE(i) + 8u);
        const int32_t c0 = (int16_t)(w1 & 0xffffu), c1 = (int16_t)(w1 >> 16), c2 = (int16_t)(w2 & 0xffffu), c3 = (int16_t)(w2 >> 16);
        const int32_t t3 = c2 + c3;
        if (t3 > 511 || t3 < -512) continue;
        const uint32_t r = L1C_CAL_RESULT(i);
        if ((REG32(r + 0x90u) & 0xffu) == 3u && REG32(r + 0xb0u)) {
            REG32(r + 0x90u) = (REG32(r + 0x90u) & ~0xffu) | 2u;
            REG32(r + 0x94u) = 0u;
            REG32(r + 0x98u) = (uint32_t)c0;
            REG32(r + 0x9cu) = (uint32_t)c1;
            REG32(r + 0xa0u) = (uint32_t)t3;
        }
        REG32(L1C_CAL_MODE(i) + 4u) = (uint32_t)c0 << 16;
        REG32(L1C_CAL_MODE(i) + 8u) = ((uint32_t)c1 & 0xffffu) | (uint32_t)t3 << 16;
        REG32(L1C_CAL_MODE(i)) = (e & ~0xff0000u) | 2u << 16;
        g_win_old = WIN_PREPARED;
    }
}

static uint32_t pk_antenna_start(void)
{
    if (g_pk_ant.comb) pk_cal_align();
    g_pk_ant.a.started = 0u; g_pk_ant.a.now = 2u; g_pk_ant.a.stay = 0u; g_pk_ant.a.turns = 0u;
    g_pk_ant.a.hi = g_pk_ant.a.lo = g_pk_ant.full = 0u;
    for (uint32_t i = 0; i < ANTENNAS; i++) g_pk_ant.a.last[i] = g_pk_ant.a.way[i] = g_pk_ant.a.fell[i] = g_pk_ant.a.over[i] = 0u;
    g_pk_ant.pending = 0u;
    g_pk_ant.sub = 99u;
    g_pk_ant.dwell = 0u;
    for (uint32_t i = 0; i < ANTENNAS; i++) {
        g_pk_ant.ticks[i] = REG32(RXDFE_TICKS(i));
        g_pk_ant.mode[i] = (REG32(L1C_CAL_MODE(i)) >> 16) & 0xffu;
    }
    VTASK_DELAY(2);
    g_pk_ant.sent = pk_antenna_best();
    g_pk_ant.mate = pk_antenna_mate(g_pk_ant.sent, g_pk_ant.sent);
    const uint32_t mask = pk_antenna_mask();
    g_pk_ant.smate = g_pk_ant.next;
    return mask;
}

/* wr: the write offset, sub: bytes of a subframe, len: of the ring */
static void pk_antenna_watch(uint32_t wr, uint32_t sub, uint32_t len)
{
    const uint32_t k = wr / sub, in = wr % sub;
    if (k == g_pk_ant.sub || in < sub / 8u || in > sub * 5u / 8u) return;
    g_pk_ant.sub = k;
    const uint32_t was = g_pk_ant.a.now;
    if (g_pk_ant.pending) return;
    const uint32_t to = pk_antenna_best();
    const uint32_t mate = g_pk_ant.comb ? pk_antenna_mate(to, g_pk_ant.mate) : g_pk_ant.mate;
    if (to == was && mate == g_pk_ant.mate) return;
    /* A pair is combined, so the weaker of the two costs little: it stays PK_DWELL ms, unless both of it fall far below the
     * best (close to the quad they changed up to 87 times a second, each change a seam in the picture, 2026-12-09) */
    if (g_pk_ant.comb) {
        const uint32_t xa = g_pk_ant.x[was], xb = g_pk_ant.x[g_pk_ant.mate], xt = g_pk_ant.x[to];
        if (g_pk_ant.dwell && (xa > xt / 8u || xb > xt / 8u)) { g_pk_ant.dwell--; g_pk_ant.a.now = was; return; }  /* the pick undone */
        g_pk_ant.dwell = PK_DWELL;
    }
    g_pk_ant.mate = mate;
    REG32(L1C_RXDFE_DUMP_CTL) = DUMP_CTL(pk_antenna_mask());
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    g_pk_ant.pending = 1u;
    g_pk_ant.at = ((k + 2u) * sub) % len;
}
/* One D-cache operation on every line of the cache, by set and way (DCISW or DCCISW) */
static void pk_dcache_all(uint32_t reg)
{
    REG32(SCB_CSSELR) = 0u;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    const uint32_t id = REG32(SCB_CCSIDR);
    const uint32_t sets = (id >> 13) & 0x7fffu, ways = (id >> 3) & 0x3ffu;
    for (uint32_t st = 0; st <= sets; st++)
        for (uint32_t w = 0; w <= ways; w++) REG32(reg) = (st << 5) | (w << 30);
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

/* MPU R13: write-back cacheable Normal memory over the ring and the frame buffer (2 MiB
 * at 0x73200000, subregions from the contract: 0x732c0000.. / 0x73280000.. to 0x733bffff).
 * It takes priority over R12, the hook's non-cacheable window on all of SHARERAM. */
static void pk_cache_regions(int on)
{
    __asm__ volatile("cpsid i" ::: "memory");
    REG32(MPU_RBAR) = 0x73200000u | 0x10u | 13u;
    REG32(MPU_RASR) = on ? (uint32_t)TG_RING_MPU_RASR : 0u;
    REG32(MPU_RNR)  = 12u;
    __asm__ volatile("dsb sy\n\tisb sy\n\tcpsie i" ::: "memory");
}

static void pk_cache_on(void)
{
    pk_cache_regions(1);
    if (!(REG32(SCB_CCR) & SCB_CCR_DC)) {
        pk_dcache_all(SCB_DCISW);               /* its contents are undefined until invalidated */
        REG32(SCB_CCR) |= SCB_CCR_DC;
        __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
    }
}

/* Back to how stock runs: cache off and empty, regions gone */
static void pk_cache_off(void)
{
    if (REG32(SCB_CCR) & SCB_CCR_DC) {
        REG32(SCB_CCR) &= ~SCB_CCR_DC;
        __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
        pk_dcache_all(SCB_DCCISW);              /* write back what is dirty, drop everything */
    }
    pk_cache_regions(0);
}

/* Drop [addr, addr + len) from the D-cache so the next reads fetch what the DMA wrote.
 * The ring is never written by this core, so there is nothing dirty to lose. */
static void pk_dcache_invalidate(uint32_t addr, uint32_t len)
{
    const uint32_t end = addr + len;
    for (uint32_t a = addr & ~31u; a < end; a += 32u) REG32(SCB_DCIMVAC) = a;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

/* Write [addr, addr + len) back to RAM, where the USB controller reads it */
static void pk_dcache_clean(uint32_t addr, uint32_t len)
{
    const uint32_t end = addr + len;
    for (uint32_t a = addr & ~31u; a < end; a += 32u) REG32(SCB_DCCMVAC) = a;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

static void pk_cycle_counter_start(void)
{
    REG32(DEMCR)   |= 1u << 24;         /* TRCENA */
    REG32(DWT_LAR)  = 0xc5acce55u;
    REG32(DWT_CTRL) |= 1u;              /* CYCCNTENA */
}

static uint32_t pk_cycles_per_tick(void)
{
    uint32_t t = XTASK_GET_TICK(), guard = 0u;
    while (XTASK_GET_TICK() == t && ++guard < 50000000u) { }
    const uint32_t c0 = REG32(DWT_CYCCNT);
    t = XTASK_GET_TICK();
    guard = 0u;
    while (XTASK_GET_TICK() == t && ++guard < 50000000u) { }
    return REG32(DWT_CYCCNT) - c0;
}

/* Samples after the receive filter, into a ring of PK_RING_LEN */
COLD static void pk_ring_arm(uint32_t base, uint32_t ant_mask)
{
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    seize_gate(0);
    VTASK_DELAY(2);

    REG32(base + 0x38u) = 0u;
    REG32(base + 0x20u) = 0x55aau;
    REG32(base + 0x24u) = 0x00103100u;
    REG32(base + 0x28u) = PK_RING_LEN;
    REG32(base + 0x2cu) = PK_RING_BASE;
    (void)REG32(base + 0x5cu);
    REG32(base + 0x5cu) = 0u;
    REG32(base + 0x30u) = 1u;
    __asm__ volatile("isb sy\n\tdsb sy\n\t" ::: "memory");
    REG32(base + 0x30u) = 0u;

    REG32(L1C_RXDFE_DUMP_CTL + 0x04u) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x08u) = 0xffffu;
    REG32(L1C_RXDFE_DUMP_CTL + 0x0cu) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x10u) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x14u) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x20u) = 0u;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 1u | (1u << 8) | (ant_mask << 16);

    for (uint32_t w = 0; w < 100u; w++) {
        const uint32_t cur = REG32(base + 0x5cu);
        if (cur >= PK_RING_BASE && cur < PK_RING_BASE + PK_RING_LEN) { seize_gate(1); break; }
        VTASK_DELAY(1);
    }
}

/* Until `cycles` after `from`. A round takes more than 4 of them: ends also if the counter stands still. */
static void pk_spin(uint32_t from, uint32_t cycles)
{
    for (uint32_t i = 0; i < cycles / 4u && REG32(DWT_CYCCNT) - from < cycles; i++) { }
}

/* ---- The headband's antennas (view/headband.h) ----
 * The radio's L1 core sets the two switches before each receive window, from a list of antennas that for analog always
 * names the fold-outs. While the search is held no window opens, so a switch stays as it is left here. Its pins are 16 and
 * 17 of the radio's own, and the two are wired the other way round. Only with the small pieces, where CP combines: it has to know. */
#define HB_PINS          0x5200c818u
_Static_assert(HB_SMOOTH == CP_W_SMOOTH && HB_KEEP == CP_W_KEEP && HB_FRESH == CP_W_FRESH, "cp_mrc4.h");
static struct {
    hb_t     h;
    uint32_t side;              /* the one looked at last */
    uint32_t at, len16;         /* the fields, from the last request */
    uint32_t pos;               /* the stream position of the ring's read offset */
    uint32_t armed, base, cps16;    /* a look is due; core cycles in 16 samples */
    uint32_t due, room, due_pos;    /* when, how long it may wait (cycles), and where in the stream that is */
    uint32_t next;              /* not before this position */
    uint32_t stale;             /* requests that may still carry positions of the ring before this one */
    uint32_t gaps;              /* samples of pauses in `pos`: CP counts without them */
    uint32_t looked, used; int32_t gain;    /* for the next frame's report */
} g_hb;

static uint32_t hb_pin(uint32_t side) { return (REG32(HB_PINS) >> side & 1u) ^ side; }     /* 1: the headband's */
static void hb_switch(uint32_t side, uint32_t on)
{
    const uint32_t v = REG32(HB_PINS), bit = 1u << side;
    if (hb_pin(side) == on) return;         /* the word has other pins too: no write that changes nothing */
    REG32(HB_PINS) = (on ^ side) ? v | bit : v & ~bit;
    __asm__ volatile("dsb sy" ::: "memory");
}

/* A new stream: on the fold-outs, as the radio's own windows are. While the search runs the L1 core writes that word */
COLD static void hb_reset(void)
{
#if SEARCH_HOLD_ON
    const uint32_t held = REG32(SEARCH_BR) == SEARCH_HOLD_W;
#else
    const uint32_t held = 0u;
#endif
    for (uint32_t s = 0; s < HB_SIDES; s++) {
        if (held) hb_switch(s, 0u);
        g_hb.h.avg[s] = 0; g_hb.h.n[s] = 0u; g_hb.h.on[s] = 0u;
    }
    g_hb.pos = g_hb.next = g_hb.gaps = 0u;
    g_hb.armed = g_hb.looked = 0u;
}

COLD static void pk_ring_stop(uint32_t base)
{
    hb_reset();
    search_release();
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
    seize_gate(0);          /* after the dump, as OpenN3Display: O4's detector takes the receiver */
    g_pk_armed = 0u;
}

/* Is the ring still the one a packed stream armed? (Any other capture command re-arms it
 * with its own geometry or stops it.) */
static int pk_ring_is_ours(uint32_t base)
{
    const uint32_t wr = REG32(base + 0x5cu);
    return g_pk_armed &&
           REG32(base + 0x28u) == PK_RING_LEN && REG32(base + 0x2cu) == PK_RING_BASE &&
           (REG32(L1C_RXDFE_DUMP_CTL + 0x00u) & 1u) != 0u &&
           wr >= PK_RING_BASE && wr < PK_RING_BASE + PK_RING_LEN;
}

/* The hot loops: 16 samples per round, four ring words in (one cache line at bw=4) and one
 * word out at a time, everything in registers (the stack is uncached RAM too). One instance
 * per format and ring layout. At stride 4 a step of four samples spans two cache lines, and
 * fetching them three steps ahead instead of one took the packer from 21.5 to 19.5 core cycles
 * per sample at bw=5 (measured 2026-12-08, with the whole-cache maintenance of pk_pack).
 * Returns max(|I|, |Q|) over every 16th sample. */
#define PK_BPH(w, sh)  iqp_phase_byte((w), (sh), iqp_phase_lut_rom)

#define PK_SPAN_FN(NAME, STRIDE, BYTE)                                                  \
__attribute__((noinline))                                                               \
static uint32_t NAME(const uint32_t *src, uint32_t rounds, uint32_t shift, uint32_t *dst) \
{                                                                                       \
    uint32_t pk = 0u;                                                                   \
    for (const uint32_t *const end = src + rounds * 16u * (STRIDE); src != end;) {      \
        const uint32_t w = src[0];                                                      \
        IQP_PEAK_UPDATE(pk, w);                                                         \
        for (const uint32_t *const e4 = src + 16u * (STRIDE); src != e4;) {             \
            uint32_t v, acc;                                                            \
            __builtin_prefetch((const uint8_t *)src + ((STRIDE) > 2 ? 192 : 64), 0, 0); \
            if ((STRIDE) > 2) __builtin_prefetch((const uint8_t *)src + 224, 0, 0);     \
            v = src[0];             acc  = BYTE(v, shift);                              \
            v = src[STRIDE];        acc |= BYTE(v, shift) << 8;                         \
            v = src[2 * (STRIDE)];  acc |= BYTE(v, shift) << 16;                        \
            v = src[3 * (STRIDE)];  acc |= BYTE(v, shift) << 24;                        \
            src += 4 * (STRIDE);                                                        \
            *dst++ = acc;                                                               \
        }                                                                               \
    }                                                                                   \
    return pk;                                                                          \
}
PK_SPAN_FN(pk_spanph_1, 1, PK_BPH)
PK_SPAN_FN(pk_spanph_2, 2, PK_BPH)

/* Stride 4 is bw=5's 30.72 Msps (a sample in every second word) taken down to 15.36: each phase is that of the mean of
 * two neighbouring samples, a [1 1] filter against what would fold into the band. At -68 to -74 dB (2026-12-08,
 * interleaved 15 s windows, 4 of 4) it gave less frame to frame grain than 10 MHz, luma and chroma (for example
 * 8.2 and 5.4 against 13.7 and 12.8, sync 99.9 % against 98 %), where plain 20 MHz was erratic; it costs about
 * 0.3 core cycles a sample and left 0.02 to 0.04 % of the samples to ring overruns. */
static inline uint32_t pk_mean2(uint32_t a, uint32_t b)
{
    uint32_t r;
    __asm__("shadd16 %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
}
#define PK_BPH_MEAN(k) PK_BPH(pk_mean2(src[k], src[(k) + 2]), shift)
__attribute__((noinline))
static uint32_t pk_spanph_4(const uint32_t *src, uint32_t rounds, uint32_t shift, uint32_t *dst)
{
    uint32_t pk = 0u;
    for (const uint32_t *const end = src + rounds * 64u; src != end;) {
        const uint32_t w = src[0];
        IQP_PEAK_UPDATE(pk, w);
        for (const uint32_t *const e4 = src + 64u; src != e4;) {
            __builtin_prefetch((const uint8_t *)src + 192, 0, 0);
            __builtin_prefetch((const uint8_t *)src + 224, 0, 0);
            *dst++ = PK_BPH_MEAN(0) | PK_BPH_MEAN(4) << 8 | PK_BPH_MEAN(8) << 16 | PK_BPH_MEAN(12) << 24;
            src += 16;
        }
    }
    return pk;
}


/* Two antennas, each one's phase byte (IQP_FMT_PH8X2): [a b] a sample at bw=4 (stride 2), two of them averaged at bw=5
 * (stride 4), with iq_pack.h's loops in assembly. sab: the shifts, a's in bits 0-7 and b's in bits 8-15. */
__attribute__((noinline))
static void pk_spanp2_2(const uint32_t *src, uint32_t *d, uint32_t *const dend, uint32_t sab)
{
    iqp_ph8x2_loop2(src, (uint16_t *)(void *)d, (uint16_t *)(void *)dend, sab & 0xffu, sab >> 8, iqp_phase_lut_rom);
}
__attribute__((noinline))
static void pk_spanp2_4(const uint32_t *src, uint32_t *d, uint32_t *const dend, uint32_t sab)
{
    iqp_ph8x2_loop4(src, (uint16_t *)(void *)d, (uint16_t *)(void *)dend, sab & 0xffu, sab >> 8, iqp_phase_lut_rom);
}
#define PK_P2(x) (PK_BPH((x)[0], sa) | PK_BPH((x)[1], sb) << 8)
#define PK_P4(x) (PK_BPH(iqp_shadd16((x)[0], (x)[2]), sa) | PK_BPH(iqp_shadd16((x)[1], (x)[3]), sb) << 8)
static uint32_t g_pk_peak2[2];  /* PH8X2: each antenna's level in the last span */

/* Four antennas (IQP_FMT_IQ8X4): the ring's 8-byte records as they are at bw=4 (stride 2), two of them averaged byte by
 * byte at bw=5 (stride 4). The dump engine writes 8-bit I/Q for a mask of three or four antennas (2026-12-09). */
__attribute__((noinline))
static void pk_span8x4_2(const uint32_t *src, uint32_t *d, uint32_t *const dend)
{
    while (d != dend) {
        __asm__ volatile("pld [%0, #256]" :: "r"(src));
        d[0] = src[0]; d[1] = src[1]; d[2] = src[2]; d[3] = src[3];
        d[4] = src[4]; d[5] = src[5]; d[6] = src[6]; d[7] = src[7];
        src += 8; d += 8;
    }
}
__attribute__((noinline))
static void pk_span8x4_4(const uint32_t *src, uint32_t *d, uint32_t *const dend)
{
    while (d != dend) {
        uint32_t a, b;
        __asm__ volatile("pld [%0, #1024]" :: "r"(src));
        __asm__("shadd8 %0, %1, %2" : "=r"(a) : "r"(src[0]), "r"(src[2]));
        __asm__("shadd8 %0, %1, %2" : "=r"(b) : "r"(src[1]), "r"(src[3]));
        d[0] = a; d[1] = b;
        __asm__("shadd8 %0, %1, %2" : "=r"(a) : "r"(src[4]), "r"(src[6]));
        __asm__("shadd8 %0, %1, %2" : "=r"(b) : "r"(src[5]), "r"(src[7]));
        d[2] = a; d[3] = b;
        src += 8; d += 4;
    }
}
/* the largest |byte| of a record, on the 16-bit scale (the engine's bytes are about the 16-bit values >> 4) */
static uint32_t g_pk_full, g_pk_looked;         /* since the frame began: components at FG_TOP or more, of how many looked at */
static uint32_t pk_peak8(uint32_t w0, uint32_t w1)
{
    uint32_t m = 0u;
    for (uint32_t j = 0; j < 4u; j++) {
        const int32_t x = (int8_t)(w0 >> (8u * j)), y = (int8_t)(w1 >> (8u * j));
        const uint32_t ax = (uint32_t)(x < 0 ? -x : x), ay = (uint32_t)(y < 0 ? -y : y);
        m = ax > m ? ax : m; m = ay > m ? ay : m;
        g_pk_full += (ax >= FG_TOP >> 4) + (ay >= FG_TOP >> 4);
    }
    g_pk_looked += 8u;
    return m << 4;
}

static uint32_t pk_span(const uint32_t *src, uint32_t stride, uint32_t n, uint32_t fmt,
                        uint32_t shift, uint8_t *dst)
{
    if (fmt == IQP_FMT_IQ8X4) {
        uint32_t *const d = (uint32_t *)(void *)dst;
        const uint32_t whole = stride == 4u ? n & ~1u : n & ~3u;
        if (whole) {
            if (stride == 4u) pk_span8x4_4(src, d, d + whole * 2u);
            else              pk_span8x4_2(src, d, d + whole * 2u);
        }
        for (uint32_t i = whole; i < n; i++) {
            const uint32_t *x = src + i * stride;
            uint32_t a = x[0], b = x[1];
            if (stride == 4u) { __asm__("shadd8 %0, %1, %2" : "=r"(a) : "r"(x[0]), "r"(x[2])); __asm__("shadd8 %0, %1, %2" : "=r"(b) : "r"(x[1]), "r"(x[3])); }
            d[2u * i] = a; d[2u * i + 1u] = b;
        }
        uint32_t pk = 0u;
        for (uint32_t i = 0; i < n; i += 32u) { const uint32_t p = pk_peak8(src[i * stride], src[i * stride + 1u]); pk = p > pk ? p : pk; }
        return pk;
    }
    if (fmt == IQP_FMT_PH8X2) {
        uint32_t sa = shift & 0xffu, sb = shift >> 8;
        if (sa > IQP_SHIFT_MAX_PHASE8) sa = IQP_SHIFT_MAX_PHASE8;
        if (sb > IQP_SHIFT_MAX_PHASE8) sb = IQP_SHIFT_MAX_PHASE8;
        const uint32_t rounds = n / 16u;
        uint32_t *const d = (uint32_t *)(void *)dst;
        if (rounds) (stride == 4u ? pk_spanp2_4 : pk_spanp2_2)(src, d, d + rounds * 8u, sa | sb << 8);
        uint32_t pa = 0u, pb = 0u;
        for (uint32_t i = 0; i < n; i += 16u) { IQP_PEAK_UPDATE(pa, src[i * stride]); IQP_PEAK_UPDATE(pb, src[i * stride + 1u]); }
        uint16_t *const h = (uint16_t *)(void *)dst;
        for (uint32_t i = rounds * 16u; i < n; i++) {          /* the rest of a span (after an overrun skip) */
            const uint32_t *x = src + i * stride;
            h[i] = (uint16_t)(stride == 4u ? PK_P4(x) : PK_P2(x));
        }
        g_pk_peak2[0] = pa > g_pk_peak2[0] ? pa : g_pk_peak2[0];
        g_pk_peak2[1] = pb > g_pk_peak2[1] ? pb : g_pk_peak2[1];
        return pa > pb ? pa : pb;
    }
    if (shift > IQP_SHIFT_MAX_PHASE8) shift = IQP_SHIFT_MAX_PHASE8;
    uint32_t pk = 0u, rounds = ((uintptr_t)dst & 3u) ? 0u : n / 16u;
    if (rounds) {
        uint32_t *const d = (uint32_t *)(void *)dst;
        if (stride == 2u)      pk = pk_spanph_2(src, rounds, shift, d);
        else if (stride == 1u) pk = pk_spanph_1(src, rounds, shift, d);
        else if (stride == 4u) pk = pk_spanph_4(src, rounds, shift, d);
        else rounds = 0u;
    }
    /* what is left of a span that does not end on a round (after an overrun skip) */
    for (uint32_t k = rounds * 16u; k < n; k++) {
        const uint32_t w = src[k * stride];
        if ((k & 15u) == 0u) IQP_PEAK_UPDATE(pk, w);
        dst[k] = (uint8_t)PK_BPH(w, shift);
    }
    return pk;
}

/* Pack n samples from ring offset *rd into dst, following the ring around its end.
 * Returns the level (max |I|, |Q| of a sparse scan).
 * The 8 KiB D-cache is cleaned and emptied by set and way (256 operations) rather than the span
 * invalidated by line (one per 32 bytes: 4088 per frame at bw=5): 25.2 against 21.5 core cycles
 * per sample at bw=5, 13.8 against 12.4 at bw=4 (measured 2026-12-08). Cleaning keeps what
 * the frame buffer already holds when a span follows the ring around its end. */
static uint32_t pk_pack(uint32_t *rd, uint32_t n, uint32_t stride, uint32_t fmt, uint32_t shift,
                        uint32_t cached, uint8_t *dst)
{
    const uint32_t step = 4u * stride;
    uint32_t pk = 0u, off = *rd;
    while (n > 0u) {
        uint32_t span = (PK_RING_LEN - off) / step;
        if (span > n) span = n;
        /* the ring's lines in the cache are older than what the DMA wrote: the whole cache, or for a raw frame only the
         * span about to be read (the whole cache would also write back the frame being built, 4 bytes a sample) */
        if (cached && (fmt == IQP_FMT_PH8X2 || fmt == IQP_FMT_IQ8X4)) pk_dcache_invalidate(PK_RING_BASE + off, span * step);
        else if (cached) pk_dcache_all(SCB_DCCISW);
        const uint32_t p = pk_span((const uint32_t *)(uintptr_t)(PK_RING_BASE + off), stride, span,
                                   fmt, shift, dst);
        if (p > pk) pk = p;
        dst += span * (fmt == IQP_FMT_IQ8X4 ? 8u : fmt == IQP_FMT_PH8X2 ? 2u : 1u);
        n   -= span;
        off += span * step;
        if (off >= PK_RING_LEN) off = 0u;
    }
    *rd = off;
    return pk;
}

/* Level of the n samples at ring offset rd (sparse scan), to pick the shift of a
 * frame that has no previous frame to go by: the first, the first after a pause (the gain may be another one) and
 * the first of another antenna, which is stronger by what made us change (recorded: 1 to 13 dB; a shift that is too
 * small wraps every sample of the frame, and one such frame in twenty leaves no picture) */
COLD static uint32_t pk_level(uint32_t rd, uint32_t n, uint32_t stride)
{
    const uint32_t step = 4u * stride;
    uint32_t pk = 0u;
    for (uint32_t k = 0; k < n; k += 16u) {
        uint32_t off = rd + k * step;
        if (off >= PK_RING_LEN) off -= PK_RING_LEN;
        const uint32_t w = *(const volatile uint32_t *)(uintptr_t)(PK_RING_BASE + off);
        IQP_PEAK_UPDATE(pk, w);
    }
    return pk;
}

/* ---- Sparrow2 CP (624 MHz Cortex-M7) offload helpers ---- */
static uint32_t g_cp_pending_seq;       /* non-zero after an AP timeout while CP may still be running that seq */

COLD static int cp_is_ready(void)
{
    cp_ctrl_t *const cp = (cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR;
    if (cp->cp_ready != CP_READY_MAGIC) return 0;
    if (g_cp_pending_seq != 0u) {
        if (cp->done_seq != g_cp_pending_seq) return 0;
        g_cp_pending_seq = 0u;
    }
    return 1;
}

/* The task's sleeps last until the next tick. One taken when a frame is due makes it up to a tick late, and the goggles keep that
 * much margin for it (probe, 2026-12-18). */
static uint32_t g_pk_tick, g_pk_tickn;  /* core cycles just after a tick, and that tick's number */
static uint32_t g_pk_nap;       /* core cycles at the task's last sleep */
COLD static void pk_nap(void)
{
    VTASK_DELAY(1);
    g_pk_tick = g_pk_nap = REG32(DWT_CYCCNT);
    g_pk_tickn = XTASK_GET_TICK();
}

/* Cycles until the next tick, or 0 when it may have come already: g_pk_tick is taken after the wake, so a tick predicted
 * closer than the wake's own delay can be past, and a sleep then lasts a whole tick */
COLD static uint32_t pk_tick_left(uint32_t now, uint32_t cpt)
{
    const uint32_t since = now - g_pk_tick;
    const uint32_t left = cpt - since % cpt;          /* cpt is known before any stream (an M7 divides by 0 into 0) */
    if (left < cpt / 64u || XTASK_GET_TICK() - g_pk_tickn != since / cpt) return 0u;
    return left;
}

COLD static uint32_t cp_start_job(uint32_t op)
{
    cp_ctrl_t *const cp = (cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR;
    if (!cp_is_ready()) return 0u;
    uint32_t seq = cp->req_seq + 1u;
    if (seq == 0u) seq = 1u;
    cp->op          = op;
    cp->active_hint = 1u;
    cp->magic       = CP_CTRL_MAGIC;
    __asm__ volatile("dsb sy" ::: "memory");
    cp->req_seq     = seq;
    return seq;
}

/* The HB_TAKE samples that end at ring offset `end`, against receiver `ref` */
COLD static void hb_sum(hb_sum_t *s, uint32_t end, uint32_t step, int ref)
{
    volatile uint32_t *const z = (volatile uint32_t *)s;
    for (uint32_t i = 0; i < sizeof *s / 4u; i++) z[i] = 0u;
    uint32_t off = end >= HB_TAKE * step ? end - HB_TAKE * step : end + PK_RING_LEN - HB_TAKE * step;
    for (uint32_t k = 0; k < HB_TAKE; k += HB_STEP) {
        pk_dcache_invalidate(PK_RING_BASE + off, 8u);
        const volatile uint32_t *const x = (const volatile uint32_t *)(uintptr_t)(PK_RING_BASE + off);
        const uint32_t w01 = x[0], w23 = x[1];
        hb_sample(s, w01, w23, ref);
        off += HB_STEP * step;
        if (off >= PK_RING_LEN) off -= PK_RING_LEN;
    }
}

/* An antenna was changed at stream position `pos`: CP takes fresh weights from there on */
COLD static void sm_mark_fresh(uint32_t pos)
{
    cp_stream_t *const m = (cp_stream_t *)(uintptr_t)CP_STREAM_ADDR;
    m->fresh_from = pos - g_hb.gaps - HB_SLACK;
    __asm__ volatile("dmb sy" ::: "memory");
    m->fresh++;
}

/* When the next look is due. `wr_pos`: the writer's stream position at cycle `now`, `ms`: the cycles in one */
COLD static void hb_arm(uint32_t base, uint32_t wr_pos, uint32_t now, uint32_t ms)
{
    /* While the search runs the L1 core moves the switches itself, and after a pause not read yet `wr_pos` is short of it */
    if (g_hb.len16 == HB_NONE) return;
#if !SEARCH_HOLD_ON
    (void)base; (void)wr_pos; (void)now; (void)ms;
    return;
#else
    if (REG32(SEARCH_BR) != SEARCH_HOLD_W) return;
#endif
    if (g_hb.len16 == HB_HOME) {
        for (uint32_t s = 0; s < HB_SIDES; s++) {
            if (hb_pin(s)) { hb_switch(s, 0u); sm_mark_fresh(wr_pos); }
            hb_found(&g_hb.h, (int)s, 0u);
        }
        return;
    }
    const uint32_t later = hb_later(g_hb.next, wr_pos);
    uint32_t room;
    const uint32_t w = hb_wait(wr_pos + later, g_hb.at, g_hb.len16, &room);
    if (w == HB_NEVER) return;
    g_hb.base = base;
    g_hb.cps16 = ms / 960u;             /* 15360 samples a ms */
    g_hb.due_pos = wr_pos + later + w;
    g_hb.due = now + hb_cycles(later + w, ms);
    g_hb.room = hb_cycles(room, ms);
    g_hb.armed = 1u;
}

/* Called while the core waits. A look holds it for about 0.1 ms */
COLD static void hb_take(uint32_t t0)
{
    g_hb.armed = 0u;
    /* the task was elsewhere, or a tune let the search go: this field goes by */
#if !SEARCH_HOLD_ON
    (void)t0;
    return;
#else
    if (t0 - g_hb.due > g_hb.room || REG32(SEARCH_BR) != SEARCH_HOLD_W) return;
#endif
    const uint32_t side = g_hb.side ^= 1u, step = 4u * g_pk_stride;
    for (uint32_t s = 0; s < HB_SIDES; s++) hb_found(&g_hb.h, (int)s, hb_pin(s));
    const uint32_t on = g_hb.h.on[side], pos = g_hb.due_pos + ((t0 - g_hb.due) / g_hb.cps16 << 4);
    const uint32_t w0 = (REG32(g_hb.base + 0x5cu) - PK_RING_BASE) & ~15u;
    /* before the switch: CP combines the piece it lies in as soon as that is in */
    cp_stream_t *const m = (cp_stream_t *)(uintptr_t)CP_STREAM_ADDR;
    m->look_from = pos - g_hb.gaps - HB_SLACK;
    __asm__ volatile("dmb sy" ::: "memory");
    m->look_to = pos - g_hb.gaps + HB_LASTS + HB_SLACK;
    __asm__ volatile("dsb sy" ::: "memory");
    hb_switch(side, !on);
    pk_spin(t0, (HB_SETTLE + HB_TAKE + 64u) / 16u * g_hb.cps16);
    const uint32_t w1 = (REG32(g_hb.base + 0x5cu) - PK_RING_BASE) & ~15u;
    hb_switch(side, on);
    const uint32_t t1 = REG32(DWT_CYCCNT), took = (t1 - t0) / g_hb.cps16 << 4;
    g_hb.next = pos + HB_CLOSE;                         /* the next field's */
    if (g_hb.len16 == HB_FREE) g_hb.next = pos + HB_FREE_N;
    m->look_to = pos - g_hb.gaps + took + HB_SETTLE + HB_SLACK;
    if (w0 >= PK_RING_LEN || w1 >= PK_RING_LEN) return;
    const uint32_t ran = (w1 >= w0 ? w1 - w0 : w1 + PK_RING_LEN - w0) / step;
    if (ran < HB_SETTLE + HB_TAKE || took > 4u * HB_TAKE) return;   /* the receiver paused, or the task did */
    hb_sum_t a, b;
    const int ref = hb_ref(m->p[(m->made - 1u) % CP_STREAM_SLOTS].ant_p, (int)side);
    hb_sum(&a, w0, step, ref);
    hb_sum(&b, w1, step, ref);
    const int32_t gain = hb_gain(&a, &b, (int)side, ref);
    g_hb.gain = gain;
    g_hb.used = on;
    g_hb.looked = 1u;
    if (!hb_look(&g_hb.h, (int)side, gain)) return;
    hb_switch(side, !on);
    sm_mark_fresh(pos + ((REG32(DWT_CYCCNT) - t0) / g_hb.cps16 << 4));
}

COLD static int cp_wait_job(uint32_t seq)
{
    const cp_ctrl_t *const cp = (const cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR;
    for (uint32_t i = 0; cp->done_seq != seq; i++) {
        if (i > 50u) { g_cp_pending_seq = seq; return 0; }
        pk_nap();
    }
    return 1;
}

/* Decode the common arguments of the two packed commands */
COLD static void pk_args(uint32_t *ant_mask, uint32_t *n, uint32_t flags, uint32_t *fmt, uint32_t *stride)
{
    if (*ant_mask == 0u) *ant_mask = 0x04u;
    if (*n == 0u) *n = 32752u;
    if (*n > IQP_FRAME_MAX) *n = IQP_FRAME_MAX;
    {
        *fmt = ((TG_ANTS_COUNT == 4) && (flags & IQP_F_FOUR) && *ant_mask == TG_ANTS_MASK) ? IQP_FMT_IQ8X4 :
               ((flags & IQP_F_COMBINE) && *ant_mask == TG_ANTS_MASK) ? IQP_FMT_PH8X2 : IQP_FMT_PHASE8;
        if (*fmt == IQP_FMT_IQ8X4 && *n > 3966u) *n = 3966u;
        const uint32_t bpp = (*fmt == IQP_FMT_IQ8X4) ? 8u : *fmt == IQP_FMT_PH8X2 ? 2u : 1u;
        const uint32_t pre = (*fmt == IQP_FMT_PH8X2) ? IQP_PH8X2_PRELUDE : 0u;
        uint32_t total = (*n * bpp + pre + (uint32_t)sizeof(struct iqp_frame_hdr)) & ~1023u;
        if (total < 1024u) total = 1024u;
        *n = (total - pre - (uint32_t)sizeof(struct iqp_frame_hdr)) / bpp;
    }
    *stride = (flags >> 12) & 15u;
    if (*stride != 1u && *stride != 4u) *stride = 2u;
}

COLD static uint32_t pk_ring_len(uint32_t flags)
{
    const uint32_t ms = (flags >> 16) & 15u;
    return (ms >= 1u && ms <= PK_RING_MS) ? ms * PK_SUBFRAME : PK_RING_MAX;
}

#if TUNE_LAYOUT == 2
/* Only slot 1 gets a bandwidth, and the search may be held on slot 0, so another one takes a tune. The byte changes while the
 * search is on slot 0: OpenN3Display saw the L1 core stop in one of 3 to 5 changes under an open slot. Where the search does
 * not go there nothing is changed, and the stream does not begin (n3_clean). */
COLD static void n3_bandwidth(uint32_t bw)
{
    const uint32_t nf = n3_wanted();
    if (n3_slot_bw(REG32(TUNE_SCAN_BW), 1u) == bw || !is_valid_nf(nf)) return;
    n3_hold(0u);
    for (uint32_t ms = 0; ((REG32(TG_TUNE_SLOT_NOW_AT) >> 8) & 0xffu) != 0u; ms++) {
        if (ms == 600u) return;
        if (ms % 40u == 0u) REG32(TG_TUNE_SLOT_MS_AT) = 0u;
        VTASK_DELAY(1);
    }
    VTASK_DELAY(35);
    (void)set_bw_code(bw);
    (void)tune_5g_sync(nf, NULL);       /* n3_clean looks whether it got there */
}
#endif

/* A fresh start: the ring stopped, then the bw code if one was asked for, then armed.
 * Only 4 (10 MHz) and 5 (20 MHz) are the radio's modes: bw=3 halted L1C on 2026-12-07 (the
 * first version changed bw at every chunk of a running stream), and the others are unknown. */
COLD static void pk_start(uint32_t base, uint32_t ant_mask, uint32_t flags)
{
    const uint32_t bw = (flags >> 8) & 15u;
    pk_ring_stop(base);
    if (bw == 4u || bw == 5u) {
#if SEARCH_HOLD_ON
        if (REG32(TUNE_SCAN_BW) >> 16 != bw) g_win_old = WIN_PREPARED;
        (void)set_bw_code(bw);
        if (bw == 5u ? code_swap(RX_COUNT, RX_COUNT_STOCK, RX_COUNT_ALL)
                     : code_swap(RX_COUNT, RX_COUNT_ALL, RX_COUNT_STOCK)) g_win_old = WIN_PREPARED;
        g_win.on = g_win.still = 0u;
        for (uint32_t i = 0; i < (bw == 5u ? 60u : 20u); i++) { VTASK_DELAY(1); win_watch(); }
#else
        n3_bandwidth(bw);
#endif
    }
    if (flags & IQP_F_HOLD) search_hold(600u);
    hb_reset();                 /* the search may have left them on the headband */
    pk_ring_arm(base, ant_mask);
}

/* once, not inlined at each of its calls: the image is full */
COLD static uint32_t pk_pick_shift(uint32_t fmt, uint32_t peak, uint32_t cur) { return iqp_pick_shift(fmt, peak, cur); }

COLD static void pk_stats_init(struct iqp_stats *st)
{
    volatile uint32_t *w = (volatile uint32_t *)st;     /* no memset in this image */
    for (uint32_t i = 0; i < sizeof(*st) / 4u; i++) w[i] = 0u;
    st->magic = IQP_STATS_MAGIC;
}

/* The frame buffer of this command and whether the cache is in play */
COLD static uint8_t *pk_buffers(uint32_t flags, uint32_t *cached)
{
    *cached = (flags & IQP_F_CACHED) ? 1u : 0u;
    if (*cached && !(flags & IQP_F_SLOWBUF)) return (uint8_t *)(uintptr_t)PK_OUT_CACHED;
    return g_stream_buf;
}

/* ---- Fast gain (fastgain.h) ----
 * The two radio chips hang on serial buses the radio's L1 core programs when it opens a receive window, the gain of each
 * input in a register of its own: the gain table's byte. While the search is held no window opens, so nothing else
 * writes there, and a byte sent from here changes the gain within two samples. Without a gap, and without the new window
 * that once in some 800 changes stalled the L1 core (12600 changes, no restart, 2026-12-12).
 * The external amplifiers (about 18 dB) are switched by a timed unit only: a window opened with them on
 * keeps them on, and the table alone covers 86 dB. */
#define RF_CHIP(i)       ((uint32_t)(i) >> 1 ^ TG_GAIN_RF_CHIP_FIRST)
#define RF_BUS(i)        (TG_GAIN_RF_BUS + TG_GAIN_RF_BUS_STRIDE * RF_CHIP(i))
#define RF_BUS_WORD      TG_GAIN_RF_BUS_WORD   /* register << 8 | value */
#define RF_BUS_GO        TG_GAIN_RF_BUS_GO
#define RF_BUS_DONE      TG_GAIN_RF_BUS_DONE   /* bit 1: written */
#define RF_BUS_ACK       TG_GAIN_RF_BUS_ACK
#define RF_GAIN_REG(i)   (((i) & 1u) ? TG_GAIN_REG_ODD : TG_GAIN_REG_EVEN)
/* What the L1 core last set: an antenna's gain byte in bits 17-24, the step asked for in 7-12, external amplifier in 6 */
#define L1C_GAIN_WORD(i) (TG_GAIN_L1C_GAIN_WORD + 4u * (i))
#define L1C_GAIN_TABLE   TG_GAIN_L1C_GAIN_TABLE   /* points to the band's table in shared memory, a word a step */

#define FG_DB0           45             /* the highest step's gain in dB, with the external amplifier */
#define FG_DB_MAX        36             /* more only amplifies noise (gain.h) */

static struct {
    fastgain_t g;
    uint32_t on;
    uint32_t failed;            /* a bus did not answer: hands off until the next stream, the goggles follow the level then */
    uint32_t word[4];           /* L1C_GAIN_WORD at the start: another value means another window */
    uint8_t  table[FG_STEPS], at[4];
    int32_t  db;                /* the window's gain */
    int32_t  in;                /* the gain of the samples being read */
    int32_t  left;              /* ring bytes to read until the last change */
} g_fg;

static int rf_write(uint32_t i, uint32_t word)
{
    const uint32_t bus = RF_BUS(i);
#if TG_GAIN_LAYOUT == 2
    REG32(bus + TG_GAIN_RF_BUS_MODE) = TG_GAIN_RF_BUS_WRITES;       /* rf_gain_kept() reads */
#endif
    REG32(bus + RF_BUS_ACK) = 2u;       /* one left over would pass for this one, and the next word would overrun it */
    REG32(bus + RF_BUS_WORD) = word;
    REG32(bus + RF_BUS_GO) = (((0x52100000u + 0x1000u * RF_CHIP(i)) >> 8) << 1) | 1u;
    for (uint32_t k = 0; k < 2000u; k++)
        if (REG32(bus + RF_BUS_DONE) & 2u) { REG32(bus + RF_BUS_ACK) = 2u; return 1; }
    return 0;
}

/* All antennas to g_fg.g.d steps down. The chip's page 0 first, as in the L1 core's own lists */
COLD static void rf_gain_set(void)
{
    uint32_t ok = 1u;
    for (uint32_t i = 0; i < (uint32_t)TG_ANTS_COUNT; i++) {
        if (!(i & 1u)) ok &= (uint32_t)rf_write(i, 0x7c00u);
        ok &= (uint32_t)rf_write(i, RF_GAIN_REG(i) | g_fg.table[(int32_t)g_fg.at[i] + g_fg.g.d]);
    }
    if (!ok) { g_fg.failed = 1u; g_fg.on = 0u; }
}

#if TG_GAIN_LAYOUT == 2
/* Goggles N3: the L1 core's words about its window are not known, so the gain is ours from the stream's start. The registers
 * and the gain table are the Goggles 3's (all 44 steps measured with two antennas, 2026-12-18: 2 dB each on average, none
 * backwards, both antennas' noise equal at one step; read back right every time). */
static const uint8_t n3_gain_table[FG_STEPS] = TG_GAIN_TABLE;
static int32_t g_n3_db;         /* what the goggles asked for */
static uint32_t g_n3_again;     /* times the chip had lost our gain */

static uint32_t rf_read(uint32_t i, uint32_t reg)       /* reg << 8, as the gain registers' names */
{
    const uint32_t bus = RF_BUS(i);
    REG32(bus + TG_GAIN_RF_BUS_MODE) = TG_GAIN_RF_BUS_READS;
    REG32(bus + RF_BUS_ACK) = 4u;       /* as in rf_write */
    REG32(bus + RF_BUS_WORD) = 0x8000u | reg;
    REG32(bus + RF_BUS_GO) = (((0x52100000u + 0x1000u * RF_CHIP(i)) >> 8) << 1) | 1u;
    for (uint32_t k = 0; k < 2000u && !(REG32(bus + RF_BUS_DONE) & 4u); k++) { }
    const uint32_t v = REG32(bus + TG_GAIN_RF_BUS_VALUE) & 0xffu;
    REG32(bus + RF_BUS_ACK) = 4u;
    return v;
}

static int rf_gain_kept(void)
{
    for (uint32_t i = 0; i < (uint32_t)TG_ANTS_COUNT; i++)
        if ((!(i & 1u) && !rf_write(i, 0x7c00u)) || rf_read(i, RF_GAIN_REG(i)) != g_fg.table[(int32_t)g_fg.at[i] + g_fg.g.d]) return 0;
    return 1;
}

/* db on all antennas. A bus that does not answer is asked three times: the goggles take the gain for set */
COLD static void n3_gain_begin(int32_t db)
{
    int32_t k = (FG_DB0 - db) / FG_STEP_DB;
    const int32_t top = (FG_DB0 - FG_DB_MAX + FG_STEP_DB - 1) / FG_STEP_DB;
    if (k < 0) k = 0;
    if (k > (int32_t)FG_STEPS - 1) k = (int32_t)FG_STEPS - 1;
    for (uint32_t i = 0; i < FG_STEPS; i++) g_fg.table[i] = n3_gain_table[i];
    for (uint32_t i = 0; i < 4u; i++) g_fg.at[i] = (uint8_t)k;
    g_fg.db = FG_DB0 - FG_STEP_DB * k;
    fastgain_init(&g_fg.g, k > top ? top - k : 0, (int32_t)FG_STEPS - 1 - k);
    g_fg.in = g_fg.db;
    g_fg.left = (int32_t)PK_RING_LEN;
    for (uint32_t n = 0; n < 3u; n++) {
        g_fg.failed = 0u;
        rf_gain_set();
        if (!g_fg.failed) return;
    }
}

/* The goggles set the gain: their own control, and the search. Without a stream it is only kept: the L1 core uses the bus
 * itself while it looks for a channel */
COLD static uint32_t n3_gain_ask(int32_t db)
{
    g_n3_db = db;
    if (!g_pk_armed || !n3_held()) return 0u;
    g_fg.on = g_fg.failed = 0u;
    n3_gain_begin(db);
    return g_fg.failed;
}

/* At each request. Nothing but a new window of the L1 core's takes the gain away, and the search is held */
COLD static void fg_look(uint32_t fast, uint32_t resumed)
{
    if (!resumed) {
        g_fg.on = g_fg.failed = 0u;
        n3_gain_begin(g_n3_db);
        g_fg.on = fast && !g_fg.failed;
        return;
    }
    if (g_fg.failed || !n3_held() || rf_gain_kept()) return;
    g_n3_again++;
    g_fg.left = (int32_t)PK_RING_LEN;
    rf_gain_set();
}
#else
/* At each request: is the window one this can work in, and still the one it began with? */
COLD static void fg_look(void)
{
    uint32_t w[4], same = 1u, ok = REG32(SEARCH_BR) == SEARCH_HOLD_W;
    for (uint32_t i = 0; i < 4u; i++) {
        w[i] = REG32(L1C_GAIN_WORD(i));
        same &= w[i] == g_fg.word[i];
        ok &= (w[i] >> 6) & 1u & (((w[i] ^ w[0]) & 0x1f80u) == 0u);
    }
    if (g_fg.failed || (g_fg.on && same && ok)) return;
    g_fg.on = 0u;
    const uint32_t t = REG32(L1C_GAIN_TABLE);
    if (!ok || t < 0x73002b54u || t > 0x73003000u || (t & 3u)) return;
    int32_t lo = 0, hi = (int32_t)FG_STEPS;
    for (uint32_t k = 0; k < FG_STEPS; k++) g_fg.table[k] = (uint8_t)REG32(t + 4u * k);
    for (uint32_t i = 0; i < 4u; i++) {
        uint32_t k = 0u;
        while (k < FG_STEPS && g_fg.table[k] != ((w[i] >> 17) & 0xffu)) k++;
        if (k == FG_STEPS) return;
        g_fg.at[i] = (uint8_t)k;
        g_fg.word[i] = w[i];
        if ((int32_t)k > lo) lo = (int32_t)k;
        if ((int32_t)k < hi) hi = (int32_t)k;
    }
    g_fg.db = FG_DB0 - FG_STEP_DB * (int32_t)((w[0] >> 7) & 63u);
    const int32_t up = (FG_DB_MAX - g_fg.db) / FG_STEP_DB;
    fastgain_init(&g_fg.g, -(up < hi ? up : hi), (int32_t)FG_STEPS - 1 - lo);
    g_fg.in = g_fg.db;
    g_fg.left = (int32_t)PK_RING_LEN;   /* whatever is in the ring already */
    g_fg.on = 1u;
    rf_gain_set();      /* a stream before this one may have left the window at another gain than the words say */
}
#endif

/* 16-bit samples: what pk_peak8 counts on its way. Only for a frame that is too loud */
COLD static void pk_count_full(uint32_t rd, uint32_t n, uint32_t stride)
{
    for (uint32_t k = 0; k < n; k += 32u) {
        const uint32_t off = rd + k * 4u * stride;
        const uint32_t w = *(const volatile uint32_t *)(uintptr_t)(PK_RING_BASE + (off >= PK_RING_LEN ? off - PK_RING_LEN : off));
        g_pk_full += ((uint32_t)((int16_t)w + (int32_t)FG_TOP - 1) >= 2u * FG_TOP - 1u) +
                     ((uint32_t)(((int32_t)w >> 16) + (int32_t)FG_TOP - 1) >= 2u * FG_TOP - 1u);
        g_pk_looked += 2u;
    }
}

/* A frame of n samples was read, up to rd. Returns its gain for the frame's header */
__attribute__((noinline))
COLD static uint32_t fg_frame(uint32_t base, uint32_t rd, uint32_t stride, uint32_t peak, uint32_t n)
{
    const uint32_t bytes = n * 4u * stride;
    if (!g_fg.on) return 0u;
    if (g_fg.left > 0) { g_fg.left -= (int32_t)bytes; return (uint32_t)(g_fg.in + IQP_GAIN_ZERO); }
    g_fg.in = g_fg.db - FG_STEP_DB * g_fg.g.d;
    if (peak >= FG_TOP && !g_pk_looked) pk_count_full(rd >= bytes ? rd - bytes : rd + PK_RING_LEN - bytes, n, stride);
    if (g_pk_ant.on) peak = fastgain_peak(peak, g_pk_ant.a.over[0] | g_pk_ant.a.over[1] | g_pk_ant.a.over[2] | g_pk_ant.a.over[3]);
    if (n >= 1024u && fastgain_frame(&g_fg.g, n, peak, g_pk_full, g_pk_looked) != 0) {
        rf_gain_set();
        const uint32_t wr = REG32(base + 0x5cu) - PK_RING_BASE;
        g_fg.left = (wr >= PK_RING_LEN ? (int32_t)PK_RING_LEN : (int32_t)(wr >= rd ? wr - rd : wr + PK_RING_LEN - rd)) + 1024;
    }
    return (uint32_t)(g_fg.in + IQP_GAIN_ZERO);
}

/* ---- Receiver pauses ----
 * The stock radio stops the receiver for whole milliseconds (6, 9 or 14 at a time, about
 * 13 times a second on the G3): the DMA's write pointer then stands at a subframe boundary
 * and the samples of that time are never written. The stream says where and for how long,
 * so that the video decoder can keep its line and field timing across the hole.
 * A pause is measured from the write pointer alone: whenever it is observed, the time since
 * the last observation less the time the DMA needed for the bytes written in between is
 * time it stood still. */
static struct {
    uint32_t valid;
    uint32_t w, t;          /* last observation: ring offset of the write pointer, core cycles */
    uint32_t cpt;           /* core cycles per millisecond */
    uint32_t c4k;           /* core cycles in which the DMA writes 4096 ring bytes */
    int32_t  acc;           /* cycles the pointer has stood still */
    uint32_t open;          /* a pause is being measured */
    uint32_t stood;         /* ... and the pointer has been seen standing */
    uint32_t pos;           /* ring offset it happened at */
    uint32_t pend_ms;       /* a finished pause not yet passed on to the stream (0 = none) */
    uint32_t pend_pos;
} g_pk_gw;

COLD static void pk_gap_watch(uint32_t wr, uint32_t now)
{
    if (!g_pk_gw.valid) {
        g_pk_gw.valid = 1u; g_pk_gw.w = wr; g_pk_gw.t = now;
        g_pk_gw.acc = 0; g_pk_gw.open = 0u;
        return;
    }
    const uint32_t dw = (wr >= g_pk_gw.w) ? wr - g_pk_gw.w : wr + PK_RING_LEN - g_pk_gw.w;
    const uint32_t dt = now - g_pk_gw.t;
    g_pk_gw.w = wr;
    g_pk_gw.t = now;
    if (dt > (PK_RING_LEN / g_pk_sub - 1u) * g_pk_gw.cpt) {
        /* not looked at for most of a lap: the bytes written are no longer known */
        g_pk_gw.acc = 0; g_pk_gw.open = 0u;
        return;
    }
    const int32_t slack = (int32_t)dt - (int32_t)(((dw >> 6) * g_pk_gw.c4k) >> 6);
    if (!g_pk_gw.open) {
        if (slack > (int32_t)(g_pk_gw.cpt / 16u)) g_pk_gw.acc += slack;
        else                                      g_pk_gw.acc = 0;
        if (g_pk_gw.acc <= (int32_t)(g_pk_gw.cpt / 2u)) return;
        /* Half a millisecond unaccounted for. If the pointer stands, it stands where the
         * pause began (measured: 0, 32 or 64 bytes past a subframe boundary); if it moved,
         * the pause began at the last boundary and may or may not be over: the next
         * observation tells. */
        g_pk_gw.open = 1u;
        g_pk_gw.stood = (dw == 0u) ? 1u : 0u;
        g_pk_gw.pos = (dw == 0u) ? (wr & ~15u) : wr - wr % g_pk_sub;
        return;
    }
    g_pk_gw.acc += slack;
    if (dw == 0u) {
        if (!g_pk_gw.stood) { g_pk_gw.stood = 1u; g_pk_gw.pos = wr & ~15u; }
        return;
    }
    const uint32_t ms = ((uint32_t)g_pk_gw.acc + g_pk_gw.cpt / 2u) / g_pk_gw.cpt;
    if (ms > 0u) {
        /* (a pause still waiting to be passed on cannot happen: they are 30 ms apart) */
        g_pk_gw.pend_ms  = ms;
        g_pk_gw.pend_pos = g_pk_gw.pos;
    }
    g_pk_gw.open = 0u;
    g_pk_gw.acc = 0;
}

/* From ring offset a on to b */
static inline uint32_t pk_ahead(uint32_t a, uint32_t b)
{
    const int32_t d = (int32_t)(b - a);
    return (uint32_t)(d < 0 ? d + (int32_t)PK_RING_LEN : d);
}

/* The radio's own delay for the goggles: how long ago the sample at ring offset e (a frame's last, just sent) was written */
static uint32_t g_lat_base, g_lat[4];  /* sum, most, least, count: core cycles */
COLD static void pk_lat(uint32_t e)
{
    const uint32_t wr = REG32(g_lat_base + 0x5cu);     /* a stalled ring gives one wrong value: the goggles see a stall anyway */
    const uint32_t c = ((pk_ahead(e, wr - PK_RING_BASE) >> 6) * g_pk_gw.c4k) >> 6;
    g_lat[0] += c; g_lat[3]++;
    if (c < g_lat[2]) g_lat[2] = c;     /* (the most is not kept: max_backlog shows the tail) */
}

#define PK_LATE  5u              /* a frame may be this part of a ms late for the sake of the other tasks */
#define PK_SPINS 4u             /* short waits for one frame, then a tick: the writer may have stopped */

#if TG_CP_LAYOUT == 2
/* N3 USB bulk IN pool widening (read in f_bulk's write on 01.00.0900: its pool calls; dev+0x98 is the pool base). Stock requests hold 2 KiB;
 * up to 4 of them get buffers in hook .bss that take a whole frame. */
#define USB_POOL_GET_N3 ((void *(*)(void *, uint32_t))TG_SYMBOLS_POOL_GET)
#define USB_POOL_PUT_N3 ((void (*)(void *))TG_SYMBOLS_POOL_PUT)
#define USB_N3_BIG_N    4u
#define USB_N3_BIG_SZ   16384u
static uint8_t g_n3_tx_big[USB_N3_BIG_N][USB_N3_BIG_SZ] __attribute__((aligned(32)));
static uint32_t g_n3_tx_used;
static uint32_t usb_pool_widen_n3(void *dev)
{
    const uint32_t pbase = REG32((uintptr_t)dev + 0x98u);
    if (pbase < 0x20000000u || pbase >= 0x62000000u || (pbase & 3u)) return 0u;
    void *pool = (void *)(uintptr_t)(pbase + 4u);
    uint32_t *got[8];
    uint32_t n = 0u;
    while (n < 8u) { uint32_t *r = (uint32_t *)USB_POOL_GET_N3(pool, 0u); if (!r) break; got[n++] = r; }
    for (uint32_t i = 0; i < n; i++) {
        uint32_t *r = got[i];
        if (g_n3_tx_used < USB_N3_BIG_N && r[2] == 0x800u) {
            r[0] = (uint32_t)(uintptr_t)g_n3_tx_big[g_n3_tx_used++];
            r[2] = USB_N3_BIG_SZ;
        }
        USB_POOL_PUT_N3(r);
    }
    return n > 0u ? 1u : 0u;
}

/* Detect 16 B/sample half-updated 2-ant DMA beats ([A[k],B[k-1]], [A[k],B[k]]) vs clean 8 B/sample
 * beats ([A[k],B[k]]): same phase-invariant test as analog-n3 detect_dual_dup2. 2: the ring does not fill, nothing to look at. */
COLD static uint32_t pk_probe_dup2(uint32_t base)
{
    VTASK_DELAY(2);     /* let the 0x0c mux latch before probing the ring */
    uint32_t off = 0u;
    for (uint32_t i = 0; off < 4096u; i++) {
        if (i) VTASK_DELAY(1);
        if (i > 200u) return 2u;
        const uint32_t at = REG32(base + 0x5cu) - PK_RING_BASE;
        if (at < PK_RING_LEN) off = at & ~31u;
    }
    const uint32_t probe_off = off - 4096u;
    const volatile uint32_t *p = (const volatile uint32_t *)(uintptr_t)(PK_RING_BASE + probe_off);
    uint32_t eq_e = 0u, eq_o = 0u, b_nz = 0u;
    for (uint32_t k = 0u; k < 32u; k++) {
        const uint32_t i = k << 2;
        if (p[i + 3u] != 0u) b_nz++;
        if (p[i + 1u] == p[i + 3u] && p[i + 2u] == p[i + 4u]) eq_e++;
        if (p[i + 0u] == p[i + 2u] && p[i + 3u] == p[i + 5u]) eq_o++;
    }
    return (b_nz >= 16u && (eq_e >= 20u || eq_o >= 20u)) ? 1u : 0u;
}

#endif

#if PK_N3
static uint32_t g_pk_dup2;      /* 1: the ring has every sample twice, as the antennas' delays differ (pk_cal_align); 2: no good start (n3_clean) */
/* A start on the channel asked for, held, with the bandwidth, whose samples come, and all once; 0: not in three tries. The samples keep what the
 * window has, so each try takes a new one, by way of the channel beside it. twice: only four antennas' samples can come so */
COLD static int n3_clean(uint32_t base, uint32_t ant_mask, uint32_t flags, uint32_t twice)
{
    const uint32_t bw = (flags >> 8) & 15u, nf = n3_wanted();
    for (uint32_t k = 0u; k < 3u; k++) {
        if (k) {
            if (is_valid_nf(nf) && tune_5g_sync(n3_beside(nf), NULL) == n3_beside(nf)) (void)tune_5g_sync(nf, NULL);
            pk_start(base, ant_mask, flags);
        }
        g_pk_dup2 = pk_probe_dup2(base) & (twice ? 3u : 2u);
        if (!g_pk_dup2 && n3_held() && tune_cur_nf() == nf && ((bw != 4u && bw != 5u) || n3_slot_bw(REG32(TUNE_SCAN_BW), 1u) == bw)) return 1;
    }
    g_pk_dup2 |= 2u;
    return 0;
}

COLD static void st_n3(struct iqp_stats *st)
{
    cp_stream_t *const m = (cp_stream_t *)(uintptr_t)CP_STREAM_ADDR;
    st->cp_most = m->most;
    m->most = 0u;
    st->align = g_pk_dup2;
    for (uint32_t i = 0; i < ANTENNAS; i++) st->align |= (REG32(L1C_CAL_MODE(i)) >> 16 & 15u) << (4u + 4u * i);
    st->gain_again = g_n3_again;
}

COLD static void pk_refuse(void *dev, uint32_t n, uint32_t fmt)
{
    struct odji_rsp e = { ODJI_MAGIC, CMD_IQ_STREAM_PACKED, IQP_STATUS(n, fmt, 0u), 0u };
    usb_send_all(dev, (const uint8_t *)&e, sizeof e);
}
#endif

/* ---- small pieces (IQP_F_CP_OFFLOAD): CP makes them by itself (cp_offload.h), here they get their header and go out ----
 * DEV_CONTROL's BULK_IN hands the controller our buffer as it is: no copy (13 us a call instead of 42 to 105, measured
 * 2026-12-19) and no closing packet. The firmware's own code uses it so. */
#define DEV_CONTROL  ((int (*)(void *, uint32_t, void *))TG_SYMBOLS_DEV_CONTROL)
#define PKT_INIT     ((void *(*)(void *, void *, uint32_t))TG_SYMBOLS_PKT_INIT)
#define USB_BULK_IN  0x1061000cu
struct pkt_raw { volatile uint32_t w[16]; };    /* the firmware's packet: w[5] bytes to send, w[12] called when it is sent; w[15] ours: on its way */
static struct pkt_raw g_sm_pkt[CP_STREAM_SLOTS];
static uint32_t g_sm_on, g_sm_k, g_sm_end, g_sm_seq;
#if PK_N3
#define SM_OUT ((uint32_t)(uintptr_t)g_stream_buf)
_Static_assert(sizeof g_stream_buf >= CP_STREAM_SLOTS * IQP_SMALL_BYTES, "the pieces' slots");
#else
#define SM_OUT CP_OUT_ADDR
#endif

static void sm_sent(void *raw)
{
    ((struct pkt_raw *)raw)->w[15] = 0u;
    ((cp_stream_t *)(uintptr_t)CP_STREAM_ADDR)->freed++;
    __asm__ volatile("dmb sy" ::: "memory");
}

COLD static void sm_stop(uint32_t base)
{
    cp_ctrl_t *const cp = (cp_ctrl_t *)(uintptr_t)CP_CTRL_ADDR;
    if (g_sm_on) {
        ((cp_stream_t *)(uintptr_t)CP_STREAM_ADDR)->stop = 1u;
        for (uint32_t i = 0; i < 50u && cp->done_seq != cp->req_seq; i++) VTASK_DELAY(1);
        for (uint32_t i = 0; i < CP_STREAM_SLOTS; i++) for (uint32_t k = 0; g_sm_pkt[i].w[15] && k < 100u; k++) VTASK_DELAY(1);
    }
    g_sm_on = 0u;
    cp->active_hint = 0u;
    pk_ring_stop(base);
}

/* The radio's other tasks need a few percent of the core, all the time: with less its second core is declared dead, a lock times
 * out or the watchdog bites (its UART, 2026-12-19: 99 to 100 % load, down after 10 to 100 s). A sleep lasts until the next tick.
 * So it is taken when that tick comes before the next piece is ready, or so little later that nobody sees it. A tick is 7.6
 * pieces long: that is nearly every tick, whatever the picture's timing */
#define SM_READY  2000u             /* samples after a piece's last one. CP has it ready after about 1400; 99 % of the pieces wait under 35 us
                                     * for the sleep and the others get 8 % of the core, against 3 % with 1000 (simulated) */
COLD static void sm_nap(uint32_t now, uint32_t ahead)
{
    const uint32_t cpt = g_pk_gw.cpt, tick = XTASK_GET_TICK();
    if (tick != g_pk_tickn) { g_pk_tick = now; g_pk_tickn = tick; }     /* it came just now, or while a piece was sent: never too early */
    if (now - g_pk_nap < 20u * cpt) {
        const uint32_t left = pk_tick_left(now, cpt);
        if (!left || ahead + left / (cpt / 15360u) > IQP_SMALL_N + SM_READY) return;
        if (g_hb.armed && (int32_t)(g_hb.due - now) < (int32_t)left) return;        /* the look first */
    }
    pk_nap();
}

COLD static void run_iq_stream_small(void *dev, uint32_t a0, uint32_t a1, uint32_t flags)
{
    const uint32_t base = get_live_dump_base(), frames = a0 & 0xffffu;
    g_hb.armed = 0u;            /* until the new request's numbers are in */
    const uint32_t stride = ((flags >> 12) & 15u) == 4u ? 4u : 2u, step = 4u * stride;
    cp_stream_t *const m = (cp_stream_t *)(uintptr_t)CP_STREAM_ADDR;
    const uint32_t resumed = ((flags & IQP_F_CONTINUE) && g_sm_on && g_pk_stride == stride && pk_ring_is_ours(base)) ? 1u : 0u;
    struct iqp_stats st;
    pk_stats_init(&st);
    pk_cycle_counter_start();
    if (g_pk_gw.cpt == 0u) {
        uint32_t c = 0u;
        for (int i = 0; i < 4; i++) c += pk_cycles_per_tick();
        g_pk_gw.cpt = c / 4u;
    }
    int ok = 1;
    if (!resumed) {
        const uint32_t bw = (flags >> 8) & 15u;
        sm_stop(base);
        if (bw == 4u || bw == 5u || g_pk_sub == 0u) g_pk_sub = (bw == 5u) ? 2u * PK_SUBFRAME : PK_SUBFRAME;
        g_pk_gw.c4k = g_pk_gw.cpt / (g_pk_sub / 4096u);
        g_pk_len = pk_ring_len(flags);
        g_pk_stride = stride;
        g_pk_ant.on = 0u;
        pk_cal_align();
#if PK_N3
        g_pk_dup2 = 0u;
#endif
        const uint32_t seq = cp_start_job(CP_OP_RESET);
        ok = seq && cp_wait_job(seq);
        if (ok) {
            pk_start(base, 0x0fu, flags);
            pk_nap();
#if PK_N3
            ok = n3_clean(base, 0x0fu, flags, 1u);
            m->out = SM_OUT;
#endif
            for (uint32_t i = 0; i < CP_STREAM_SLOTS; i++) g_sm_pkt[i].w[15] = 0u;
            const uint32_t wr = REG32(base + 0x5cu) - PK_RING_BASE;
            m->stop = 0u; m->freed = 0u; m->made = 0u; m->most = 0u;
            m->base = PK_RING_BASE; m->len = PK_RING_LEN; m->ptr = base + 0x5cu;
            m->off = g_sm_end = wr < PK_RING_LEN ? wr & ~1023u : 0u;
            m->flags = stride == 4u ? CP_FLG_STRIDE4 : 0u; m->dc = stride == 4u ? 3u : 2u;
            m->look_from = m->look_to = m->fresh_from = m->fresh = 0u;
            ok = ok && cp_start_job(CP_OP_STREAM) != 0u;
            g_pk_armed = g_sm_on = 1u;
        }
        g_sm_k = 0u;
        g_pk_gw.valid = g_pk_gw.pend_ms = g_pk_gw.open = 0u;
        g_hb.stale = 2u;        /* this one, and the one sent ahead before its answer was read */
    } else if (flags & IQP_F_HOLD) {
        search_hold(0u);
    }
    g_hb.len16 = a0 >> 16;
    if (g_hb.stale) {
        g_hb.stale--;
        if (g_hb.len16 != HB_HOME && g_hb.len16 != HB_FREE) g_hb.len16 = HB_NONE;
    }
    g_hb.at = hb_at(a1, g_hb.pos);
    const uint32_t spms = g_pk_sub / step, t0 = XTASK_GET_TICK();
    g_lat_base = base; g_lat[0] = g_lat[3] = 0u; g_lat[2] = ~0u;
#if PK_N3
    const uint32_t why = g_pk_dup2 ? IQP_STATUS(0u, IQP_FMT_IQ8_MRC4, 0u) : 0u;     /* the receiver's fault, not CP's: worth another start */
#else
    const uint32_t why = 0u;
#endif
    struct odji_rsp hdr = { ODJI_MAGIC, CMD_IQ_STREAM_PACKED, ok ? IQP_STATUS(IQP_SMALL_N, IQP_FMT_IQ8_MRC4, resumed) : why,
                            frames * IQP_SMALL_BYTES + (uint32_t)sizeof(st) };
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof(hdr)) < 0 || !ok) { sm_stop(base); return; }
    const uint32_t fast = flags & IQP_F_FAST_GAIN;
#if TG_GAIN_LAYOUT == 2
    fg_look(fast, resumed);
#else
    if (fast) { if (!resumed) g_fg.on = g_fg.failed = 0u; fg_look(); }
#endif
    uint32_t gap = 0u, cyc = 0u;
    while (st.frames < frames) {
        const uint32_t k = g_sm_k, w0 = REG32(DWT_CYCCNT);
        while (m->made == k) {
            const uint32_t now = REG32(DWT_CYCCNT), wr = REG32(base + 0x5cu) - PK_RING_BASE;
            /* a slot still on its way: the goggles are held up, and CP waits for it like we do. Else it is CP that is gone */
            if (now - w0 > (g_sm_pkt[k % CP_STREAM_SLOTS].w[15] ? 250u : 40u) * g_pk_gw.cpt) { ok = 0; break; }
            if (wr >= PK_RING_LEN) continue;
            if (now - g_pk_gw.t >= g_pk_gw.cpt / 8u) pk_gap_watch(wr, now);
            const uint32_t ahead = pk_ahead(g_sm_end, wr) / step, pos = g_hb.pos + ahead;
            if (g_pk_gw.open || g_pk_gw.pend_ms) g_hb.armed = 0u;       /* a pause: the look would come at the wrong place */
            else if (!g_hb.armed) hb_arm(base, pos, now, g_pk_gw.cpt);
            if (g_hb.armed && (int32_t)(now - g_hb.due) >= 0) { hb_take(now); continue; }
            sm_nap(now, ahead);
        }
        struct pkt_raw *const d = &g_sm_pkt[k % CP_STREAM_SLOTS];
        if (!ok || d->w[15]) { ok = 0; break; }
        const uint32_t c0 = REG32(DWT_CYCCNT), back = m->made - k;
        if (back * IQP_SMALL_N * step > st.max_backlog) st.max_backlog = back * IQP_SMALL_N * step;
        const cp_piece_t *const p = &m->p[k % CP_STREAM_SLOTS];
        uint8_t *const buf = (uint8_t *)(uintptr_t)(SM_OUT + (k % CP_STREAM_SLOTS) * IQP_SMALL_BYTES);
        struct iqp_frame_hdr *const fh = (struct iqp_frame_hdr *)buf;
        uint32_t *const ant = (uint32_t *)(void *)(buf + sizeof(*fh));
        /* the piece it lies in has it in front: up to two lines in the wrong place, once */
        if (!g_pk_gw.open && g_pk_gw.pend_ms) { gap += g_pk_gw.pend_ms * spms; st.pauses++; g_pk_gw.pend_ms = 0u; }
        const uint32_t lost = p->lost, looked = p->how == HB_KEEP && p->peak > g_pk_peak;
        /* an antenna only looked at does not pull the gain down */
        const uint32_t peak = looked ? g_pk_peak : p->peak;
        g_sm_end = (g_sm_end + (lost + IQP_SMALL_N) * step) % PK_RING_LEN;
        if (g_fg.left > 0) g_fg.left -= (int32_t)(lost * step);
        g_pk_full = looked ? 0u : p->full; g_pk_looked = p->looked; g_pk_peak = peak;
        fh->magic = IQP_MAGIC;
        fh->seq   = g_pk_seq++;
        fh->fmt   = (uint8_t)(IQP_FMT_IQ8_MRC4 | (gap ? IQP_FMT_PAUSE : 0u));
        fh->shift = (uint8_t)(fast ? fg_frame(base, g_sm_end, stride, peak, IQP_SMALL_N) : 0u);
        fh->n     = (uint16_t)IQP_SMALL_N;
        fh->peak  = (uint16_t)(peak > 0xffffu ? 0xffffu : peak);
        fh->lost  = lost + gap;
        for (int a = 0; a < 4; a++) ant[a] = IQP_IQ8_MRC4_POWER(p->ant_p[a]);
        ant[0] |= p->up << 24;
        ant[1] |= hb_word1(&g_hb.h, (int)g_hb.looked, (int)g_hb.side, (int)g_hb.used);
        ant[2] |= hb_word2(g_hb.gain);
        g_hb.looked = 0u;
        *(volatile uint32_t *)(void *)(buf + IQP_SMALL_BYTES - 4u) = 0x5a010000u | (g_sm_seq++ & 0xffffu);
        void *const pkt = PKT_INIT((void *)d, (void *)buf, IQP_SMALL_BYTES);
        d->w[5] = IQP_SMALL_BYTES; d->w[12] = (uint32_t)(uintptr_t)&sm_sent; d->w[15] = 1u;
        __asm__ volatile("dsb sy" ::: "memory");
        if (DEV_CONTROL(dev, USB_BULK_IN, pkt) != 0) { d->w[15] = 0u; ok = 0; break; }
        pk_lat(g_sm_end);
        cyc += REG32(DWT_CYCCNT) - c0;
        g_hb.pos += lost + gap + IQP_SMALL_N;
        g_hb.gaps += gap;
        st.lost += lost; st.paused += gap; st.samples += IQP_SMALL_N; st.frames++;
        gap = 0u;
        g_sm_k = k + 1u;
    }
    if (!ok || !(flags & IQP_F_KEEP)) sm_stop(base);
    st.ticks = XTASK_GET_TICK() - t0;
    st.pack_cycles_lo = cyc;
#if PK_N3
    st_n3(&st);
#endif
    for (int i = 0; i < 4; i++) st.lat[i] = g_lat[i];
    st.cycles_per_tick = g_pk_gw.cpt;
    if (ok) usb_send_all(dev, (const uint8_t *)&st, sizeof(st));
}

COLD static void run_iq_stream_packed(void *dev, uint32_t a0, uint32_t a1, uint32_t n,
                                      uint32_t flags)
{
    const uint32_t base = get_live_dump_base();
    uint32_t frames = a0 & 0xffffu, ant_mask = a1 & 0xffu;
    uint32_t fmt, stride;
    pk_args(&ant_mask, &n, flags, &fmt, &stride);
#if PK_N3
    if (!g_usb_wide) g_usb_wide = usb_pool_widen_n3(dev);
#endif
    if (frames == 0u) frames = 256u;
    uint32_t cached;
    uint8_t *const buf0 = pk_buffers(flags, &cached);
    const uint32_t need = n * 4u * stride;                          /* ring bytes per frame */
    const uint32_t frame_bytes = (fmt == IQP_FMT_IQ8X4 ? n * 8u : fmt == IQP_FMT_PH8X2 ? n * 2u + IQP_PH8X2_PRELUDE : n) +
                                 (uint32_t)sizeof(struct iqp_frame_hdr);
    uint8_t *const buf_base = (g_pk_fast && (flags & (IQP_F_COMBINE | IQP_F_FOUR)) && frame_bytes <= PK_FAST_LEN) ? g_pk_fast : buf0;
    const uint32_t buf_cached = (cached && buf_base == (uint8_t *)(uintptr_t)PK_OUT_CACHED) ? 1u : 0u;

    if (g_sm_on) sm_stop(base);
    const uint32_t resumed = ((flags & IQP_F_CONTINUE) && g_pk_len == pk_ring_len(flags) &&
                              pk_ring_is_ours(base) && g_pk_stride == stride) ? 1u : 0u;
    pk_cycle_counter_start();
    if (g_pk_gw.cpt == 0u) {
        /* once, and before the ring is armed: this takes 8 ms, a whole lap */
        uint32_t c = 0u;
        for (int i = 0; i < 4; i++) c += pk_cycles_per_tick();
        g_pk_gw.cpt = c / 4u;
    }
    if (!resumed) {
        const uint32_t bw = (flags >> 8) & 15u;
        /* two antennas of the same path mode come as [a b] in the bytes of one, at bw=4 and bw=5 (measured 2026-12-09) */
        g_pk_ant.comb = fmt == IQP_FMT_PH8X2 && ((bw == 4u && stride == 2u) || (bw == 5u && stride == 4u));
        if (bw == 4u || bw == 5u || g_pk_sub == 0u) g_pk_sub = (bw == 5u) ? 2u * PK_SUBFRAME : PK_SUBFRAME;
        g_pk_gw.c4k = g_pk_gw.cpt / (g_pk_sub / 4096u);
        g_pk_len = pk_ring_len(flags);
        g_pk_ant.on = TG_ANTS_METERS && ant_mask == TG_ANTS_MASK && fmt != IQP_FMT_IQ8X4;
        if (fmt == IQP_FMT_IQ8X4) pk_cal_align();      /* all four in one mode: the records clean */
        const uint32_t ants = g_pk_ant.on ? pk_antenna_start() : ant_mask;
        pk_start(base, ants, flags);
        g_pk_rd = 0u;
        g_pk_shift = 99u;
        g_pk_shift_b = 99u;
        g_pk_stride = stride;
        g_pk_gw.valid = 0u;
        g_pk_gw.pend_ms = 0u;
#if PK_N3
        if (!n3_clean(base, ants, flags, fmt == IQP_FMT_IQ8X4)) { pk_ring_stop(base); pk_refuse(dev, n, fmt); return; }
        g_pk_rd = (REG32(base + 0x5cu) - PK_RING_BASE) & ~15u;
        if (g_pk_rd >= PK_RING_LEN) g_pk_rd = 0u;
#endif
    } else if (flags & IQP_F_HOLD) {
        search_hold(0u);        /* a tune between two chunks released it */
    }
    g_pk_armed = 1u;
    const uint32_t spms = g_pk_sub / (4u * stride);         /* samples per millisecond */

    struct iqp_stats st;
    pk_stats_init(&st);
    g_lat_base = base; g_lat[0] = g_lat[3] = 0u; g_lat[2] = ~0u;
    const uint32_t t0 = XTASK_GET_TICK();
    struct odji_rsp hdr = { ODJI_MAGIC, CMD_IQ_STREAM_PACKED, IQP_STATUS(n, fmt, resumed),
                            frames * frame_bytes + (uint32_t)sizeof(st) };
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof(hdr)) < 0) {
        pk_ring_stop(base);
        return;
    }

    const uint32_t fast = flags & IQP_F_FAST_GAIN;
#if TG_GAIN_LAYOUT == 2
    fg_look(fast, resumed);
#else
    if (fast) { if (!resumed) g_fg.on = g_fg.failed = 0u; fg_look(); }
#endif

    if (cached) pk_cache_on();
    st.ccr = REG32(SCB_CCR);

    uint32_t rd = g_pk_rd, shift = g_pk_shift, shiftb = g_pk_shift_b, lost = 0u, gap = 0u, stalls = 0u, spins = 0u, other = 0u, busy = 0u;
    uint64_t cycles = 0u, usb_cycles = 0u;
    int ok = 1;
    while (st.frames < frames) {
        const uint32_t wr = REG32(base + 0x5cu);
        const uint32_t now = REG32(DWT_CYCCNT);
        if (wr < PK_RING_BASE || wr >= PK_RING_BASE + PK_RING_LEN) {
            VTASK_DELAY(1);
            if (++stalls > 500u) { ok = 0; break; }
            continue;
        }
        pk_gap_watch(wr - PK_RING_BASE, now);
        /* whole samples at any stride (a pause leaves the pointer 0, 32 or 64 bytes past a
         * subframe boundary, and the frame before it ends exactly there) */
        const uint32_t wr_off = (wr - PK_RING_BASE) & ~15u;
        uint32_t avail = (wr_off >= rd) ? (wr_off - rd) : (PK_RING_LEN - rd + wr_off);
        if (avail > st.max_backlog) st.max_backlog = avail;
        /* The writer is about to lap the reader: skip ahead and tell the receiver how much */
        if (avail > (PK_RING_LEN * 3u) / 4u) {
            const uint32_t keep = PK_RING_LEN / 4u;
            if (g_pk_ant.pending && (g_pk_ant.at + PK_RING_LEN - rd) % PK_RING_LEN <= avail - keep) {
                g_pk_ant.sent = g_pk_ant.a.now;         /* it took effect in what is skipped */
                g_pk_ant.smate = g_pk_ant.next;
                g_pk_ant.pending = 0u;
                other = 1u;
            }
            lost += (avail - keep) / (4u * stride);
            if (g_fg.left > 0) g_fg.left -= (int32_t)(avail - keep);
            rd = (wr_off + PK_RING_LEN - keep) % PK_RING_LEN;
            avail = keep;
        }
        /* Only now: a change takes effect up to 2 ms ahead of the writer, and with all but 2 ms of the ring unread (6 ms at
         * bw=4, 2 ms at bw=5) that would be a whole lap ahead of the reader */
        if (g_pk_ant.on && avail + 2u * g_pk_sub <= PK_RING_LEN) pk_antenna_watch(wr - PK_RING_BASE, g_pk_sub, PK_RING_LEN);
        /* A receiver pause lies ahead: the frame that reaches it ends there, and the next
         * one says how many samples the pause swallowed. While the pause is still being
         * measured, nothing past it is read. */
        uint32_t take = n, hold = 0u;
        if (g_pk_gw.open || g_pk_gw.pend_ms != 0u) {
            const uint32_t at = g_pk_gw.open ? g_pk_gw.pos : g_pk_gw.pend_pos;
            const uint32_t d = (at >= rd) ? at - rd : at + PK_RING_LEN - rd;
            if (d == 0u || d > avail) {         /* reached (or skipped over by an overrun) */
                if (g_pk_gw.open) {
                    hold = (d == 0u) ? 1u : 0u;
                } else {
                    gap += g_pk_gw.pend_ms * spms;
                    st.pauses++;
                    g_pk_gw.pend_ms = 0u;
                    other = 1u;         /* a pause is how the gain changes: the level after it is another one too */
                }
            } else if (d < need) {
                take = d / (4u * stride);
            }
        }
        if (g_pk_ant.pending) {
            const uint32_t d = (g_pk_ant.at >= rd) ? g_pk_ant.at - rd : g_pk_ant.at + PK_RING_LEN - rd;
            if (d == 0u) { g_pk_ant.sent = g_pk_ant.a.now; g_pk_ant.smate = g_pk_ant.next; g_pk_ant.pending = 0u; other = 1u; }
            else if (d / (4u * stride) < take) take = d / (4u * stride);
        }
        /* When the ring never runs dry (at bw=5 when the packer is behind) the task would never sleep, and about 5.4 s
         * later the radio resets and leaves USB (measured 6 of 6 times 2026-12-08; with a sleep every 16 frames, none in
         * 45 s). */
        if (busy > 16u) {
            busy = 0u;
            pk_nap();
            continue;
        }
        if (hold || avail < take * 4u * stride) {
            /* Packing and sending a frame takes most of its time, so the next one is nearly there, but a delay lasts until the next
             * tick and makes it up to 1 ms late. So only if that tick comes soon after the frame; otherwise wait here. Not
             * always: without any delay the radio restarts after 5 s (measured), its other tasks need the core too. */
            const uint32_t left = (((take * 4u * stride - (hold ? 0u : avail)) >> 6) * g_pk_gw.c4k) >> 6;
            const uint32_t tick = g_pk_gw.cpt - (now - g_pk_tick) % g_pk_gw.cpt;       /* cycles until the next one */
            const uint32_t nap = left > g_pk_gw.cpt * 3u / 8u || (tick >= left && tick - left < g_pk_gw.cpt / PK_LATE);
            if (hold || spins >= PK_SPINS || nap) {
                spins = 0u;
                busy = 0u;
                pk_nap();
                if (++stalls > 500u) { ok = 0; break; }
            } else {
                spins++;
                pk_spin(now, left + 64u);
            }
            continue;
        }
        spins = 0u;
        stalls = 0u;
        busy++;

        uint8_t *const buf = buf_base;
        struct iqp_frame_hdr *fh = (struct iqp_frame_hdr *)buf;
        if (shift > IQP_SHIFT_MAX_IQ44) {
            /* first frame after arming: no previous frame to take the level from */
            if (cached) pk_dcache_invalidate(PK_RING_BASE, PK_RING_LEN);
            shift = pk_pick_shift(fmt, pk_level(rd, n, stride), shift);
        } else if (other) {
            if (cached) {
                const uint32_t bytes = take * 4u * stride, first = PK_RING_LEN - rd < bytes ? PK_RING_LEN - rd : bytes;
                pk_dcache_invalidate(PK_RING_BASE + rd, first);
                if (first < bytes) pk_dcache_invalidate(PK_RING_BASE, bytes - first);
            }
            shift = pk_pick_shift(fmt, pk_level(rd, take, stride), IQP_SHIFT_MAX_IQ44 + 1u);
        }
        const uint32_t whole = !other && take == n;
        other = 0u;
        const uint32_t c0 = REG32(DWT_CYCCNT);
        const uint32_t ph2 = fmt == IQP_FMT_PH8X2;
        if (ph2) { g_pk_peak2[0] = g_pk_peak2[1] = 0u; if (shiftb > IQP_SHIFT_MAX_IQ44) shiftb = shift; }
        g_pk_full = g_pk_looked = 0u;
        uint32_t peak = pk_pack(&rd, take, stride, fmt, ph2 ? shift | shiftb << 8 : shift, cached, buf + sizeof(*fh) + (ph2 ? IQP_PH8X2_PRELUDE : 0u));
        if (take < 1024u) peak = g_pk_peak;     /* too few samples to judge the level by */
        g_pk_peak = peak;
        /* not while the meters are at a new gain and the samples still at the old one */
        if (g_pk_ant.on && whole && !g_pk_ant.pending && !(g_fg.on && g_fg.left > 0)) pk_antenna_scale(peak);
        fh->magic = IQP_MAGIC;
        fh->seq   = g_pk_seq++;
        if (ph2) {
            const uint32_t a = g_pk_ant.sent, b = g_pk_ant.smate, lo = a < b ? a : b, hi = a < b ? b : a;
            uint8_t *const pre = buf + sizeof(*fh);
            fh->fmt   = (uint8_t)(fmt | (gap ? IQP_FMT_PAUSE : 0u) | lo << 4);
            fh->shift = (uint8_t)shift;
            pre[0] = (uint8_t)hi; pre[1] = (uint8_t)shiftb; pre[2] = a != b ? IQP_PH8X2_PAIR : 0u; pre[3] = 0u;
        } else {
            fh->fmt   = (uint8_t)(fmt | (gap ? IQP_FMT_PAUSE : 0u) | (g_pk_ant.on ? g_pk_ant.sent << 4 : 0u));
            fh->shift = (uint8_t)shift;
        }
        if (fast) fh->shift = (uint8_t)fg_frame(base, rd, stride, peak, take);
        fh->n     = (uint16_t)take;
        fh->peak  = (uint16_t)(peak > 0xffffu ? 0xffffu : peak);
        fh->lost  = lost + gap;
        st.lost += lost;
        st.paused += gap;
        lost = 0u;
        gap = 0u;
        if (ph2) {
            shift = pk_pick_shift(fmt, take < 1024u ? peak : g_pk_peak2[0], shift);
            shiftb = pk_pick_shift(fmt, take < 1024u ? peak : g_pk_peak2[1], shiftb);
        } else shift = pk_pick_shift(fmt, peak, shift);
        if (buf_cached && !ph2) pk_dcache_clean((uint32_t)(uintptr_t)buf, frame_bytes);
        const uint32_t c1 = REG32(DWT_CYCCNT);
        cycles += (uint32_t)(c1 - c0);
        const int sent = usb_send_all(dev, buf, frame_bytes);
        /* The driver copies a frame into its own buffers with the core, through the cache (the USB session, 2026-12-09):
         * a two-antenna frame's 16 KiB need no write-back, so its lines are dropped instead of cleaned */
        if (buf_cached && ph2) pk_dcache_invalidate((uint32_t)(uintptr_t)buf, frame_bytes);
        usb_cycles += (uint32_t)(REG32(DWT_CYCCNT) - c1);
        if (sent < 0) { ok = 0; break; }
        st.frames++;
        st.samples += take;
    }

    if (cached) pk_cache_off();
    if (gap != 0u) {            /* a pause found after the last frame: the next chunk passes it on */
        g_pk_gw.pend_ms  = gap / spms;
        g_pk_gw.pend_pos = rd;
        st.pauses--;
    }
    g_pk_rd = rd;
    g_pk_shift = shift;
    g_pk_shift_b = shiftb;
    if (!ok || !(flags & IQP_F_KEEP)) pk_ring_stop(base);

    st.ticks = XTASK_GET_TICK() - t0;
    st.pack_cycles_lo = (uint32_t)cycles;
    st.pack_cycles_hi = (uint32_t)(cycles >> 32);
    st.usb_cycles_lo = (uint32_t)usb_cycles;
    st.usb_cycles_hi = (uint32_t)(usb_cycles >> 32);
#if PK_N3
    st_n3(&st);
#endif
    for (int i = 0; i < 4; i++) st.lat[i] = g_lat[i];
    st.cycles_per_tick = g_pk_gw.cpt;
    if (ok) {
        /* frames the receiver still expects are not coming if we bailed out; the stats
         * trailer is only meaningful after a complete stream */
        usb_send_all(dev, (const uint8_t *)&st, sizeof(st));
    }
}


COLD static int usb_send_all(void *dev, const uint8_t *src, uint32_t len)
{
    uint32_t sent = 0;
    uint32_t retries = 0;
    while (sent < len) {
        uint32_t chunk = len - sent;
        if (chunk > 65536u) chunk = 65536u;
        int n = DEV_WRITE(dev, 0, src + sent, chunk);
        if (n > 0) {
            sent += (uint32_t)n;
            retries = 0;
        } else {
            if (++retries > 500u) return -1;
            VTASK_DELAY(1);
        }
    }
    return (int)sent;
}

/* The USB driver sends usb0bulk10's IN data from a pool of five 2 KiB buffers, one transfer and one
 * zero-length packet per buffer, each with an interrupt: about 31 MB/s. Pointed at bigger buffers in
 * LK SRAM nobody uses, the same writes go out in 32 KiB transfers: 94 MB/s with 8 KiB frames, measured
 * 2026-12-09 (fw 01.00.1600). Each pool entry is node + 0x10 and holds the data pointer, then the
 * capacity at +8. Only a pool exactly as stock leaves it is changed. */
#define USB_POOL        0x61021bb8u
#define USB_POOL_NODES  5u
#define USB_NODE_SIZE   0x83cu
#define USB_NODE_CAP    0x800u
#define USB_NODE_MAGIC  0x0002f0b3u
#define USB_BIG_BASE    0x61100000u     /* 0x61100000..0x6117ffff: zero and untouched under load */
#define USB_BIG_CAP     0x8000u

COLD static uint32_t usb_pool_widen(void)
{
    if (REG32(USB_POOL + 4u * USB_POOL_NODES) != USB_NODE_SIZE) return 0u;
    for (uint32_t i = 0; i < USB_POOL_NODES; i++) {
        const uint32_t e = REG32(USB_POOL + 4u * i);
        if (e < 0x61000000u || e >= 0x61100000u || (e & 3u)) return 0u;
        if (REG32(e - 0x0cu) != USB_NODE_SIZE || REG32(e + 0x28u) != USB_NODE_MAGIC) return 0u;
        if (REG32(e) == USB_BIG_BASE + i * USB_BIG_CAP && REG32(e + 8u) == USB_BIG_CAP) continue;   /* done before */
        if (REG32(e) != e + 0x34u || REG32(e + 8u) != USB_NODE_CAP) return 0u;
    }
    for (uint32_t i = 0; i < USB_POOL_NODES; i++) {
        const uint32_t e = REG32(USB_POOL + 4u * i);
        __asm__ volatile("cpsid i" ::: "memory");
        REG32(e) = USB_BIG_BASE + i * USB_BIG_CAP;
        REG32(e + 8u) = USB_BIG_CAP;
        __asm__ volatile("dsb sy\n\tcpsie i" ::: "memory");
    }
    return 1u;
}

#ifdef HOOK_RAW_TEST
/* ==== Raw ring test: -DHOOK_RAW_TEST builds it in place of the packed stream (both do not fit) ====
 * The ring as it is, in windows straight from SHARERAM, the first 16 bytes of each overwritten with
 * magic, sequence, bytes lost so far and the write offset. Reader: usbbench raw (analog-tools/usb).
 * With IQP_F_CACHED the ring is read through the D-cache: uncached, the copies into the USB pool
 * reach 117 MB/s, under the ring's 122.88, keep the core 98 % busy and the radio reset after 30 s. */
#define CMD_RAW_TEST  44u   /* a0 windows (0: until a write fails), a1 ant mask, a2 IQP_F_* (bw, hold), a3 window bytes */
#define RAW_MAGIC     0x57415254u   /* "TRAW" */
#define RAW_STATS     0x53574152u   /* "RAWS" */
struct raw_stats {
    uint32_t magic, windows, lost_bytes, overruns, pauses, paused_ms, ticks, cpt;
    uint32_t usb_lo, usb_hi, max_backlog, stalls, win, len, ccr, fails;
    uint32_t ring_lo, ring_hi, slot0, slot1b, cur_nf, rx_ticks2, rx_ticks3, spare;
};

static void raw_test(void *dev, uint32_t windows, uint32_t ant_mask, uint32_t flags, uint32_t win)
{
    const uint32_t base = get_live_dump_base();
    struct raw_stats st;
    for (uint32_t i = 0; i < sizeof st / 4u; i++) ((volatile uint32_t *)&st)[i] = 0u;
    if (ant_mask == 0u) ant_mask = 0x0cu;
    pk_cycle_counter_start();
    if (g_pk_gw.cpt == 0u) {
        uint32_t c = 0u;
        for (int i = 0; i < 4; i++) c += pk_cycles_per_tick();
        g_pk_gw.cpt = c / 4u;
    }
    const uint32_t bw = (flags >> 8) & 15u;
    if (bw == 4u || bw == 5u || g_pk_sub == 0u) g_pk_sub = (bw == 5u) ? 2u * PK_SUBFRAME : PK_SUBFRAME;
    g_pk_gw.c4k = g_pk_gw.cpt / (g_pk_sub / 4096u);
    g_pk_len = PK_RING_MAX;
    win &= ~1023u;
    if (win < 4096u || win > 0x10000u) win = 0x10000u;
    pk_start(base, ant_mask, flags);
    g_pk_armed = 1u;
    const uint32_t cached = (flags & IQP_F_CACHED) ? 1u : 0u;       /* the ring read through the D-cache (MPU R13) */
    const uint32_t nap = ((flags >> 24) & 15u) ? ((flags >> 24) & 15u) : 16u;   /* windows between sleeps */
    if (cached) pk_cache_on();
    g_pk_gw.valid = 0u;
    g_pk_gw.pend_ms = 0u;
    const uint32_t len = PK_RING_LEN;

    struct odji_rsp hdr = { ODJI_MAGIC, CMD_RAW_TEST, win, 0xffffffffu };
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof hdr) < 0) { pk_ring_stop(base); return; }

    const uint32_t t0 = XTASK_GET_TICK();
    uint64_t usb = 0u;
    uint32_t rd = 0u, seq = 0u, busy = 0u, stalls = 0u, lastw = 0xffffffffu;
    uint64_t ring = 0u;
    const uint32_t tk2 = REG32(RXDFE_TICKS(2)), tk3 = REG32(RXDFE_TICKS(3));
    while (windows == 0u || seq < windows) {
        const uint32_t wr = REG32(base + 0x5cu);
        if (wr < PK_RING_BASE || wr >= PK_RING_BASE + len) {
            VTASK_DELAY(1);
            if (++stalls > 500u) { st.fails++; break; }
            continue;
        }
        stalls = 0u;
        if (lastw != 0xffffffffu) ring += (wr >= lastw) ? wr - lastw : wr + len - lastw;
        lastw = wr;
        pk_gap_watch(wr - PK_RING_BASE, REG32(DWT_CYCCNT));
        if (g_pk_gw.pend_ms) { st.pauses++; st.paused_ms += g_pk_gw.pend_ms; g_pk_gw.pend_ms = 0u; }
        const uint32_t off = (wr - PK_RING_BASE) & ~15u;
        uint32_t avail = (off >= rd) ? off - rd : len - rd + off;
        if (avail > st.max_backlog) st.max_backlog = avail;
        if (avail > len - 2u * win) {           /* the writer is about to lap us: skip to two windows behind it */
            const uint32_t keep = win;
            const uint32_t nrd = (off + len - keep) % len;
            st.lost_bytes += (avail - keep);
            st.overruns++;
            rd = nrd - nrd % 1024u;
            continue;
        }
        if (busy >= nap) { busy = 0u; VTASK_DELAY(1); continue; }   /* the radio resets after ~5 s without a sleep */
        if (avail < win) { VTASK_DELAY(1); continue; }
        /* rd + win may cross the end of the ring: send to the end, the rest from the start */
        const uint32_t first = (len - rd < win) ? len - rd : win;
        if (cached) {
            pk_dcache_invalidate(PK_RING_BASE + rd, first);
            if (first < win) pk_dcache_invalidate(PK_RING_BASE, win - first);
        }
        uint32_t *h = (uint32_t *)(uintptr_t)(PK_RING_BASE + rd);
        h[0] = RAW_MAGIC; h[1] = seq; h[2] = st.lost_bytes; h[3] = off;
        if (cached) pk_dcache_clean(PK_RING_BASE + rd, 16u);   /* else a later eviction writes it over newer samples */
        const uint32_t c0 = REG32(DWT_CYCCNT);
        int ok = usb_send_all(dev, (const uint8_t *)(uintptr_t)(PK_RING_BASE + rd), first) >= 0;
        if (ok && first < win) ok = usb_send_all(dev, (const uint8_t *)(uintptr_t)PK_RING_BASE, win - first) >= 0;
        usb += (uint32_t)(REG32(DWT_CYCCNT) - c0);
        if (!ok) { st.fails++; break; }
        rd = (rd + win) % len;
        seq++;
        busy++;
    }
    if (cached) pk_cache_off();
    pk_ring_stop(base);
    st.magic = RAW_STATS; st.windows = seq; st.ticks = XTASK_GET_TICK() - t0; st.cpt = g_pk_gw.cpt;
    st.ring_lo = (uint32_t)ring; st.ring_hi = (uint32_t)(ring >> 32);
#if TUNE_LAYOUT == 2
    st.slot0 = REG32(TUNE_SLOT_A); st.slot1b = REG32(TUNE_SLOT_BW); st.cur_nf = REG32(TUNE_CUR_NF);
#else
    st.slot0 = REG32(TUNE_SCAN_BW); st.slot1b = REG32(TUNE_SLOT_B_BW); st.cur_nf = REG32(TUNE_CUR_NF);
#endif
    st.rx_ticks2 = REG32(RXDFE_TICKS(2)) - tk2; st.rx_ticks3 = REG32(RXDFE_TICKS(3)) - tk3;
    st.usb_lo = (uint32_t)usb; st.usb_hi = (uint32_t)(usb >> 32); st.win = win; st.len = len; st.ccr = REG32(SCB_CCR);
    if (!st.fails) usb_send_all(dev, (const uint8_t *)&st, sizeof st);
}
#endif

COLD static void send_rsp(void *dev, uint32_t cmd, uint32_t status,
                     const void *payload, uint32_t len)
{
    struct odji_rsp hdr;
    hdr.magic  = ODJI_MAGIC;
    hdr.cmd    = cmd;
    hdr.status = status;
    hdr.len    = len;
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof(hdr)) < 0) return;
    if (len > 0 && payload != NULL) {
        usb_send_all(dev, (const uint8_t *)payload, len);
    }
}

static void odji_sdr_task(void *arg);
static void odji_sdr_task_big(void *arg)
{
    uint8_t fast[PK_FAST_LEN] __attribute__((aligned(32)));
    if (((uintptr_t)fast >> 20) == 0x200u) g_pk_fast = fast;
    odji_sdr_task(arg);
}

COLD static void odji_sdr_task(void *arg)
{
    (void)arg;
    VTASK_DELAY(300);

    void *dev = NULL;
    for (int i = 0; i < 50 && !dev; i++) {
        dev = DEV_FIND_NAME("usb0bulk10");
        if (!dev) VTASK_DELAY(200);
    }
    if (!dev) {
        for (;;) VTASK_DELAY(1000);
    }

    uint32_t dev_id = *(uint32_t *)((uint8_t *)dev + 12);
    void *opened = DEV_OPEN_ID(dev_id, 3u);
    if (!opened) {
        for (;;) VTASK_DELAY(1000);
    }

    for (;;) {
        int n = DEV_READ(opened, 0, g_rx_buf, sizeof(g_rx_buf));
        if (n < 0) {
            VTASK_DELAY(20);
            continue;
        }
        if (n < (int)sizeof(struct odji_req)) {
            continue;
        }

        const struct odji_req *req = (const struct odji_req *)g_rx_buf;
        if (req->magic != ODJI_MAGIC) {
            continue;
        }
        if (!g_usb_wide) g_usb_wide = usb_pool_widen();

        switch (req->cmd) {
        case CMD_PING: {
            uint32_t base = get_live_dump_base();
            uint32_t info[8];
            info[0] = XTASK_GET_TICK();
            info[1] = REG32(base + 0x00u);
            info[2] = REG32(base + 0x24u);
            info[3] = REG32(base + 0x2cu);
            info[4] = REG32(0x52040000u);
            info[5] = REG32(0x5200c000u);
            info[6] = base;
            info[7] = g_usb_wide;
            send_rsp(opened, CMD_PING, IQP_PROTO, info, sizeof(info));
            break;
        }
        case CMD_READ_MEM: {
            uint32_t addr = req->a0;
            uint32_t len  = req->a1;
            if (len > READ_MAX) len = READ_MAX;
            send_rsp(opened, CMD_READ_MEM, 0u, (const void *)(uintptr_t)addr, len);
            break;
        }
        case CMD_W32_BATCH: {
            uint32_t pairs = req->a0;
            /* all that it announces, or nothing: the rest of the buffer is an older request's */
            if (pairs > 64u || (uint32_t)n < sizeof(struct odji_req) + pairs * 8u) pairs = 0u;
            const uint32_t *kv = (const uint32_t *)(g_rx_buf + sizeof(struct odji_req));
            uint32_t ok = 0u;
            for (uint32_t i = 0; i < pairs; i++) {
                uint32_t a = kv[i * 2u] & ~3u;
                if (is_write_forbidden(a)) continue;
                REG32(a) = kv[i * 2u + 1u];
                ok++;
            }
            send_rsp(opened, CMD_W32_BATCH, ok, NULL, 0u);
            break;
        }
        case CMD_TUNE_5G: {
            uint32_t nf = req->a0 & 0xffffu;
            if (!is_valid_nf(nf)) {
                uint32_t err = 0xe0000002u;
                send_rsp(opened, CMD_TUNE_5G, err, &err, 4u);
                break;
            }
            uint32_t ms = 0u;
#if TUNE_LAYOUT == 2
            g_n3_nf = nf;
#endif
            uint32_t cur = tune_5g_sync(nf, &ms);
            uint32_t res[2] = { cur, ms };
            send_rsp(opened, CMD_TUNE_5G, (cur == nf) ? 0u : 0xe0000003u, res, sizeof(res));
            break;
        }
#if TG_GAIN_LAYOUT == 2
        case CMD_N3_GAIN:
            send_rsp(opened, CMD_N3_GAIN, n3_gain_ask((int32_t)req->a0), NULL, 0u);
            break;
#endif
#ifdef HOOK_RAW_TEST
        case CMD_RAW_TEST: {
            raw_test(opened, req->a0, req->a1, req->a2, req->a3);
            break;
        }
#else
        case CMD_IQ_STREAM_PACKED: {
            if (req->a3 & IQP_F_CP_OFFLOAD) run_iq_stream_small(opened, req->a0, req->a1, req->a3);
            else run_iq_stream_packed(opened, req->a0, req->a1, req->a2, req->a3);
            break;
        }
#endif
        case CMD_RESTORE_DIGITAL: {
            restore_digital_stock();
            uint32_t ok = REG32(TUNE_SCAN_BW);
            send_rsp(opened, CMD_RESTORE_DIGITAL, 0u, &ok, 4u);
            break;
        }
        default:
            send_rsp(opened, req->cmd, 0xdead0001u, NULL, 0u);
            break;
        }
    }
}

__attribute__((section(".text.entry")))
int odji_omc_hook(void)
{
    /* Map SHARERAM 0x73000000..0x733fffff RW via unused MPU region R12 */
    map_shareram_mpu_r12();

    /* Zero .bss in already-RW former LK SRAM (0x61180000, MPU R4) */
    extern uint32_t __bss_start, __bss_end;
    for (uint32_t *p = &__bss_start; p < &__bss_end; p++) {
        *p = 0u;
    }

    int ret = STOCK_OMC_INIT();

    struct kal_task_attr attr;
    attr.name       = "odji_sdr";
    attr.stack_buf  = NULL;
    attr.stack_size = 0x1000u + PK_FAST_LEN + 0x400u;
    attr.priority   = 0x1au;
    attr.flags      = 0u;
    attr.entry      = odji_sdr_task_big;
    attr.arg        = NULL;
    attr.rsv[0]     = 0u;
    attr.rsv[1]     = 0u;
    attr.rsv[2]     = 0u;

    (void)KAL_TASK_CREATE(&g_task_handle, &attr);
    if (!g_task_handle) {               /* no room for the big stack: as before */
        attr.stack_size = 0x1000u;
        attr.entry = odji_sdr_task;
        (void)KAL_TASK_CREATE(&g_task_handle, &attr);
    }
    return ret;
}
