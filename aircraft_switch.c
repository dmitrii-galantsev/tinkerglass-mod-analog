/*
 * analog — the ANALOG row in the stock Select Aircraft menu
 * (Goggles 3, fw 01.00.1600, and Goggles N3, fw 01.00.0900; class map: RE-aircraft-switch.md).
 *
 * Select Aircraft is one radio-group item fed by
 * DuStatusMenuUavSwitchItemMenuDataSource: the group asks it for its tiles
 * (class vtable slots Size and At) and reports a press through a ref whose
 * setter, DuStatusMenuUavSwitchDataSource_OnSetToSetUavType(index), would
 * open the "switch aircraft?" dialog. Three pointers are replaced:
 *
 *   vtable Size   stock count + 1
 *   vtable At     the extra index returns a copy of a stock tile, "ANALOG"
 *   GOT setter    the extra index asks the analog radio to take over and
 *                 closes the menus; while analog, another aircraft is
 *                 committed as the dialog's Switch button does, without
 *                 the dialog; every other press stays stock
 *
 * That vtable belongs to this one list, and all refs to the setter are built
 * from that one GOT slot, so nothing else in the UI is affected. Before
 * patching, each pointer must equal the exported symbol expected there: the
 * first definition in global scope, which is what the dynamic linker bound
 * the slot to. That is DJI's function or another preloaded mod's wrapper of
 * it (aircraft_list wraps At); the hooks call through whichever it is.
 *
 * This side only writes analog-enter and then menu.cmd in the analog dir, for
 * the entry worker (entry.c), and closes the stock menus the way a finished
 * aircraft switch does.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <fcntl.h>
#include <pthread.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include "tg.h"
#include "gen/tg_analog_contract.h"
#include "clip_poll.h"
#include "entry.h"
#include "playback.h"
#include "see_through.h"
#include "record.h"
#include "stock_ui.h"

TG_MOD("analog");

#define BUILD_LINE "ro.build.version.incremental=" TG_STOCK_MENU_BUILD

/* GOT slot of OnSetToSetUavType, relative to the tile class vtable. Relative
 * to a symbol because libew_gls.so is not linked at address 0. */
#define SET_GOT_FROM_VMT TG_STOCK_MENU_SET_GOT
/* GOT slots of DuStatusMenuUavSwitchDataSource_onCommit, the dialog's commit
 * slot, and of the class onCommit casts its sender to. */
#define COMMIT_GOT_FROM_VMT TG_STOCK_MENU_COMMIT_GOT
#define BOX_GOT_FROM_VMT TG_STOCK_MENU_BOX_GOT

#define SLOT_SIZE 11
#define SLOT_AT   12

/* MxBindableMenuItemData */
#define TILE_VALUE 32    /* MxBindableMenuItemIndexedImageValue (picture) */
#define TILE_TITLE 128
#define TILE_IDENT 136   /* accessibility id */
#define TILE_TYPE  144
#define TILE_TYPE_UAV_SWITCH 0x17
/* DuStatusMenuUavSwitchDataSource: the current aircraft's row */
#define UAV_INDEX 0x230
#define UAV_PENDING 0x234           /* what onCommit switches to */
#define UAV_DIRECT 0x271            /* set: the stock setter switches without asking */
/* MxMessageBoxMessageBox: the pressed button; onCommit switches unless it is 0 (Cancel) */
#define BOX_BUTTON 0xe38
#define BOX_SWITCH 1

typedef struct { void *obj; void *fn; } slot_t;   /* EW slot, by value */

typedef struct {
    void **ds_vmt;                  /* tile data source class vtable */
    void **set_slot;                /* GOT entry of the press setter */
    int   (*size)(void *ds);
    void *(*at)(void *ds, int index);
    void  (*set)(void *self, int index);
    void  *dismiss;                 /* stock "switch done, close menus" slot */
    const void *value_class;
    void *(*new_str)(const char *);
    void *(*share_str)(void *);
    void *(*new_obj)(const void *cls, long arg);
    void *(*copy_tile)(void *tile);
    void  (*post)(slot_t slot, void *sender);
    void  (*set_bitmap)(void *value, void *bitmap);   /* optional: the picture */
    void **commit_slot;             /* optional, all four: switch without the dialog */
    void  *commit;
    void **box_slot;
    const void *box_class;
} ew_syms_t;

static const tg_host *H;
static char g_dir[64] = "";        /* the analog radio's command dir */
static ew_syms_t g_ew;
static int g_row = -1;              /* index of the ANALOG row last handed to the menu */

/* The hooks also run in host tests, where no loader ever sets H. */
#define NOTE(lvl, ...) do { if (H) TG_LOG(H, lvl, __VA_ARGS__); } while (0)

/* ---- command files ------------------------------------------------------ */

static int write_file(const char *path, const char *text)
{
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0666);
    if (fd < 0) return 0;
    ssize_t len = (ssize_t)strlen(text);
    int ok = write(fd, text, (size_t)len) == len;
    close(fd);
    return ok;
}

/* analog-enter first: it qualifies the command (the consumer ignores it
 * when it is older than 5 s). menu.cmd is renamed into place because the
 * consumer polls it and deletes whatever it finds, even a file that is
 * still empty. */
static int request_analog(void)
{
    char enter[96], tmp[96], cmd[96];
    snprintf(enter, sizeof enter, "%s/analog-enter", g_dir);
    snprintf(tmp, sizeof tmp, "%s/menu.cmd.tmp", g_dir);
    snprintf(cmd, sizeof cmd, "%s/menu.cmd", g_dir);
    if (write_file(enter, "1\n") && write_file(tmp, "analog\n") &&
        rename(tmp, cmd) == 0)
        return 1;
    unlink(enter);
    return 0;
}

int request_digital(void)
{
    char leave[96];
    snprintf(leave, sizeof leave, "%s/analog-leave", g_dir);
    if (write_file(leave, "1\n")) return 1;
    NOTE(TG_WARN, "an aircraft was chosen, but the leave marker cannot be written");
    return 0;
}

/* ---- hooks (UI thread) -------------------------------------------------- */

/* Built anew for every list: EW garbage-collects strings and objects that no
 * live object refers to, so none may be cached here. */
static void *make_tile(void *ds)
{
    /* The first aircraft tile is the template: a mod below may leave rows
     * out (NULL), so row 0 may have none. */
    char *stock = NULL;
    for (int i = 0, n = g_ew.size(ds); i < n && !stock; i++) {
        char *t = g_ew.at(ds, i);
        if (t && *(int32_t *)(t + TILE_TYPE) == TILE_TYPE_UAV_SWITCH) stock = t;
    }
    if (!stock) return NULL;
    void *title = g_ew.new_str("ANALOG");
    void *value = g_ew.new_obj(g_ew.value_class, 0);
    void *icon = value && g_ew.set_bitmap ? stock_ui_icon() : NULL;
    if (icon) g_ew.set_bitmap(value, icon);
    char *tile = title && value ? g_ew.copy_tile(stock) : NULL;
    if (!tile) return NULL;
    title = g_ew.share_str(title);
    *(void **)(tile + TILE_TITLE) = title;
    *(void **)(tile + TILE_IDENT) = title;
    *(void **)(tile + TILE_VALUE) = value;
    return tile;
}

/* ANALOG is index n, after the table. Indices stay table indices when a mod
 * below leaves rows out (NULL): the radio group numbers rows by At's index,
 * skipped ones counted (checked on the goggles with aircraft_list). */
static int hook_size(void *ds)
{
    int n = g_ew.size(ds);
    stock_ui_row(n > 0 ? n : -1);   /* before the list asks which row is selected */
    return n > 0 ? n + 1 : n;
}

static void *hook_at(void *ds, int index)
{
    if (index != g_ew.size(ds)) return g_ew.at(ds, index);
    void *tile = make_tile(ds);
    g_row = tile ? index : -1;
    if (!tile) NOTE(TG_INFO, "no ANALOG row: tile not built");
    return tile;                     /* the radio group skips NULL */
}

/* What the dialog's Switch button posts, with a box that was never shown. */
static int switch_now(void *self, int index)
{
    if (!g_ew.commit || *((uint8_t *)self + UAV_DIRECT)) return 0;
    char *box = g_ew.new_obj(g_ew.box_class, 0);
    if (!box) return 0;
    *(int32_t *)(box + BOX_BUTTON) = BOX_SWITCH;
    *(int32_t *)((char *)self + UAV_PENDING) = index;
    g_ew.post((slot_t){ self, g_ew.commit }, box);
    return 1;
}

static void hook_set(void *self, int index)
{
    if (g_row < 0 || index != g_row) {
        /* Another aircraft: while analog, it is committed without the stock
         * question, and the radio goes digital in that commit (stock_ui.c). */
        int analog = stock_ui_analog();
        if (!analog || *(int32_t *)((char *)self + UAV_INDEX) != index) {
            if (!analog || !switch_now(self, index)) g_ew.set(self, index);
            if (analog) return;
        } else {
            /* Back to the aircraft the UI still has: the stock setter sees
             * nothing to do, so the menus are closed here. */
            g_ew.post((slot_t){ self, g_ew.dismiss }, self);
        }
        /* Also when the radio is digital as far as we know: the entry worker
         * (it owns the conf and the heavier writes) consumes the marker. */
        request_digital();
        return;
    }
    if (stock_ui_flying()) {
        NOTE(TG_INFO, "ANALOG refused: the aircraft is armed");
        stock_ui_refuse();
        g_ew.post((slot_t){ self, g_ew.dismiss }, self);        /* the picture and the reason, not a menu */
        return;
    }
    /* Written here, not deferred to a thread: analog-enter must be fresh
     * when the menus close, and the two small writes are over before the
     * dismiss below is even visible. If they fail, the menu stays open and
     * nothing pretends the switch happened. */
    if (!request_analog()) {
        NOTE(TG_WARN, "ANALOG pressed, but the command files cannot be written");
        return;
    }
    NOTE(TG_INFO, "ANALOG -> menu.cmd");
    /* Posted, not called: the pressed row is still on the stack. */
    g_ew.post((slot_t){ self, g_ew.dismiss }, self);
}

/* ---- install ------------------------------------------------------------ */

/* Vtable and GOT are RELRO: read-only after load, and left read-only. */
static int poke(void **slot, void *value)
{
    uintptr_t ps = (uintptr_t)sysconf(_SC_PAGESIZE);
    void *page = (void *)((uintptr_t)slot & ~(ps - 1));
    if (mprotect(page, ps, PROT_READ | PROT_WRITE) != 0) return 0;
    __atomic_store_n(slot, value, __ATOMIC_RELEASE);
    mprotect(page, ps, PROT_READ);
    return 1;
}

static int install(const ew_syms_t *s)
{
    if (!s->ds_vmt || !s->set_slot || !s->size || !s->at || !s->set ||
        !s->dismiss || !s->value_class || !s->new_str || !s->share_str ||
        !s->new_obj || !s->copy_tile || !s->post) {
        NOTE(TG_WARN, "not installed: missing symbol");
        return 0;
    }
    void **size = &s->ds_vmt[SLOT_SIZE], **at = &s->ds_vmt[SLOT_AT];
    if (*size != (void *)s->size || *at != (void *)s->at ||
        *s->set_slot != (void *)s->set) {
        NOTE(TG_WARN, "not installed: unexpected class layout");
        return 0;
    }
    g_ew = *s;
    if (!s->commit_slot || !s->commit || !s->box_slot || !s->box_class ||
        *s->commit_slot != s->commit || *s->box_slot != s->box_class) {
        g_ew.commit = NULL;
        NOTE(TG_INFO, "leaving analog asks first: unexpected commit layout");
    }
    /* Size last: the list must not grow before At and the setter know the
     * extra row. Without it the other two behave like stock. */
    if (!poke(s->set_slot, (void *)hook_set) ||
        !poke(at, (void *)hook_at) ||
        !poke(size, (void *)hook_size)) {
        NOTE(TG_ERROR, "not installed: mprotect failed");
        return 0;
    }
    NOTE(TG_INFO, "installed: ANALOG added to Select Aircraft");
    return 1;
}

/* The line must be exactly BUILD_LINE. */
static int build_ok(const char *prop)
{
    size_t len = strlen(BUILD_LINE);
    while (prop) {
        if (!strncmp(prop, BUILD_LINE, len) &&
            (prop[len] == 0 || prop[len] == '\n' || prop[len] == '\r'))
            return 1;
        prop = strchr(prop, '\n');
        if (prop) prop++;
    }
    return 0;
}

#ifdef TG_ANALOG_TEST
/* Host tests reach into the statics through this file being #included. */
void test_reset(void)
{
    memset(&g_ew, 0, sizeof g_ew);
    g_row = -1;
}
#else   /* the device side ---------------------------------------------------- */

#include <dlfcn.h>
#include "tg_sym.h"

static void resolve(void *h, ew_syms_t *s)
{
    memset(s, 0, sizeof *s);
#define SYM(field, name) (*(void **)(&s->field) = dlsym(h, name))
    SYM(ds_vmt, "__vmt_DuStatusMenuUavSwitchItemMenuDataSource");
    SYM(dismiss, "DuStatusMenuUavSwitchDataSource_DismissCurrentMenu");
    SYM(value_class, "__vmt_MxBindableMenuItemIndexedImageValue");
    SYM(new_str, "EwNewStringAnsi");
    SYM(share_str, "EwShareString");
    SYM(new_obj, "EwNewObjectIndirect");
    SYM(copy_tile, "MxBindableMenuItemData_CreateCopy");
    SYM(post, "EwPostSignal");
    SYM(set_bitmap, "MxBindableMenuItemIndexedImageValue_OnSetBitmap");
    SYM(box_class, "__vmt_MxMessageBoxMessageBox");
#undef SYM
    /* The vtable slots (bound by symbol) and the GOT hold the first
     * definition: a preloaded mod's wrapper if there is one (stock_ui.c's for
     * onCommit), else DJI's. Checked against it and chained through it. */
#define FIRST(field, name) (*(void **)(&s->field) = tg_sym(name))
    FIRST(size, "DuStatusMenuUavSwitchItemMenuDataSource_Size");
    FIRST(at, "DuStatusMenuUavSwitchItemMenuDataSource_At");
    FIRST(set, "DuStatusMenuUavSwitchDataSource_OnSetToSetUavType");
    FIRST(commit, "DuStatusMenuUavSwitchDataSource_onCommit");
#undef FIRST
    if (s->ds_vmt) {
        s->set_slot = (void **)((char *)s->ds_vmt + SET_GOT_FROM_VMT);
        s->commit_slot = (void **)((char *)s->ds_vmt + COMMIT_GOT_FROM_VMT);
        s->box_slot = (void **)((char *)s->ds_vmt + BOX_GOT_FROM_VMT);
    }
}

/* The loader runs before dji_glasses has loaded libew_gls.so. */
static void *worker(void *arg)
{
    (void)arg;
    for (int i = 0; i < 160; i++) {   /* up to 40 s */
        void *h = dlopen("libew_gls.so", RTLD_NOW | RTLD_NOLOAD);
        if (!h) h = dlopen("/system/lib64/libew_gls.so", RTLD_NOW | RTLD_NOLOAD);
        if (h) {
            ew_syms_t s;
            resolve(h, &s);
            if (install(&s)) {
                record_start(H);
                playback_start(H, g_dir);
                see_through_start(H);
                clip_poll_start(H);
                stock_ui_start(H);
            } else stock_ui_no_lookup();
            return NULL;
        }
        usleep(250 * 1000);
    }
    NOTE(TG_WARN, "not installed: libew_gls.so never loaded");
    stock_ui_no_lookup();
    return NULL;
}

__attribute__((visibility("default")))
int tg_mod_init(const tg_host *host)
{
    H = host;
    snprintf(g_dir, sizeof g_dir, "%s", TG_PATH_ANALOG_DIR);
    mkdir(g_dir, 0755);   /* best effort; the radio side may have made it, and
                             a missing dir only means the press does nothing */

    char buf[16384];
    int fd = open("/system/build.prop", O_RDONLY | O_CLOEXEC);
    ssize_t n = fd >= 0 ? read(fd, buf, sizeof buf - 1) : -1;
    if (fd >= 0) close(fd);
    buf[n > 0 ? n : 0] = 0;
    if (!build_ok(buf)) {
        /* The offsets above are for this one build; on anything else the
           pointer checks would fail anyway, but fail before patching. */
        TG_LOG(H, TG_WARN, "off: needs the firmware of build " TG_STOCK_MENU_BUILD);
        return 0;
    }

    pthread_t th;
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
    int r = pthread_create(&th, &a, worker, NULL);
    pthread_attr_destroy(&a);
    if (r != 0) {
        TG_LOG(H, TG_ERROR, "off: no worker thread");
        stock_ui_no_lookup();
    }
    if (analog_entry_start(host) != 0)   /* consumes the press files */
        TG_LOG(H, TG_ERROR, "off: no entry thread");
    return 0;   /* everything above only declined; the start stays healthy */
}
#endif
