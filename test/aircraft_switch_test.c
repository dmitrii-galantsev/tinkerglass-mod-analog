/*
 * Host test for the analog mod's Select Aircraft patch (x86-64, no device).
 *
 * The fake below follows the stock code path on fw 1600 (see
 * ../RE-aircraft-switch.md): the radio group walks its data source through
 * the class vtable (Size/At), copies each returned tile, and a press goes
 * through a ref whose setter was read from the GOT. Vtable and GOT live in
 * read-only pages, like RELRO on the device.
 */
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#define TG_ANALOG_TEST 1
#include "../aircraft_switch.c"
static int analog_on, told_row;
int stock_ui_analog(void) { return analog_on; }
void stock_ui_row(int row) { told_row = row; }
static int flies, refusals;
int stock_ui_flying(void) { return flies; }
void stock_ui_refuse(void) { refusals++; }
void *stock_ui_icon(void) { return NULL; }

static int fails;
#define CHECK(cond, msg) do { \
    if (!(cond)) { printf("FAIL: %s\n", msg); fails++; } \
} while (0)

/* ---- fake EW runtime + stock classes ---- */
#define TILE_BYTES 152                     /* MxBindableMenuItemData */
#define MAX_TILES  13                      /* stock LUT size */

static unsigned char tiles[MAX_TILES][TILE_BYTES] __attribute__((aligned(8)));
static unsigned char copies[64][TILE_BYTES] __attribute__((aligned(8)));
static int ncopies, n_tiles, panics;
static char stock_value[8], blank_value[8], value_class[8], box_class[8];
static char box[0xe40] __attribute__((aligned(8)));
static int box_fails;
static char strings[64][16];
static int nstrings, str_fails, obj_fails;
static int stock_set_calls, stock_set_index;
static int dismissed_posts;
static void *post_obj, *post_fn, *post_sender;
static struct { void **vmt; } ds;
static char uav_ds[0x278] __attribute__((aligned(8)));                     /* the stock switch data source */

static void *rd(const void *o, int off) { void *p; memcpy(&p, (const char *)o + off, 8); return p; }
static void wr(void *o, int off, const void *p) { memcpy((char *)o + off, &p, 8); }

static int stock_size(void *d) { (void)d; return n_tiles; }
static void *stock_at(void *d, int i)
{
    (void)d;
    if ((unsigned)i >= MAX_TILES) { panics++; return NULL; } /* EwPanic */
    return tiles[i];
}
static void stock_set(void *self, int i) { (void)self; stock_set_calls++; stock_set_index = i; }

/* Another preloaded mod's wrappers (aircraft_list wraps At and leaves rows
 * out with NULL): the symbol lookup and the slots both hold these. */
static int wrap_calls, wrap_skip = -1;
static int wrap_size(void *d) { wrap_calls++; return stock_size(d); }
static void *wrap_at(void *d, int i) { wrap_calls++; return i == wrap_skip || wrap_skip == 99 ? NULL : stock_at(d, i); }
static void wrap_set(void *self, int i) { wrap_calls++; stock_set(self, i); }
static void stock_dismiss(void *self, void *sender) { (void)self; (void)sender; }
static void stock_commit(void *self, void *sender) { (void)self; (void)sender; }
static void *fake_new_str(const char *s)
{
    if (str_fails) return NULL;
    snprintf(strings[nstrings & 63], 16, "%s", s);
    return strings[nstrings++ & 63];
}
static int shared;
static void *fake_share(void *s) { shared++; return s; }
static void *fake_new_obj(const void *cls, long arg)
{
    (void)arg;
    if (cls == box_class) return box_fails ? NULL : memset(box, 0, sizeof box);
    return cls == value_class && !obj_fails ? blank_value : NULL;
}
static void *fake_copy(void *t) { return memcpy(copies[ncopies++ & 63], t, TILE_BYTES); }
static void fake_post(slot_t s, void *sender)
{
    dismissed_posts += s.fn == (void *)stock_dismiss;
    post_obj = s.obj; post_fn = s.fn; post_sender = sender;
}

static void **vmt_page, **got_page;
static ew_syms_t syms;

static void fake_reset(int ntiles)
{
    mprotect(vmt_page, 4096, PROT_READ | PROT_WRITE);
    mprotect(got_page, 4096, PROT_READ | PROT_WRITE);
    memset(vmt_page, 0, 4096);
    memset(got_page, 0, 4096);
    vmt_page[11] = (void *)stock_size;
    vmt_page[12] = (void *)stock_at;
    got_page[5] = (void *)stock_set;
    got_page[9] = (void *)stock_commit;
    got_page[3] = (void *)box_class;
    mprotect(vmt_page, 4096, PROT_READ);
    mprotect(got_page, 4096, PROT_READ);
    ds.vmt = vmt_page;
    memset(tiles, 0, sizeof tiles);
    for (int i = 0; i < MAX_TILES; i++) {
        int type = 0x17;
        wr(tiles[i], 32, stock_value);
        wr(tiles[i], 128, "stock");
        wr(tiles[i], 136, "stock-id");
        memcpy(tiles[i] + 144, &type, 4);
    }
    n_tiles = ntiles;
    ncopies = nstrings = str_fails = obj_fails = box_fails = panics = 0;
    memset(uav_ds, 0, sizeof uav_ds);
    stock_set_calls = dismissed_posts = 0;
    stock_set_index = -99;
    post_obj = post_fn = post_sender = NULL;
    syms = (ew_syms_t){
        .ds_vmt = vmt_page, .set_slot = &got_page[5],
        .size = stock_size, .at = stock_at, .set = stock_set,
        .dismiss = (void *)stock_dismiss, .value_class = value_class,
        .new_str = fake_new_str, .share_str = fake_share,
        .new_obj = fake_new_obj, .copy_tile = fake_copy, .post = fake_post,
        .commit_slot = &got_page[9], .commit = (void *)stock_commit,
        .box_slot = &got_page[3], .box_class = box_class,
    };
    wrap_calls = 0;
    wrap_skip = -1;
    test_reset();
}

/* What the dynamic linker leaves when another mod wraps all three. */
static void wrapped(void)
{
    mprotect(vmt_page, 4096, PROT_READ | PROT_WRITE);
    mprotect(got_page, 4096, PROT_READ | PROT_WRITE);
    vmt_page[11] = (void *)wrap_size;
    vmt_page[12] = (void *)wrap_at;
    got_page[5] = (void *)wrap_set;
    mprotect(vmt_page, 4096, PROT_READ);
    mprotect(got_page, 4096, PROT_READ);
    syms.size = wrap_size; syms.at = wrap_at; syms.set = wrap_set;
}

static int read_only(const void *p)
{
    char line[256], perm[8] = "";
    unsigned long a, b, x = (unsigned long)p;
    FILE *f = fopen("/proc/self/maps", "r");
    while (f && fgets(line, sizeof line, f))
        if (sscanf(line, "%lx-%lx %7s", &a, &b, perm) == 3 && x >= a && x < b) break;
    if (f) fclose(f);
    return !strcmp(perm, "r--p");
}

/* What the stock radio group does: one row per non-NULL tile. */
typedef struct { void *tile; int index; } row_t;
static int build_rows(row_t *rows)
{
    int n = 0;
    for (int i = 0; i < ((int (*)(void *))ds.vmt[11])(&ds); i++) {
        void *t = ((void *(*)(void *, int))ds.vmt[12])(&ds, i);
        if (t) rows[n++] = (row_t){ t, i };
    }
    return n;
}
static void press(const row_t *r)
{
    ((void (*)(void *, int))got_page[5])(uav_ds, r->index);
}
static const char *slurp(const char *dir, const char *name)
{
    static char buf[64];
    char p[256];
    snprintf(p, sizeof p, "%s/%s", dir, name);
    int fd = open(p, O_RDONLY);
    if (fd < 0) return NULL;
    long n = read(fd, buf, sizeof buf - 1);
    close(fd);
    buf[n > 0 ? n : 0] = 0;
    return buf;
}

int main(void)
{
    row_t rows[16];
    int n;
    char dir[] = "/tmp/tg_analog_XXXXXX", cmd[128];
    vmt_page = mmap(NULL, 4096, PROT_READ, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    got_page = mmap(NULL, 4096, PROT_READ, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (!mkdtemp(dir) || vmt_page == MAP_FAILED || got_page == MAP_FAILED) return 2;
    snprintf(g_dir, sizeof g_dir, "%s", dir);

    /* ---- build gate: exact incremental, nothing else ---- */
    CHECK(build_ok("ro.product.name=e3t_zv902\n"
                   "ro.build.version.incremental=" TG_STOCK_MENU_BUILD "\nx=y\n"),
          "the build of the contract is supported");
    CHECK(build_ok("ro.build.version.incremental=" TG_STOCK_MENU_BUILD),
          "last line without a newline matches");
    const int g3 = !strcmp(TG_STOCK_MENU_BUILD, "38460");
    CHECK(g3 || !strcmp(TG_STOCK_MENU_BUILD, "29024"), "a build this was written for");
    CHECK(build_ok("ro.build.version.incremental=38460\n") == g3, "the Goggles 3's 01.00.1600 only there");
    CHECK(build_ok("ro.build.version.incremental=29024\n") == !g3, "01.00.0900 only on the Goggles N3");
    CHECK(!build_ok("ro.build.version.incremental=" TG_STOCK_MENU_BUILD "1\n"),
          "a longer build number does not match by prefix");
    CHECK(!build_ok("x.ro.build.version.incremental=" TG_STOCK_MENU_BUILD "\n"),
          "the key must start its line");
    CHECK(!build_ok(""), "no build.prop, no go");

    /* ---- the list gets one native row, last ---- */
    fake_reset(2);
    CHECK(install(&syms) == 1, "hooks install on the expected layout");
    CHECK(read_only(vmt_page) && read_only(got_page),
          "patched pages are read-only again");
    n = build_rows(rows);
    CHECK(n == 3, "two aircraft plus ANALOG");
    CHECK(rows[0].tile == tiles[0] && rows[1].tile == tiles[1],
          "stock tiles are passed through untouched");
    CHECK(n == 3 && !strcmp(rd(rows[2].tile, 128), "ANALOG"), "row is titled ANALOG");
    CHECK(n == 3 && !strcmp(rd(rows[2].tile, 136), "ANALOG"),
          "row has its own accessibility id");
    CHECK(shared == 1, "title is shared before it is stored in an object");
    CHECK(n == 3 && rd(rows[2].tile, 32) == blank_value,
          "row does not show another aircraft's picture");
    CHECK(!strcmp(rd(tiles[0], 128), "stock") && rd(tiles[0], 32) == stock_value,
          "the tile used as template is not modified");
    n = build_rows(rows);
    CHECK(n == 3 && nstrings == 2,
          "a rebuilt list has one ANALOG row with a fresh string (EW GC)");

    /* ---- pressing ANALOG: files + dismiss, never the stock handler ---- */
    press(&rows[2]);
    CHECK(stock_set_calls == 0, "ANALOG never reaches the stock aircraft setter");
    const char *c = slurp(dir, "menu.cmd");
    CHECK(c && !strcmp(c, "analog\n"), "ANALOG writes analog to menu.cmd");
    CHECK(slurp(dir, "analog-enter") != NULL, "ANALOG marks the switch intent");
    CHECK(dismissed_posts == 1 && post_obj == uav_ds && post_fn == (void *)stock_dismiss,
          "the stock menus are closed through a posted signal");

    /* a flag left over from a dead backend must look fresh again */
    char enter[256];
    snprintf(enter, sizeof enter, "%s/analog-enter", dir);
    struct timespec old[2] = { { 1000, 0 }, { 1000, 0 } };
    utimensat(AT_FDCWD, enter, old, 0);
    press(&rows[2]);
    struct stat st;
    CHECK(stat(enter, &st) == 0 && st.st_mtime > 1000,
          "an old analog-enter gets a new mtime (consumer ignores stale ones)");

    /* ---- not while an O4 aircraft flies ---- */
    char menu[256];
    snprintf(menu, sizeof menu, "%s/menu.cmd", dir);
    unlink(enter); unlink(menu); dismissed_posts = 0; flies = 1;
    press(&rows[2]);
    CHECK(refusals == 1 && dismissed_posts == 1 && access(enter, F_OK) != 0 && access(menu, F_OK) != 0,
          "an armed aircraft: nothing is asked for, the reason is shown, the menus close");
    flies = 0;

    /* ---- pressing an aircraft is stock behaviour ---- */
    dismissed_posts = 0;
    press(&rows[1]);
    CHECK(stock_set_calls == 1 && stock_set_index == 1 && dismissed_posts == 0,
          "an aircraft press goes to the stock setter with its own index");
    CHECK(slurp(dir, "analog-leave") != NULL,
          "an aircraft press also marks the radio to go digital");

    /* ---- from analog back to the aircraft the UI still has ---- */
    char leave[256];
    snprintf(leave, sizeof leave, "%s/analog-leave", dir);
    CHECK(told_row == 2, "the list knows which row to show as selected");
    analog_on = 1; *(int32_t *)(uav_ds + 0x230) = 1;
    unlink(leave); stock_set_calls = dismissed_posts = 0;
    press(&rows[1]);
    CHECK(stock_set_calls == 0 && dismissed_posts == 1 && slurp(dir, "analog-leave") != NULL,
          "the current aircraft: no switch to do, the radio goes digital and the menus close");
    unlink(leave); dismissed_posts = 0; post_fn = NULL;
    press(&rows[0]);
    CHECK(stock_set_calls == 0 && dismissed_posts == 0 && slurp(dir, "analog-leave") == NULL,
          "another aircraft: no stock question, and analog stays until the commit runs");
    CHECK(post_fn == (void *)stock_commit && post_obj == uav_ds && post_sender == box &&
          *(int32_t *)(box + 0xe38) == 1 && *(int32_t *)(uav_ds + 0x234) == 0,
          "another aircraft: the commit the dialog's Switch posts, for that aircraft");

    post_fn = NULL; *(uav_ds + 0x271) = 1;
    press(&rows[0]);
    CHECK(stock_set_calls == 1 && stock_set_index == 0 && post_fn == NULL,
          "a switch the stock setter makes without asking stays stock");
    *(uav_ds + 0x271) = 0; stock_set_calls = 0; box_fails = 1;
    press(&rows[0]);
    CHECK(stock_set_calls == 1 && post_fn == NULL, "no box: the stock question");
    box_fails = 0;
    analog_on = 0;

    stock_set_calls = 0; post_fn = NULL;
    press(&rows[0]);
    CHECK(stock_set_calls == 1 && post_fn == NULL,
          "between aircraft without analog: the stock question");

    /* the aircraft list grows while the old rows are still on screen */
    n_tiles = 3;
    stock_set_calls = 0;
    press(&rows[2]);
    CHECK(stock_set_calls == 0, "the ANALOG row on screen stays ANALOG");
    n = build_rows(rows);
    press(&rows[2]);
    CHECK(n == 4 && stock_set_calls == 1 && stock_set_index == 2,
          "after the rebuild that index belongs to the new aircraft");

    /* ---- edges ---- */
    fake_reset(MAX_TILES);
    install(&syms);
    CHECK(build_rows(rows) == MAX_TILES + 1 && panics == 0,
          "a full stock table does not index past its end");

    fake_reset(0);
    install(&syms);
    CHECK(build_rows(rows) == 0, "an empty stock list stays empty");

    fake_reset(2);
    install(&syms);
    build_rows(rows);
    str_fails = 1;
    CHECK(build_rows(rows) == 2, "no string -> no row");
    rows[2].index = 2;
    press(&rows[2]);
    CHECK(stock_set_calls == 1, "without a row no index is treated as ANALOG");
    str_fails = 0; obj_fails = 1;
    CHECK(build_rows(rows) == 2, "no picture object -> no row");

    fake_reset(2);
    install(&syms);
    tiles[0][144] = 0x16;
    n = build_rows(rows);
    CHECK(n == 3 && !strcmp(rd(rows[2].tile, 128), "ANALOG"),
          "a tile of another type is not the template, the next one is");
    tiles[1][144] = 0x16;
    CHECK(build_rows(rows) == 2, "no tile of the expected type -> no row");

    /* the command cannot be written: keep the menu, do not pretend */
    fake_reset(2);
    install(&syms);
    build_rows(rows);
    snprintf(g_dir, sizeof g_dir, "/nonexistent-analog");
    press(&rows[2]);
    CHECK(dismissed_posts == 0 && stock_set_calls == 0,
          "menu stays open when the command cannot be written");
    snprintf(g_dir, sizeof g_dir, "%s", dir);

    /* ---- an unexpected commit layout keeps the question ---- */
    void *commit_checks[][2] = { { &got_page[8], box_class }, { &got_page[9], value_class } };
    for (int i = 0; i < 2; i++) {
        fake_reset(2);
        syms.commit_slot = commit_checks[i][0];
        syms.box_class = commit_checks[i][1];
        CHECK(install(&syms) == 1, "the row installs without the commit");
        build_rows(rows);
        analog_on = 1; *(int32_t *)(uav_ds + 0x230) = 1;
        press(&rows[0]);
        CHECK(stock_set_calls == 1 && post_fn == NULL,
              "unexpected commit slot or box class: the stock question");
        analog_on = 0;
    }
    fake_reset(2); syms.commit = NULL;
    install(&syms); build_rows(rows);
    analog_on = 1; *(int32_t *)(uav_ds + 0x230) = 1;
    press(&rows[0]);
    CHECK(stock_set_calls == 1 && post_fn == NULL, "no commit symbol: the stock question");
    analog_on = 0;

    /* ---- another mod wraps the list: the hooks chain through it ---- */
    fake_reset(3);
    wrapped();
    wrap_skip = 0;
    CHECK(install(&syms) == 1, "slots holding another mod's wrappers install");
    n = build_rows(rows);
    CHECK(n == 3 && rows[0].tile == tiles[1] && rows[0].index == 1 &&
          rows[1].tile == tiles[2] && rows[1].index == 2,
          "rows the mod below leaves out stay out, the rest keep their table index");
    CHECK(n == 3 && rows[2].index == 3 && !strcmp(rd(rows[2].tile, 128), "ANALOG"),
          "row 0 left out: ANALOG is built from row 1 and keeps index 3");
    CHECK(told_row == 3, "the selected ANALOG row is told by table index");
    CHECK(wrap_calls > 0, "Size and At go through the wrappers");
    wrap_calls = 0;
    press(&rows[0]);
    CHECK(wrap_calls == 1 && stock_set_calls == 1 && stock_set_index == 1,
          "an aircraft press goes through the wrapped setter with its table index");
    wrap_calls = stock_set_calls = 0;
    press(&rows[2]);
    CHECK(wrap_calls == 0 && stock_set_calls == 0 && slurp(dir, "menu.cmd"),
          "ANALOG never reaches the wrapped setter");
    unlink(menu);
    wrap_skip = 99;
    CHECK(build_rows(rows) == 0, "every row left out: no template, no ANALOG row");

    /* ---- a layout that differs is left alone, completely ---- */
#define UNTOUCHED (vmt_page[11] == (void *)stock_size && \
                   vmt_page[12] == (void *)stock_at && got_page[5] == (void *)stock_set)
    fake_reset(2); syms.size = (void *)stock_at;
    CHECK(!install(&syms) && UNTOUCHED, "Size not in its slot -> nothing patched");
    fake_reset(2); syms.at = (void *)stock_size;
    CHECK(!install(&syms) && UNTOUCHED, "At not in its slot -> nothing patched");
    fake_reset(2); syms.set_slot = &got_page[6];
    CHECK(!install(&syms) && UNTOUCHED, "setter not in its GOT slot -> nothing patched");
    fake_reset(2); syms.copy_tile = NULL;
    CHECK(!install(&syms) && UNTOUCHED, "missing symbol -> nothing patched");

    snprintf(cmd, sizeof cmd, "rm -rf %s", dir);
    if (system(cmd) != 0) fails++;
    if (fails) { printf("%d FAILURE(S)\n", fails); return 1; }
    printf("aircraft_switch_test: OK (gate + row + press + refusal + switch)\n");
    return 0;
}
