// SPDX-License-Identifier: AGPL-3.0-or-later
/* view/cast.c on the host: the ring handed over a Unix socket, a field published into it as NV12 at
 * its own height (bob), every second field at 30 fps and every field once a viewer asks for 60, a
 * viewer that leaves, the socket name restored when removed, and no descriptor left behind. */
#define _GNU_SOURCE
#include <assert.h>
#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>
#include "cast.h"
#include "../gen/tg_analog_contract.h"

static field_t g_f;

static int fds_open(void) {
    int n = 0;
    DIR *d = opendir("/proc/self/fd");
    for (struct dirent *e; (e = readdir(d));) n += e->d_name[0] != '.';
    closedir(d);
    return n - 1;
}

static void wait_for(int (*ok)(void), int want) {
    for (int i = 0; i < 300 && ok() != want; i++) usleep(10000);
    assert(ok() == want);
}

/* connects and takes the ring's descriptor */
static int viewer(const char *path, int *ring) {
    int s = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    struct sockaddr_un a = { .sun_family = AF_UNIX };
    snprintf(a.sun_path, sizeof a.sun_path, "%s", path);
    assert(connect(s, (struct sockaddr *)&a, sizeof a) == 0);
    char one;
    struct iovec iov = { &one, 1 };
    union { char b[CMSG_SPACE(sizeof(int))]; struct cmsghdr align; } cb;
    struct msghdr m = { .msg_iov = &iov, .msg_iovlen = 1, .msg_control = cb.b, .msg_controllen = sizeof cb.b };
    assert(recvmsg(s, &m, 0) == 1);
    memcpy(ring, CMSG_DATA(CMSG_FIRSTHDR(&m)), sizeof(int));
    return s;
}

int main(void) {
    char dir[] = "/tmp/tg-cast-XXXXXX", path[200];
    assert(mkdtemp(dir));
    snprintf(path, sizeof path, "%s/cast.sock", dir);
    const int before = fds_open();
    assert(cast_open(path, 0) == 0);
    assert(!cast_wanted());

    /* a field: luma = line, Cb = 100, Cr = 200 */
    g_f.h = 240;
    for (int l = 0; l < 240; l++) {
        memset(g_f.y[l], l, FIELD_W);
        memset(g_f.c[0][l], 100, FIELD_W / 2);
        memset(g_f.c[1][l], 200, FIELD_W / 2);
    }
    cast_publish(&g_f, 1, 1);                       /* nobody watches: nothing written */

    int ring;
    int s = viewer(path, &ring);
    wait_for(cast_wanted, 1);
    struct stat st;
    assert(fstat(ring, &st) == 0);
    uint8_t *map = mmap(NULL, (size_t)st.st_size, PROT_READ, MAP_SHARED, ring, 0);
    assert(map != MAP_FAILED);
    const uint32_t *h = (const uint32_t *)map;
    assert(h[0] == TG_CAST_MAGIC && h[1] == TG_CAST_VERSION && h[2] == TG_CAST_SLOTS);
    assert(h[3] == TG_CAST_WIDTH && h[4] == TG_CAST_HEIGHT_43 && h[5] == TG_CAST_WIDTH);
    assert(h[7] == TG_CAST_FPS_HIGH);               /* the most this Analog publishes */
    assert(h[8] == 0);                              /* latest_seq: nothing yet */

    cast_publish(&g_f, 12345, 1);
    assert(h[8] == 1);
    const uint8_t *slot = map + 64;
    assert(*(const uint32_t *)slot == 1 && *(const uint64_t *)(slot + 8) == 12345);
    const uint8_t *y = slot + 64, *uv = y + TG_CAST_WIDTH * TG_CAST_HEIGHT_43;
    /* the upper field: row 2r of 480 sits on its line r exactly, row 2r+1 between r and r+1 */
    assert(y[0] == 0 && y[TG_CAST_WIDTH * 2] == 1 && y[TG_CAST_WIDTH * 4] == 2 && y[TG_CAST_WIDTH * 479] == 239);
    assert(y[TG_CAST_WIDTH * 3] == 1 || y[TG_CAST_WIDTH * 3] == 2);
    assert(uv[0] == 100 && uv[1] == 200 && uv[TG_CAST_WIDTH * 239 + 1] == 200);

    /* the next field comes within the 30 fps period: skipped */
    cast_publish(&g_f, 12346, 1);
    assert(h[8] == 1);

    /* fields 17 ms apart (59.94 a second): every second one at 30 fps... */
    usleep(40000);
    unsigned seq = h[8];
    for (int i = 0; i < 8; i++) {
        cast_publish(&g_f, 20000 + i, 1);
        usleep(16683);
    }
    const unsigned at30 = h[8] - seq;
    /* ...every one once the viewer asks for 60 (a byte 60); and the lower field one frame line down */
    const char sixty = TG_CAST_FPS_HIGH;
    assert(send(s, &sixty, 1, 0) == 1);
    usleep(300000);
    g_f.lower = 1;
    seq = h[8];
    for (int i = 0; i < 8; i++) {
        cast_publish(&g_f, 30000 + i, 1);
        usleep(16683);
    }
    const unsigned at60 = h[8] - seq;
    printf("8 fields: %u published at 30 fps, %u at 60\n", at30, at60);
    assert(at30 >= 3 && at30 <= 5 && at60 >= 7);
    const uint8_t *last = map + 64 + (size_t)((h[8] - 1) % TG_CAST_SLOTS) * (size_t)h[6] + 64;
    assert(last[TG_CAST_WIDTH * 1] == 0 && last[TG_CAST_WIDTH * 3] == 1 && last[TG_CAST_WIDTH * 5] == 2);
    /* asking for 30 again: every second field */
    const char thirty = TG_CAST_FPS;
    assert(send(s, &thirty, 1, 0) == 1);
    usleep(300000);
    seq = h[8];
    for (int i = 0; i < 8; i++) {
        cast_publish(&g_f, 40000 + i, 1);
        usleep(16683);
    }
    assert(h[8] - seq <= 5);
    g_f.lower = 0;

    /* its name removed under it: bound again within a second, the viewer keeps its ring */
    unlink(path);
    for (int i = 0; i < 200 && access(path, F_OK) != 0; i++) usleep(10000);
    assert(access(path, F_OK) == 0);
    int ring2;
    int s2 = viewer(path, &ring2);
    close(ring2);
    close(s2);

    /* the viewer leaves: nothing is published any more */
    munmap(map, (size_t)st.st_size);
    close(ring);
    close(s);
    wait_for(cast_wanted, 0);
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    cast_close();
    clock_gettime(CLOCK_MONOTONIC, &t1);
    const double close_ms = (double)(t1.tv_sec - t0.tv_sec) * 1000.0 + (double)(t1.tv_nsec - t0.tv_nsec) / 1e6;
    printf("cast_close: %.1f ms\n", close_ms);
    assert(close_ms < 10.0);                    /* it wakes the thread instead of waiting out its 200 ms poll */
    assert(access(path, F_OK) != 0);
    assert(fds_open() == before);
    rmdir(dir);
    puts("ok");
    return 0;
}
