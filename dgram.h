// SPDX-License-Identifier: AGPL-3.0-or-later
/* dgram — one-way messages between the analog programs: datagram sockets in the run directory. */
#ifndef ANALOG_DGRAM_H
#define ANALOG_DGRAM_H

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>
#include "tg_contract.h"

static inline int dgram_name(struct sockaddr_un *a, const char *name)
{
    const char *root = getenv("TG_RUN_ROOT");
    *a = (struct sockaddr_un){ .sun_family = AF_UNIX };
    const int n = snprintf(a->sun_path, sizeof a->sun_path, "%s/%s", root && *root ? root : TG_PATH_RUN, name);
    return n > 0 && (size_t)n < sizeof a->sun_path ? 0 : -1;
}

/* A socket to send with; it never waits */
static inline int dgram_open(void) { return socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0); }

/* 1: it reached a program that listens. By name each time: the UI may have been started again since */
static inline int dgram_send(int fd, const char *name, const void *p, size_t len)
{
    struct sockaddr_un a;
    if (fd < 0 || dgram_name(&a, name) < 0) return 0;
    return sendto(fd, p, len, MSG_DONTWAIT | MSG_NOSIGNAL, (struct sockaddr *)&a, sizeof a) == (ssize_t)len;
}

/* The listening end, in place of one that a program left behind. -1 and errno */
static inline int dgram_listen(const char *name)
{
    struct sockaddr_un a;
    struct stat st;
    if (dgram_name(&a, name) < 0) { errno = ENAMETOOLONG; return -1; }
    if (lstat(a.sun_path, &st) == 0) {
        if (!S_ISSOCK(st.st_mode)) { errno = EEXIST; return -1; }
        if (unlink(a.sun_path) < 0) return -1;
    } else if (errno != ENOENT) return -1;
    const int fd = dgram_open();
    if (fd < 0) return -1;
    if (bind(fd, (struct sockaddr *)&a, sizeof a) < 0) {
        const int e = errno;
        close(fd);
        errno = e;
        return -1;
    }
    return fd;
}

static inline void dgram_unlink(const char *name)
{
    struct sockaddr_un a;
    if (dgram_name(&a, name) == 0) unlink(a.sun_path);
}

/* The newest datagram of `len` bytes that waits, into p; what is older or of another size is dropped. 1: there was one */
static inline int dgram_newest(int fd, void *p, size_t len)
{
    int got = 0;
    char b[256];
    if (len >= sizeof b) return 0;
    for (int i = 0; i < 64; i++) {
        const ssize_t n = recv(fd, b, sizeof b, MSG_DONTWAIT);
        if (n < 0) { if (errno == EINTR) continue; break; }
        if ((size_t)n == len) { memcpy(p, b, len); got = 1; }
    }
    return got;
}
#endif
