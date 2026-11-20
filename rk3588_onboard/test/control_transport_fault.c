#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <poll.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* Exercise the production serial loop with a deterministic short write or
 * zero-byte attempt and a poll event on the following iteration. */
static int disconnect_fd = -1;
static int triggered;

ssize_t write(int fd, const void *buffer, size_t length) {
    ssize_t (*real_write)(int, const void *, size_t) = dlsym(RTLD_NEXT, "write");
    const unsigned char *frame = buffer;
    const char *mode = getenv("ONBOARD_TEST_FAULT");
    if (triggered || !mode || length < 12 || frame[0] != 0xfd || !isatty(fd))
        return real_write(fd, buffer, length);
    if ((!strcmp(mode, "link_error") && frame[7] == 0) ||
        (!strcmp(mode, "first_error") && frame[7] == 84)) {
        triggered = 1;
        errno = EIO;
        return -1;
    }
    if (frame[7] != 84)
        return real_write(fd, buffer, length);

    triggered = 1;
    if (!strcmp(mode, "before_write")) {
        disconnect_fd = fd;
        errno = EAGAIN;
        return -1;
    }
    ssize_t written = real_write(fd, buffer, 5);
    if (!strcmp(mode, "shutdown"))
        raise(SIGTERM);
    else
        disconnect_fd = fd;
    return written;
}

int poll(struct pollfd *fds, nfds_t count, int timeout) {
    int (*real_poll)(struct pollfd *, nfds_t, int) = dlsym(RTLD_NEXT, "poll");
    if (count && disconnect_fd >= 0 && fds[0].fd == disconnect_fd) {
        fds[0].revents = POLLERR | POLLHUP;
        disconnect_fd = -1;
        return 1;
    }
    return real_poll(fds, count, timeout);
}
