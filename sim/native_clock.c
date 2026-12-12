/* Host timing adapter for the existing native_sim executables.
 * No firmware code, control state, sensor data or ELF file is changed.
 * The runner grants simulation time over an inherited socket. At the next
 * native timer sleep, each board acknowledges that its granted work is done.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <stdint.h>
#include <stdlib.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

static int clock_fd = -1;
static uint64_t virtual_ns = 1000000000ULL;

__attribute__((constructor)) static void init_clock(void) {
    const char *value = getenv("SENTRY_SIM_CLOCK_FD");
    if (value)
        clock_fd = atoi(value);
}

int clock_gettime(clockid_t id, struct timespec *value) {
    if (clock_fd >= 0 && (id == CLOCK_MONOTONIC || id == CLOCK_MONOTONIC_RAW)) {
        const uint64_t now = __atomic_load_n(&virtual_ns, __ATOMIC_ACQUIRE);
        value->tv_sec = now / 1000000000ULL;
        value->tv_nsec = now % 1000000000ULL;
        return 0;
    }
    return syscall(SYS_clock_gettime, id, value);
}

int nanosleep(const struct timespec *request, struct timespec *remaining) {
    if (clock_fd < 0)
        return syscall(SYS_nanosleep, request, remaining);
    const uint64_t deadline = __atomic_load_n(&virtual_ns, __ATOMIC_ACQUIRE) +
                             request->tv_sec * 1000000000ULL + request->tv_nsec;
    while (__atomic_load_n(&virtual_ns, __ATOMIC_ACQUIRE) < deadline) {
        uint64_t next;
        if (send(clock_fd, &deadline, sizeof(deadline), MSG_NOSIGNAL) != sizeof(deadline))
            _exit(0);
        ssize_t n;
        do {
            n = recv(clock_fd, &next, sizeof(next), MSG_WAITALL);
        } while (n < 0 && errno == EINTR);
        if (n != sizeof(next))
            _exit(0);
        __atomic_store_n(&virtual_ns, next, __ATOMIC_RELEASE);
    }
    if (remaining)
        *remaining = (struct timespec){0};
    return 0;
}
