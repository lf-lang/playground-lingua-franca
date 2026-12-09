#ifndef SHIP_SUPPORT_H
#define SHIP_SUPPORT_H
#include <arpa/inet.h>
#include <errno.h>
#include <inttypes.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

/* Each executable handles one job. The front end validates all numeric options. */
static inline int ship_int(const char *name, int fallback) {
    const char *s = getenv(name);
    return s ? atoi(s) : fallback;
}
static inline bool live_auth(void) { return ship_int("SHIP_PORT", 0) != 0; }
static inline bool policy_is(const char *value, const char *fallback) {
    const char *mode = getenv("SHIP_POLICY");
    return strcmp(mode ? mode : fallback, value) == 0;
}
static inline int64_t ship_ms(int number) {
    return (int64_t)number * ship_int("SHIP_SCALE", 1) * 1000000;
}
static inline int64_t mono_ns(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000000000 + t.tv_nsec;
}
/* Model rows use LF logical time. Live rows all use this host's monotonic clock. */
#define ship_now() (live_auth() ? mono_ns() : lf_time_logical())
static inline void ship_event(int64_t origin, int64_t at, const char *actor,
                             const char *event, int64_t value) {
    printf("SHIP\t%" PRId64 "\t%s\t%s\t%" PRId64 "\n", at-origin, actor, event, value);
    fflush(stdout);
}

/* Fixed, trusted local test adapter. Only a verdict crosses this socket. */
static inline int ship_exchange(const char *op, int ordinal) {
    int job = ship_int("SHIP_JOB", 1), port = ship_int("SHIP_PORT", 0);
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    struct sockaddr_in addr = {0};
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    struct timeval wait = {.tv_sec = 3, .tv_usec = 0};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &wait, sizeof(wait));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &wait, sizeof(wait));
    int result = -1;
    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) == 0) {
        char line[96];
        int size = snprintf(line, sizeof(line), "%d %d %s\n", job, ordinal, op);
        int sent = 0;
        while (sent < size) {
            ssize_t n = send(fd, line+sent, (size_t)(size-sent), 0);
            if (n < 0 && errno == EINTR) continue;
            if (n <= 0) break;
            sent += (int)n;
        }
        size_t used = 0;
        while (sent == size && used < sizeof(line)-1) {
            ssize_t n = recv(fd, line+used, 1, 0);
            if (n < 0 && errno == EINTR) continue;
            if (n != 1) break;
            if (line[used++] == '\n') {
                line[used] = 0;
                int id, index, decision;
                char extra;
                if (sscanf(line, "%d %d %d %c", &id, &index, &decision, &extra) == 3 &&
                    id == job && index == ordinal && (decision == 0 || decision == 1))
                    result = decision;
                break;
            }
        }
    }
    close(fd);
    return result;
}

typedef struct {
    void *action;
    pthread_t thread;
    int64_t origin, sent;
    int verdict;
} ship_worker_t;
static inline void *ship_check_worker(void *arg) {
    ship_worker_t *w = (ship_worker_t *)arg;
    w->sent = mono_ns();
    ship_event(w->origin, w->sent, "Auth", "request", 1);
    w->verdict = ship_exchange("CHECK", 1);
    ship_event(w->origin, mono_ns(), "Auth", "received", w->verdict);
    lf_schedule(w->action, 0);
    return NULL;
}
#endif
