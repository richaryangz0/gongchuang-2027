/* Linux stream peer, linking EXACT portable firmware core. No motor/IMU model. */
#define _POSIX_C_SOURCE 200809L
#include "safety.h"
#include <unistd.h>
#include <poll.h>
#include <time.h>
#include <string.h>
#include <stdlib.h>
static uint32_t micros(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint32_t)((uint64_t)t.tv_sec * 1000000u + (uint32_t)t.tv_nsec / 1000u);
}
int main(void) {
    Safety s;
    WireParser p = {0};
    WireFrame f;
    uint8_t bytes[256], out[72];
    uint32_t last = 0, now, last_rx = 0;
    uint16_t seq = 0;
    struct pollfd fd = {0, POLLIN, 0};
    ssize_t n, i;
    size_t len;
    safety_init(&s, micros() | 1u);
    for (;;) {
        if (poll(&fd, 1, 1) < 0)
            return 2;
        now = micros();
        safety_tick(&s, now);
        if (p.used && (uint32_t)(now - last_rx) >= 5000u) {
            p.used = 0;
            ++p.errors;
        }
        if (fd.revents & POLLIN) {
            n = read(0, bytes, sizeof(bytes));
            if (n <= 0)
                return 0;
            last_rx = now;
            for (i = 0; i < n; i++)
                if (wire_feed(&p, bytes[i], &f))
                    safety_receive(&s, &f, micros(), 0);
        } else if (fd.revents & (POLLHUP | POLLERR))
            return 0;
        if ((uint32_t)(now - last) >= 10000u) {
            safety_status(&s, &f, now, CAP_BENCH, p.errors);
            f.seq = seq++;
            len = wire_encode(out, &f);
            if (write(1, out, len) != (ssize_t)len)
                return 3;
            last = now;
        }
    }
}
