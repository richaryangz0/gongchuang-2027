#include "uart_log.h"
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%d: %s\n", __LINE__, #x); exit(1); } } while (0)

int main(int argc, char **argv) {
    UartLog q = {0};
    char full[UART_LOG_BYTES + 1u];
    unsigned i;
    const char *msg = "uart role=bench usb=0 state=1 isr=0 sysclk=168000000 drop=0 dmaerr=0";
    if (argc == 2 && !strcmp(argv[1], "--sample")) {
        /* 输出固件实际字节给 Python 端验证，板载 us 和序号均跨过 uint32 回绕。 */
        q.seq = UINT32_MAX;
        for (i = 0; i < 3; ++i) {
            const UartLogLine *line = &q.lines[q.head];
            CHECK(uart_log_push(&q, 123, UINT32_MAX - 499999u + i * 1000000u, msg));
            CHECK(fwrite(line->data, 1, line->len, stdout) == line->len);
            uart_log_release(&q, 0);
        }
        return 0;
    }
    CHECK(!uart_log_push(&q, 1, 1, ""));
    CHECK(!uart_log_push(&q, 1, 2, "a\r\nb"));
    CHECK(!uart_log_push(&q, 1, 3, "bad\n"));
    memset(full, 'a', sizeof(full)-1);
    full[sizeof(full)-1] = 0;
    CHECK(!uart_log_push(&q, 1, 4, full));
    CHECK(!q.count && q.dropped == 4 && q.seq == 4);
    CHECK(uart_log_push(&q, 1, 5, "OK\r\n"));
    CHECK(strstr(q.lines[0].data, "L1 1 5 4 OK *") == q.lines[0].data);
    CHECK(q.lines[0].len == strlen(q.lines[0].data));
    for (i = 1; i < UART_LOG_SLOTS; ++i)
        CHECK(uart_log_push(&q, 1, i, msg));
    CHECK(!uart_log_push(&q, 1, 7, "too many"));
    CHECK(strstr(q.lines[0].data, "OK *") && q.dropped == 5 && q.count == UART_LOG_SLOTS);
    uart_log_release(&q, 1);
    CHECK(q.dma_errors == 1 && q.dropped == 6);
    CHECK(uart_log_push(&q, 1, 42, "after wrap"));
    for (i = 1; i < UART_LOG_SLOTS; ++i) {
        CHECK(strstr(q.lines[q.head].data, msg));
        uart_log_release(&q, 0);
    }
    CHECK(q.count == 1 && strstr(q.lines[q.head].data, "after wrap"));
    uart_log_release(&q, 0);
    CHECK(q.count == 0 && q.head == 1);
    CHECK(uart_log_push(&q, 1, 100, "first"));
    CHECK(uart_log_push(&q, 1, 101, "second"));
    CHECK(uart_log_step(&q, UINT32_MAX-9999u, 0, 0, 0) == LOG_START);
    CHECK(uart_log_step(&q, 9999, 1, 0, 0) == LOG_IDLE);
    CHECK(uart_log_step(&q, 10000, 1, 0, 0) == LOG_ABORT);
    for (i = 0; i < 50000u; ++i)
        CHECK(uart_log_step(&q, 10001u+i, 1, 0, 0) == LOG_IDLE);
    CHECK(q.count == 2 && strstr(q.lines[q.head].data, "first"));
    CHECK(uart_log_step(&q, 61000, 0, 1, 0) == LOG_START);
    CHECK(q.dma_errors == 2 && q.dropped == 7 && strstr(q.lines[q.head].data, "second"));
    CHECK(uart_log_step(&q, 62000, 0, 1, 0) == LOG_IDLE);
    CHECK(!q.count && !q.active && q.dma_errors == 2);
    CHECK(uart_log_push(&q, 1, 103, "error"));
    CHECK(uart_log_step(&q, 63000, 0, 0, 0) == LOG_START);
    CHECK(uart_log_step(&q, 63001, 1, 0, 1) == LOG_ABORT);
    CHECK(uart_log_step(&q, 63002, 0, 0, 0) == LOG_IDLE);
    CHECK(q.dma_errors == 3 && q.dropped == 8 && !q.count);
    return 0;
}
