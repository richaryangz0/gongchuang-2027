#ifndef GC_UART_LOG_H
#define GC_UART_LOG_H
#include "wire.h"
#include <stdio.h>

/* 仅主循环操作。DMA 借用队首原地发送，完成或中止并确认 EN=0 后才能释放。 */
#define UART_LOG_SLOTS 6u
#define UART_LOG_BYTES 384u
#define UART_LOG_TIMEOUT_US 20000u
typedef struct {
    char data[UART_LOG_BYTES];
    uint16_t len;
} UartLogLine;
typedef struct {
    UartLogLine lines[UART_LOG_SLOTS];
    unsigned head, count;
    uint32_t seq, dropped, dma_errors;
    uint32_t start_us;
    int active, aborting;
} UartLog;

static inline int uart_log_push(UartLog *q, uint32_t boot, uint32_t us, const char *text) {
    UartLogLine *line;
    int n;
    unsigned i = 0;
    uint16_t crc;
    uint32_t seq = q->seq++;
    if (q->count == UART_LOG_SLOTS)
        goto drop;
    line = &q->lines[(q->head + q->count) % UART_LOG_SLOTS];
    n = snprintf(line->data, sizeof(line->data), "L1 %lu %lu %lu ",
                 (unsigned long)boot, (unsigned long)us, (unsigned long)seq);
    if (n <= 0 || (unsigned)n >= UART_LOG_BYTES)
        goto drop;
    while (text[i] >= ' ' && text[i] <= '~') {
        if ((unsigned)n + 9u >= UART_LOG_BYTES)
            goto drop;
        line->data[n++] = text[i++];
    }
    if (!i || (text[i] && !(text[i] == '\r' && text[i+1] == '\n' && !text[i+2])))
        goto drop; /* 禁止内嵌换行，溢出时整行放弃。 */
    crc = wire_crc((const uint8_t *)line->data, (size_t)n);
    if (snprintf(line->data + n, UART_LOG_BYTES - (unsigned)n, " *%04X\r\n", (unsigned)crc) != 8)
        goto drop;
    line->len = (uint16_t)(n + 8);
    ++q->count;
    return 1;
drop:
    ++q->dropped;
    return 0;
}

static inline void uart_log_release(UartLog *q, int failed) {
    if (failed) {
        ++q->dma_errors;
        ++q->dropped;
    }
    q->head = (q->head + 1u) % UART_LOG_SLOTS;
    --q->count;
}

typedef enum { LOG_IDLE, LOG_START, LOG_ABORT } UartLogAction;

/* 单次读取硬件状态，只发起一次操作。中止后即使 TC 置位也按失败结算。 */
static inline UartLogAction uart_log_step(UartLog *q, uint32_t now, int enabled,
                                         int complete, int error) {
    if (enabled) {
        if (q->active && !q->aborting &&
            (error || (uint32_t)(now - q->start_us) >= UART_LOG_TIMEOUT_US)) {
            q->aborting = 1;
            return LOG_ABORT;
        }
        return LOG_IDLE;
    }
    if (q->active) {
        uart_log_release(q, q->aborting || error || !complete);
        q->active = q->aborting = 0;
    }
    if (!q->count)
        return LOG_IDLE;
    q->active = 1;
    q->start_us = now;
    return LOG_START;
}
#endif
