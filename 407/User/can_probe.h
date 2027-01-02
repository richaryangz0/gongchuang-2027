#ifndef GC_CAN_PROBE_H
#define GC_CAN_PROBE_H
#include "pd42.h"

/* CDC 每条 R E 01 或 R S 01 只查询一个节点。收到命令前 CAN 不发送。 */
typedef struct {
    uint32_t started;
    uint32_t last_finished;
    int mailbox;
    uint8_t address;
    char format;
    int active;
    PD42Request request;
    uint32_t reply_id;
    uint8_t reply[PDXX_DRIVE_REPLY], reply_length;
    int reply_extended;
    int quiet, strict;
    int32_t value;
    const char *status;
} CanProbe;

/* 每次只允许一笔在途。上层负责互斥和两次请求之间的 2 ms 间隔。 */
void can_start_probe(CanProbe *probe, char format, uint8_t address, uint8_t function,
                     int can_ready, uint32_t now);
void can_poll_probe(CanProbe *probe, PD42Bus *bus, uint32_t now);
#endif
