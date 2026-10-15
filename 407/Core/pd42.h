#ifndef GC_PD42_H
#define GC_PD42_H
#include <stdint.h>
#define PD42_MAX_PACKET 18u
enum { PD42_IDLE = 0, PD42_TX = 1, PD42_ACK = 2, PD42_OK = 3, PD42_ERROR = 4 };
typedef struct {
    uint8_t bytes[18], len, reply_len;
} PD42Request;
typedef struct {
    void *ctx;
    int (*send)(void *ctx, uint32_t id, const uint8_t *data, uint8_t n); /* mailbox >=0, -1 busy */
    int (*poll)(void *ctx, int mailbox); /* -1 failed, 0 PENDING, 1 SUCCESS */
    void (*abort)(void *ctx, int mailbox);
} PD42Bus;
typedef struct {
    PD42Bus bus;
    PD42Request request;
    uint32_t tx_id, rx_id, started_us, fragment_us, completed_us;
    uint8_t state, pos, fragment_len, rx_len, reply[18];
    int mailbox;
} PD42Transaction;
int pd42_speed_mode(PD42Request *r, uint8_t address);
int pd42_speed(PD42Request *r, uint8_t address, float signed_rpm, uint8_t acceleration);
int pd42_read_pid(PD42Request *r, uint8_t address);
int pd42_write_pid(PD42Request *r, uint8_t address, uint32_t p, uint32_t i, uint32_t d);
int pd42_read_rpm(PD42Request *r, uint8_t address);
int pd42_enable(PD42Request *r, uint8_t address, int enable);
int pd42_brake(PD42Request *r, uint8_t address);
int pd42_reply_pid(const uint8_t reply[18], uint32_t *p, uint32_t *i, uint32_t *d);
int16_t pd42_reply_rpm(const uint8_t reply[8]);
void pd42_transaction_init(PD42Transaction *t, PD42Bus bus, uint32_t now);
int pd42_begin(PD42Transaction *t, uint32_t tx_id, uint32_t rx_id, const PD42Request *r,
               uint32_t now);
void pd42_tick(PD42Transaction *t, uint32_t now);
void pd42_receive(PD42Transaction *t, uint32_t id, int extended, int remote, const uint8_t *p,
                  uint8_t n, uint32_t now);
void pd42_cancel(PD42Transaction *t, uint32_t now);
#endif
