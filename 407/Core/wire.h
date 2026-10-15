#ifndef GC_WIRE_H
#define GC_WIRE_H
#include <stdint.h>
#include <stddef.h>
#define WIRE_MAX_PAYLOAD 64u
#define WIRE_MAX_FRAME 72u
#define MSG_CMD 0x01u
#define MSG_CONTROL 0x10u
#define MSG_STATUS 0x11u
#define MSG_SESSION_CMD 0x12u
#define MSG_IMU 0x13u
typedef struct {
    uint8_t type, len;
    uint16_t seq;
    uint8_t data[64];
} WireFrame;
typedef struct {
    uint8_t bytes[72];
    uint8_t used;
    uint32_t errors;
} WireParser;
uint16_t wire_crc(const uint8_t *p, size_t n);
uint16_t wire_u16(const uint8_t *p);
uint32_t wire_u32(const uint8_t *p);
void wire_put16(uint8_t *p, uint16_t v);
void wire_put32(uint8_t *p, uint32_t v);
size_t wire_encode(uint8_t *out, const WireFrame *f);
int wire_feed(WireParser *p, uint8_t byte, WireFrame *out);
#endif
