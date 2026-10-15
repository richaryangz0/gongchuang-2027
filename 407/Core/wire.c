#include "wire.h"
#include <string.h>
uint16_t wire_u16(const uint8_t *p) { return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }
uint32_t wire_u32(const uint8_t *p) {
    return (uint32_t)wire_u16(p) | ((uint32_t)wire_u16(p + 2) << 16);
}
void wire_put16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}
void wire_put32(uint8_t *p, uint32_t v) {
    wire_put16(p, (uint16_t)v);
    wire_put16(p + 2, (uint16_t)(v >> 16));
}
uint16_t wire_crc(const uint8_t *p, size_t n) {
    uint16_t c = 0xffffu;
    size_t i;
    unsigned b;
    for (i = 0; i < n; i++) {
        c ^= (uint16_t)((uint16_t)p[i] << 8);
        for (b = 0; b < 8; b++)
            c = (uint16_t)((c & 0x8000u) ? ((uint32_t)c << 1) ^ 0x1021u : (uint32_t)c << 1);
    }
    return c;
}
size_t wire_encode(uint8_t *out, const WireFrame *f) {
    if (f->len > 64u)
        return 0;
    out[0] = 0xaa;
    out[1] = 0x55;
    out[2] = f->type;
    out[3] = f->len;
    wire_put16(out + 4, f->seq);
    memcpy(out + 6, f->data, f->len);
    wire_put16(out + 6 + f->len, wire_crc(out + 2, (size_t)f->len + 4u));
    return (size_t)f->len + 8u;
}
static void discard(WireParser *p) {
    --p->used;
    memmove(p->bytes, p->bytes + 1, p->used);
}
int wire_feed(WireParser *p, uint8_t byte, WireFrame *out) {
    size_t n;
    /* One byte in, bounded buffer; rescan retained suffix after corruption. */
    if (p->used == 72u) {
        discard(p);
        ++p->errors;
    }
    p->bytes[p->used++] = byte;
    for (;;) {
        if (p->used == 0u)
            return 0;
        if (p->bytes[0] != 0xaa) {
            discard(p);
            continue;
        }
        if (p->used < 2u)
            return 0;
        if (p->bytes[1] != 0x55) {
            discard(p);
            continue;
        }
        if (p->used < 4u)
            return 0;
        if (p->bytes[3] > 64u) {
            discard(p);
            ++p->errors;
            continue;
        }
        n = (size_t)p->bytes[3] + 8u;
        if (p->used < n)
            return 0;
        if (wire_crc(p->bytes + 2, n - 4u) != wire_u16(p->bytes + n - 2u)) {
            discard(p);
            ++p->errors;
            continue;
        }
        out->type = p->bytes[2];
        out->len = p->bytes[3];
        out->seq = wire_u16(p->bytes + 4);
        memcpy(out->data, p->bytes + 6, out->len);
        p->used = (uint8_t)(p->used - n);
        memmove(p->bytes, p->bytes + n, p->used);
        return 1;
    }
}
