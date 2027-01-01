#ifndef GC_DIAG_TEXT_H
#define GC_DIAG_TEXT_H
#include <stdint.h>
/* CDC 诊断各档共用，无浮点格式化。调用方为十进制数预留至少 11 字节。 */
static inline char *put_u32(char *p, uint32_t v) {
    char t[10];
    int n = 0;
    do {
        t[n++] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v);
    while (n)
        *p++ = t[--n];
    return p;
}
static inline char *put_i32(char *p, int32_t v) {
    uint32_t u;
    if (v < 0) {
        *p++ = '-';
        u = (uint32_t)(-(int64_t)v);
    } else {
        u = (uint32_t)v;
    }
    return put_u32(p, u);
}
static inline unsigned hex_value(char c) {
    if (c >= '0' && c <= '9')
        return (unsigned)(c - '0');
    if (c >= 'A' && c <= 'F')
        return (unsigned)(c - 'A' + 10);
    return 16u;
}

static inline char *hex_write(char *p, uint32_t value, unsigned digits) {
    static const char hex[] = "0123456789ABCDEF";
    while (digits)
        *p++ = hex[(value >> (4u * --digits)) & 15u];
    return p;
}

static inline char *append(char *p, const char *text) {
    while (*text)
        *p++ = *text++;
    return p;
}

#endif
