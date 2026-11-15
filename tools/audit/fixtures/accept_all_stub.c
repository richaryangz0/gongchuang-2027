/* "全接受"桩件：故意实现成来者不拒。
 *
 * 用途只有一个：证明 negative_probe.c 的拒绝判定真的能变红。
 * 如果拿这份桩件去跑探针仍然显示全绿，说明负样本检查本身是假绿，
 * L0 必须判红（见 l0_guard.py 的 C4-c3-can-go-red）。
 *
 * 本文件不参与任何产品构建。
 */
#include "wire.h"
#include "safety.h"

#include <string.h>

size_t wire_encode(uint8_t *out, const WireFrame *f) {
    /* 构造一个结构上合法的帧，保证探针能拿到"基准正样本" */
    if (f->len > WIRE_MAX_PAYLOAD) {
        return 0u;
    }
    out[0] = 0xaau;
    out[1] = 0x55u;
    out[2] = f->type;
    out[3] = f->len;
    wire_put16(out + 4, f->seq);
    memcpy(out + 6, f->data, f->len);
    out[6 + f->len] = 0u;
    out[7 + f->len] = 0u;
    return (size_t)f->len + 8u;
}

int wire_feed(WireParser *p, uint8_t byte, WireFrame *out) {
    /* 缺陷所在：无条件接受，任何坏样本都放行 */
    (void)p;
    (void)byte;
    (void)out;
    return 1;
}

void wire_put16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

void wire_put32(uint8_t *p, uint32_t v) {
    wire_put16(p, (uint16_t)v);
    wire_put16(p + 2, (uint16_t)(v >> 16));
}

void safety_init(Safety *s, uint32_t boot_id) {
    memset(s, 0, sizeof *s);
    s->boot_id = boot_id;
    s->state = SAFE_DISARMED;
}

int safety_receive(Safety *s, const WireFrame *f, uint32_t now_us, uint16_t live_faults) {
    /* 缺陷所在：不校验 token、不校验状态机，一律接受 */
    (void)f;
    (void)now_us;
    (void)live_faults;
    s->state = SAFE_ARMED;
    return 1;
}
