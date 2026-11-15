/* L0 负样本探针
 *
 * 每条样本的期望值都来自接口契约文本（"魔数错 / CRC 错 / 长度越界 / 截断的帧
 * 不得被接受"、"未握手不得进入 ARMED"），不由被测实现生成。
 * 探针只消费布尔结果（接受/拒绝），因此不需要任何"金标准数值"。
 *
 * 退出码 0 = 全部坏样本被拒绝；非 0 = 至少一条被放行（判据无效）。
 */
#include "wire.h"
#include "safety.h"

#include <stdio.h>
#include <string.h>

static int missed;

static void expect_reject(const char *name, int accepted) {
    if (accepted) {
        printf("REJECT-MISS %s\n", name);
        ++missed;
    } else {
        printf("reject-ok %s\n", name);
    }
}

/* 把一段字节灌进解析器，返回被"成功解析"的次数。 */
static int feed(const uint8_t *bytes, size_t n) {
    WireParser p;
    WireFrame f;
    size_t i;
    int accepted = 0;
    memset(&p, 0, sizeof p);
    memset(&f, 0, sizeof f);
    for (i = 0; i < n; i++) {
        accepted += wire_feed(&p, bytes[i], &f);
    }
    return accepted;
}

static int wire_cases(void) {
    WireFrame valid;
    uint8_t frame[WIRE_MAX_FRAME];
    uint8_t buf[WIRE_MAX_FRAME];
    size_t n;
    int fails = 0;

    memset(&valid, 0, sizeof valid);
    valid.type = MSG_CMD;
    valid.len = 4u;
    valid.seq = 7u;
    valid.data[0] = 1u;
    valid.data[1] = 2u;
    valid.data[2] = 3u;
    valid.data[3] = 4u;

    n = wire_encode(frame, &valid);
    if (n == 0u) {
        printf("ENCODE-FAIL 无法构造基准帧\n");
        return 1;
    }

    /* 0 正样本：完整合法帧必须被接受，否则下面的拒绝判定没有意义 */
    if (feed(frame, n) != 1) {
        printf("BASELINE-FAIL 合法帧未被接受，拒绝判定无意义\n");
        ++missed;
        ++fails;
    } else {
        printf("baseline-ok valid-frame-accepted\n");
    }

    /* 1 魔数第二字节错 */
    memcpy(buf, frame, n);
    buf[1] = 0x54u;
    expect_reject("bad-magic", feed(buf, n));

    /* 2 CRC 错：翻最后一字节 */
    memcpy(buf, frame, n);
    buf[n - 1u] ^= 0xffu;
    expect_reject("bad-crc", feed(buf, n));

    /* 3 CRC 陈旧：改载荷但不更新 CRC */
    memcpy(buf, frame, n);
    buf[6] ^= 0x01u;
    expect_reject("stale-crc", feed(buf, n));

    /* 4 长度越界：声明 65 > WIRE_MAX_PAYLOAD */
    memcpy(buf, frame, n);
    buf[3] = 65u;
    expect_reject("len-overflow", feed(buf, n));

    /* 5 截断：少给一字节 */
    expect_reject("truncated", feed(frame, n - 1u));

    return fails;
}

static int safety_cases(void) {
    Safety s;
    WireFrame f;
    int fails = 0;

    /* 6 未握手直接 ARM 必须被拒，且状态不得离开 DISARMED */
    safety_init(&s, 123u);
    memset(&f, 0, sizeof f);
    f.type = MSG_CONTROL;
    f.len = 8u;
    f.data[0] = CONTROL_ARM;
    f.data[1] = LINK_VERSION;
    wire_put32(f.data + 4, 0u);
    expect_reject("arm-without-hello", safety_receive(&s, &f, 0u, 0u));
    if (s.state != SAFE_DISARMED) {
        printf("REJECT-MISS arm-without-hello-state-changed\n");
        ++missed;
        ++fails;
    }

    /* 7 已握手后，错误 token 的指令必须被拒 */
    safety_init(&s, 123u);
    memset(&f, 0, sizeof f);
    f.type = MSG_CONTROL;
    f.len = 8u;
    f.data[0] = CONTROL_HELLO;
    f.data[1] = LINK_VERSION;
    /* HELLO 是正样本，结果不在此断言 */
    (void)safety_receive(&s, &f, 0u, 0u);

    memset(&f, 0, sizeof f);
    f.type = MSG_SESSION_CMD;
    f.len = 20u;
    f.seq = 1u;
    wire_put32(f.data, s.token ^ 0xffffffffu);
    f.data[4] = 1u;
    expect_reject("wrong-token", safety_receive(&s, &f, 0u, 0u));

    return fails;
}

int main(void) {
    wire_cases();
    safety_cases();
    if (missed != 0) {
        printf("L0-NEGATIVE-FAIL 漏放 %d 条坏样本\n", missed);
        return 1;
    }
    printf("L0-NEGATIVE-OK %d 条坏样本全部被拒绝\n", 7);
    return 0;
}
