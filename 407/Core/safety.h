/* ============================================================================
 * safety —— 安全核心状态机（纯逻辑，不碰硬件，可在电脑上测试）
 *
 * 干什么：整车「安全」的关键——保证只有「合法会话 + 显式使能」后才能让电机转，
 * 一旦失联/超时/故障就立刻停止。它是 Pi 指令和实际执行器之间的那道门。
 *
 * 状态机：DISARMED(未武装) → READY(就绪，等 ARM) → ARMED(已武装，可动) → FAULT(故障)
 *   - HELLO 建会话（生成随机 token）→ READY；
 *   - ARM 需要「token 匹配 + 已收到一次零目标 + 100ms 内」才进 ARMED；
 *   - ARMED 后 200ms 没收到合法指令 → 超时故障 FAULT_TIMEOUT；
 *   - 任何故障 → 目标清零 + 会话失效，禁止自动恢复（要 CLEAR 才能清）。
 * 纯状态机：不碰寄存器，只根据输入帧和当前时间做决策，主机可直接测。
 * ============================================================================
 */
#ifndef GC_SAFETY_H
#define GC_SAFETY_H
#include "wire.h"
#define LINK_VERSION 2u          /* 协议版本 */
#define CMD_TIMEOUT_US 200000u   /* ARMED 下 200ms 无合法指令就超时 */
#define ARM_ZERO_AGE_US 100000u  /* 收到的「零目标」有效期 100ms，过期不能 ARM */
/* 单轮目标速度软件包络 ±6400 等效步/s。3200 步/转、Φ80 mm 轮 → 12733 步/m，
 * 6400 步/s ≈ 0.50 m/s，给整车速度留满余量，换速度不用再换构建。
 * 这是输入合法性上限，不是推荐速度；实际速度由 Pi 的 v_max 和加速度斜坡决定。 */
#define CMD_LIMIT_STEPS_S 6400
/* 安全状态 */
enum { SAFE_DISARMED = 0, SAFE_READY = 1, SAFE_ARMED = 2, SAFE_FAULT = 3 };
/* CONTROL 帧的 op 操作码 */
enum { CONTROL_HELLO = 1, CONTROL_ARM = 2, CONTROL_DISARM = 3, CONTROL_CLEAR = 4 };
/* 故障位（可叠加） */
enum { FAULT_TIMEOUT = 1, FAULT_RX = 2, FAULT_CAN = 4, FAULT_PLATFORM = 8 };
/* 能力位（上报给 Pi） */
enum { CAP_BENCH = 1, CAP_IMU = 2, CAP_MOTION = 4, CAP_AXES = 8 };
/* 安全核心的全部状态 */
typedef struct {
    uint8_t state, have_seq, have_zero;  /* 状态 / 有无已收序号 / 有无未过期零目标 */
    uint16_t faults, last_seq;           /* 故障位 / 最后合法序号 */
    uint32_t token, nonce, boot_id, last_cmd_us, zero_us, rejected, stop_epoch;
    int16_t wheel[4];                    /* 当前接受的四轮目标 */
} Safety;
void safety_init(Safety *s, uint32_t boot_id);   /* 初始化（用 boot_id 作会话种子） */
void safety_fault(Safety *s, uint16_t faults);   /* 置故障并立即 disarm */
void safety_tick(Safety *s, uint32_t now_us);    /* 周期推进：查超时、零目标过期 */
int safety_receive(Safety *s, const WireFrame *f, uint32_t now_us, uint16_t live_faults);
/* 处理一条收到的指令，合法返回 1，非法返回 0（内部计数 rejected） */
void safety_status(const Safety *s, WireFrame *f, uint32_t now_us, uint8_t capabilities,
                   uint32_t rx_errors);          /* 生成 STATUS 上报帧 */
#endif
