#ifndef GC_WHEEL_GROUP_H
#define GC_WHEEL_GROUP_H
#include "pd42.h"
#include "safety.h"

#define WHEEL_GROUP_RATE_US 25000u
#define WHEEL_GROUP_STEPS_PER_REV 3200u
/* 失能后先等轮子停稳再读转速。麦轮惯性滑行时驱动器会报 1 RPM，
 * 立即复查会把正常停车判成未停车。 */
#define WHEEL_STOP_SETTLE_US 300000u
/* 转速回包是整数 RPM，最低位就是 1。失能加刹车并整定 300 ms 后仍会读到 ±1
 * （2026-12-20 前进 1.6 m 实测：地址 1 在第二次复查报 +1，锁 WHEEL_MOVING）。
 * 已给足整定和一次刹车补救仍不归零，说明这 1 RPM 是读数分辨率而不是滑行，
 * 因此 |rpm| ≤ 1 视为静止（Φ80 mm 轮上界约 4 mm/s；若为电机轴还要再除减速比）。
 * |rpm| ≥ 2 仍按未停车锁存，机械停机链（失能 + 刹车）不变。 */
#define WHEEL_STOP_RPM_TOL 1
/* 车体调度上限直接取 v2 输入包络：一版固件覆盖 0–0.50 m/s 全速域，
 * 不再靠 Chassis/ChassisFast 两个构建切档。 */
#ifndef CHASSIS_MAX_STEPS_S
#define CHASSIS_MAX_STEPS_S CMD_LIMIT_STEPS_S
#endif
#if CHASSIS_MAX_STEPS_S <= 0 || CHASSIS_MAX_STEPS_S > CMD_LIMIT_STEPS_S
#error "Chassis speed limit must fit inside the session command envelope"
#endif

typedef struct {
    uint8_t address[4]; /* FL、FR、RL、RR，须与实车标定表一致 */
    int8_t direction[4]; /* 车体正轮速对应电机正转为 +1，反转为 -1 */
} WheelWiring;

/* 1005 实测接线，Pi 在发包前按轮位处理安装极性。 */
#define CHASSIS_WIRING_1005 {{3, 4, 2, 1}, {1, 1, 1, 1}}

/* 前四个原因与 PD42_* 一致。首次异常后冻结，不能被停车补救覆盖。 */
enum { WHEEL_MOVING = 5, WHEEL_BUS_OFF, WHEEL_INIT_FAILED };
typedef struct {
    uint32_t at_us, elapsed_us, rx_id;
    int16_t rpm;
    uint8_t stage, reason, addr, fn, pass, rx_len, rx[8];
    /* 首错当时那笔事务的分片/回包时序，字段含义同 PD42Transaction。
     * 不进上行帧，只在诊断文本里打印。 */
    uint32_t frag_sent_us[PD42_MAX_FRAGS], frag_done_us[PD42_MAX_FRAGS], early_us;
    uint8_t frags, early_state, early_sent, early_count;
} WheelFailure;

typedef struct {
    PD42Transaction tx;
    WheelWiring wiring;
    int16_t goal[4];
    uint32_t token, stop_epoch, last_group_us;
    uint16_t seq;
    uint8_t enabled, mode_ready, in_group, wheel, pending, latched;
    uint8_t stopping, stop_failed, configured, can_failed;
    uint8_t prepared, stationary, checking, stop_pass;
    uint8_t brake_pending, disable_retry, retried;
    uint32_t verify_us, settle_us;
    WheelFailure first;
} WheelGroup;

/* 同一调度器接 CAN1 或仿真驱动器。 */
int wheel_group_init(WheelGroup *g, PD42Bus bus, const WheelWiring *wiring, uint32_t now);
void wheel_group_tick(WheelGroup *g, const Safety *s, uint32_t now);
void wheel_group_service(WheelGroup *g, Safety *s, uint32_t now);
int wheel_group_ready(const WheelGroup *g, const Safety *s);
/* 仅发送阶段暂缓同步 I2C，等回包时照常采样。 */
int wheel_group_tx_pending(const WheelGroup *g);
/* 故障锁存但停车序列还没跑完时，操作员的 CONTROL_CLEAR 不能生效；
 * 跑完（stop_pass 到 3）才允许清除并重建轮组。 */
int wheel_group_clear_blocked(const WheelGroup *g);
void wheel_group_note_fault(WheelGroup *g, uint8_t reason, uint32_t now);
int wheel_fault_frame(const WheelGroup *g, WireFrame *out, uint32_t boot, uint32_t esr);
void chassis_check(Safety *s, int usb_ready, int imu_ready);
void wheel_group_receive(WheelGroup *g, const Safety *s, uint32_t id, int extended, int remote,
                         const uint8_t *p, uint8_t n, uint32_t now);
#endif
