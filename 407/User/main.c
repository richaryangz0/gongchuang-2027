/* Bench firmware; original board examples: LXB / ALIENTEK.
 * 默认镜像没有任何执行器输出。唯一的动作通路是 BOARD_MOTION_ENABLE（默认 0）：
 * 打开后只驱动 1 号地址的单根轴，且必须先填实测的 STEPS_PER_REV。
 * 不会在上电时自动转动任何电机。 */
#include "board.h"
#include "stm32f4xx.h"
#include "safety.h"
#include "pd42_sched.h"
#include "motion.h"
#include <string.h>

/* 上电时序：按键才上电；传感器/外设先上电，执行器(电机/舵机)最后上电。 */
enum { PW_OFF = 0, PW_WAIT_PI = 1, PW_ACTUATOR = 2 };

/* 按键消抖：稳定 30ms 才判定（低电平 = 按下）。 */
static uint8_t btn_debounced(void) {
    static uint32_t last_change = 0;
    static uint8_t last_raw = 0, stable = 0;
    uint8_t raw = board_button_pressed();
    if (raw != last_raw) {
        last_raw = raw;
        last_change = board_micros();
    } else if ((uint32_t)(board_micros() - last_change) >= 30000u) {
        stable = raw;
    }
    return stable;
}

#if BOARD_CAN_SCHED_ENABLE
/* 只读服务：先把 FIFO0 里的回帧分发给调度器，再推它一拍。
 * 这里只会产生"读 RPM"请求，不构造速度/使能指令。 */
static void can_service(PD42Sched *s, Safety *safety) {
    uint32_t id;
    uint8_t data[8], len;
    int extended, remote, r;
    unsigned n;
    for (n = 0; n < 8u; n++) {
        r = board_can_read(&id, &extended, &remote, data, &len);
        if (!r) {
            break;
        }
        if (r < 0) {
            safety_fault(safety, FAULT_CAN); /* bus-off 只能复位恢复，不自动重试 */
            return;
        }
        pd42_sched_receive(s, id, extended, remote, data, len, board_micros());
    }
    pd42_sched_tick(s, board_micros());
}
#endif

#if BOARD_MOTION_ENABLE
/* 单轴动作服务：先收 ACK，再推事务，最后按决策发下一笔。
 * 只在执行器已上电且无故障时运行；故障停车靠拉低 PC1 切断驱动器供电，
 * 不依赖"制动帧一定能发出去"——驱动器没电时它根本收不到。 */
static void motion_service(PD42Transaction *tx, Motion *m, Safety *safety) {
    PD42Request req;
    uint32_t now = board_micros(), id;
    uint8_t data[8], len;
    int extended, remote, r, action;
    float rpm = 0.0f;
    unsigned n;
    for (n = 0; n < 8u; n++) {
        r = board_can_read(&id, &extended, &remote, data, &len);
        if (!r)
            break;
        if (r < 0) {
            safety_fault(safety, FAULT_CAN);
            return;
        }
        pd42_receive(tx, id, extended, remote, data, len, now);
    }
    pd42_tick(tx, now);
    if (tx->state == PD42_ERROR) {
        safety_fault(safety, FAULT_CAN); /* 失败锁存：不自动重试 */
        return;
    }
    if (tx->state != PD42_IDLE && tx->state != PD42_OK)
        return; /* 还有一笔在途，等它收尾 */
    action = motion_step(m, safety->state == SAFE_ARMED, safety->wheel, safety->stop_epoch,
                         (float)BOARD_MOTION_STEPS_PER_REV, &rpm);
    if (action == MOTION_BRAKE) {
        if (pd42_brake(&req, (uint8_t)BOARD_MOTION_ADDR) &&
            pd42_begin(tx, 0x1000u | BOARD_MOTION_ADDR, BOARD_MOTION_RX_ID, &req, now))
            motion_sent(m, action, 0);
    } else if (action == MOTION_SPEED) {
        if (pd42_speed(&req, (uint8_t)BOARD_MOTION_ADDR, rpm, (uint8_t)BOARD_MOTION_ACCEL) &&
            pd42_begin(tx, 0x1000u | BOARD_MOTION_ADDR, BOARD_MOTION_RX_ID, &req, now))
            motion_sent(m, action, safety->wheel[MOTION_AXIS]);
    }
}
#endif

int main(void) {
    Safety safety;
    WireParser parser;
    WireFrame in, out;
    MPU6050 imu;
    uint32_t now, last_status = 0, loop_start, last_rx = 0;
    uint16_t fault, tx_seq = 0;
    uint8_t byte, caps, pw_stage = PW_OFF, btn = 0, btn_prev = 0;
    unsigned budget, i;
    int tx;
#if BOARD_CAN_SCHED_ENABLE
    PD42Sched sched;
#endif
#if BOARD_MOTION_ENABLE
    PD42Transaction motion_tx;
    Motion motion;
#endif
    memset(&parser, 0, sizeof(parser));
    memset(&imu, 0, sizeof(imu));
    board_init();
    safety_init(&safety, board_boot_id());
    if (!board_boot_id())
        safety_fault(&safety, FAULT_PLATFORM);
    /* CAN2 外设寄存器初始化不依赖外部供电，上电即做（CAN2 与 CAN1 共享时钟，
     * 先一起使能时钟再初始化 CAN2）。失败则锁 FAULT，执行器不会上电。 */
    if (!board_can_init())
        safety_fault(&safety, FAULT_CAN);
#if BOARD_CAN_SCHED_ENABLE
    {
        /* 地址 1..4、上行 ID 0x101..0x104 取自引脚使用表的出厂默认值，逐台上电后固化。
         * 只读轮询，不产生速度/使能指令。 */
        unsigned k;
        pd42_sched_init(&sched, board_can_bus(), board_micros());
        for (k = 0; k < 4u; k++) {
            pd42_sched_add(&sched, (uint8_t)(k + 1u), 0x101u + k);
            pd42_sched_set_job(&sched, k, PD42_JOB_RPM);
        }
    }
#endif
#if BOARD_MOTION_ENABLE
    pd42_transaction_init(&motion_tx, board_can_bus(), board_micros());
    motion_init(&motion, safety.stop_epoch);
#endif
    for (;;) {
        loop_start = board_micros();
        now = loop_start;
        fault = board_take_rx_fault();
        if (fault) {
            safety_fault(&safety, fault);
            parser.used = 0;
            ++parser.errors;
        }
        fault = board_live_faults();
        if ((safety.faults & fault) != fault)
            safety_fault(&safety, fault);
        safety_tick(&safety, now);
        if (parser.used && (uint32_t)(now - last_rx) >= 5000u) {
            parser.used = 0;
            ++parser.errors;
        }
        for (budget = 0; budget < 128u && board_rx_byte(&byte); budget++) {
            last_rx = board_micros();
            if (wire_feed(&parser, byte, &in))
                safety_receive(&safety, &in, board_micros(), board_live_faults());
        }
        /* ---- 上电时序状态机 ---- */
        btn = btn_debounced();
        if (pw_stage == PW_OFF) {
            if (btn && !btn_prev) {
                /* 先给传感器/外设上电，再初始化依赖供电的 IMU 芯片与编码器 */
                board_power_set(BOARD_PWR_AUX, 1);
                /* 编码器是纯输入，定时器只计数、不驱动外部器件；放在 AUX 上电之后清零 CNT，
                 * 让计数零点对应编码器已经供电的时刻。 */
                board_encoder_init();
#if BOARD_IMU_ENABLE
                mpu6050_init(&imu, board_imu_bus(), 0x68, board_micros());
#endif
                pw_stage = PW_WAIT_PI;
            }
        } else if (pw_stage == PW_WAIT_PI) {
            /* 等 Pi 就绪握手(HELLO 使 safety 进入 READY)后再给执行器上电 */
            if (safety.state == SAFE_READY) {
                board_power_set(BOARD_PWR_ACTUATORS, 1);
                pw_stage = PW_ACTUATOR;
            }
        }
        /* 故障/失联：立即断执行器电源（比赛停机=退赛，不自动恢复上电）。
         * 真正的死机/复位由 IWDG 复位兜底：复位后引脚浮空，开关电路下拉默认断电。 */
        if (safety.faults)
            board_power_set(BOARD_PWR_ACTUATORS, 0);
        /* ---- CAN 业务：只有执行器真的上电了才碰总线 ----
         * 驱动器没供电时它不会 ACK，此时发任何帧都只是在累计错误计数，
         * 很快就会把 CAN 推进 bus-off；所以两道门（上电阶段 + 无故障）缺一不可。 */
#if BOARD_CAN_SCHED_ENABLE
        if (pw_stage == PW_ACTUATOR && !safety.faults)
            can_service(&sched, &safety);
#endif
#if BOARD_MOTION_ENABLE
        if (pw_stage == PW_ACTUATOR && !safety.faults)
            motion_service(&motion_tx, &motion, &safety);
#endif
        btn_prev = btn;
        caps = BOARD_CAPABILITIES;
#if BOARD_MOTION_ENABLE
        caps |= CAP_MOTION; /* 本镜像确实具备单轴运动输出能力，照实上报 */
#endif
        now = board_micros();
        if ((uint32_t)(now - last_status) >= 20000u) {
            if (imu.valid && (uint32_t)(now - imu.sampled_us) <= 20000u)
                caps |= CAP_IMU;
            safety_status(&safety, &out, now, caps, parser.errors);
            out.seq = tx_seq;
            tx = board_tx(&out);
            if (tx > 0) {
                ++tx_seq;
                last_status = now;
            } else if (tx < 0)
                safety_fault(&safety, FAULT_PLATFORM);
        }
#if BOARD_IMU_ENABLE
        if (mpu6050_tick(&imu, board_micros())) {
            memset(&out, 0, sizeof(out));
            out.type = MSG_IMU;
            out.len = 20;
            out.seq = tx_seq;
            wire_put32(out.data, imu.sampled_us);
            for (i = 0; i < 3; i++) {
                wire_put16(out.data + 4 + 2 * i, (uint16_t)imu.accel[i]);
                wire_put16(out.data + 10 + 2 * i, (uint16_t)imu.gyro[i]);
            }
            wire_put16(out.data + 16, (uint16_t)imu.temperature);
            wire_put16(out.data + 18, imu.seq);
            tx = board_tx(&out);
            if (tx > 0)
                ++tx_seq;
            else if (tx < 0)
                safety_fault(&safety, FAULT_PLATFORM);
        }
#else
        (void)i;
#endif
        now = board_micros();
        safety_tick(&safety, now);
        if ((uint32_t)(now - loop_start) < 10000u)
            board_watchdog_feed();
    }
}
