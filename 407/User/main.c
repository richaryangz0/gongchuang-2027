/* 比赛共用主循环。只有底盘联调目标启用四轮输出。 */
#include "board.h"

#if !BOARD_USB_TEST
#include "match_peripherals.h"
#include "safety.h"
#if BOARD_DUAL_MODE
#include "bench_all.h"
#endif
#include "pd42_sched.h"

#if BOARD_CHASSIS_ENABLE
#include "wheel_group.h"
static WheelGroup wheels;
/* Pi sends signed motor speeds in FL, FR, RL, RR order. */
static const WheelWiring wiring = CHASSIS_WIRING_1005;

static void chassis_tick(Safety *s) {
    uint32_t now = board_micros();
    unsigned i;
    chassis_check(s, board_usb_configured(), match_capabilities(now) & CAP_IMU);
    wheel_group_service(&wheels, s, now);
    for (i = 0; i < 8u; ++i) {
        uint32_t id;
        uint8_t data[8], len;
        int extended, remote;
        int result = board_can_read(&id, &extended, &remote, data, &len);
        if (result < 0 && !(s->faults & FAULT_CAN)) {
            wheel_group_note_fault(&wheels, WHEEL_BUS_OFF, board_micros());
            safety_fault(s, FAULT_CAN);
        }
        if (result <= 0)
            break;
        wheel_group_receive(&wheels, s, id, extended, remote, data, len, board_micros());
    }
}
#endif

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


static void publish(WireFrame *frame, Safety *safety, uint16_t *seq) {
    int result;
    frame->seq = *seq;
    result = board_tx(frame);
    if (result > 0)
        ++*seq;
    else if (result < 0 && !(safety->faults & FAULT_PLATFORM))
        safety_fault(safety, FAULT_PLATFORM);
}

int main(void) {
    Safety safety;
    WireParser parser = {0};
    WireFrame in, out;
    uint32_t now, last_status = 0, loop_start, last_rx = 0;
    uint16_t fault, tx_seq = 0;
    uint8_t byte;
    unsigned budget;
#if BOARD_CHASSIS_ENABLE
    uint32_t fault_esr = 0, last_fault_report = 0;
    int have_fault = 0;
#endif
#if BOARD_IMU_TRACE && !BOARD_DUAL_MODE
    uint32_t last_trace = 0;
#endif
#if BOARD_CAN_SCHED_ENABLE
    PD42Sched sched;
    unsigned k;
#endif

    board_init();
#if BOARD_USB_ENABLE
    board_usb_init();
#endif
#if BOARD_DUAL_MODE
    /* USB is the only live control interface until a fresh boot selection.
     * Neither protocol parser is called while waiting, and neither can return
     * to the selector without an MCU reset. */
    while (boot_mode_poll() == BOOT_WAIT)
        board_watchdog_feed();
    if (boot_mode_role() == BOOT_BENCH) {
        bench_all_init();
        for (;;) {
            board_watchdog_feed();
            bench_all_tick();
        }
    }
#endif
    match_peripherals_init();
    safety_init(&safety, board_boot_id());
    if (!board_boot_id())
        safety_fault(&safety, FAULT_PLATFORM);
#if BOARD_CHASSIS_ENABLE
    if (!board_can_init() || !wheel_group_init(&wheels, board_can_bus(), &wiring, board_micros())) {
        wheel_group_note_fault(&wheels, WHEEL_INIT_FAILED, board_micros());
        safety_fault(&safety, FAULT_CAN);
    }
#endif

#if BOARD_CAN_SCHED_ENABLE
    /* 旧台架只读 RPM 轮询，当前比赛输入联测默认关闭。 */
    if (!board_can_init())
        safety_fault(&safety, FAULT_CAN);
    pd42_sched_init(&sched, board_can_bus(), board_micros());
    for (k = 0; k < 4u; k++) {
        pd42_sched_add(&sched, (uint8_t)(k + 1u), 0x101u + k);
        pd42_sched_set_job(&sched, k, PD42_JOB_RPM);
    }
#endif

    for (;;) {
        loop_start = board_micros();
        fault = board_take_rx_fault();
        if (fault) {
            safety_fault(&safety, fault);
            parser.used = 0;
            ++parser.errors;
        }
        fault = board_live_faults();
        if ((safety.faults & fault) != fault)
            safety_fault(&safety, fault);
        safety_tick(&safety, loop_start);
        if (parser.used && (uint32_t)(loop_start - last_rx) >= 5000u) {
            parser.used = 0;
            ++parser.errors;
        }
        for (budget = 0; budget < 128u && board_rx_byte(&byte); budget++) {
            last_rx = board_micros();
            if (wire_feed(&parser, byte, &in) && !match_display_receive(&in)) {
                uint16_t live = board_live_faults();
#if BOARD_CHASSIS_ENABLE
                /* 锁存本身不是"活动故障"，否则 CLEAR 永远被拒、只能复位。
                 * 停车序列没跑完之前仍然拦着，避免没做完失能与复查就清除。 */
                if (!wheels.configured || wheel_group_clear_blocked(&wheels))
                    live |= FAULT_CAN;
                if (!(match_capabilities(last_rx) & CAP_IMU))
                    live |= FAULT_PLATFORM;
                if ((wheels.latched || wheels.token) && in.type == MSG_CONTROL &&
                    in.len == 8u && in.data[0] == CONTROL_HELLO) {
                    ++safety.rejected;
                    continue;
                }
#endif
                safety_receive(&safety, &in, last_rx, live);
            }
        }
#if BOARD_CHASSIS_ENABLE
        chassis_tick(&safety);
        /* 清除故障后轮组会重建并清空首错快照，这时要重新允许捕获下一次首错。 */
        if (have_fault && !wheels.first.reason)
            have_fault = 0;
        if (!have_fault && wheels.first.reason) {
            fault_esr = board_can_esr();
            last_fault_report = board_micros() - 250000u;
            have_fault = 1;
            /* 首错那一刻的分片/回包时序，只在诊断文本里出现一次。 */
            match_wheel_diag_report(&wheels.first, safety.boot_id, fault_esr);
        }
#endif
#if BOARD_CAN_SCHED_ENABLE
        if (!safety.faults)
            can_service(&sched, &safety);
#endif
        now = board_micros();
#if BOARD_CHASSIS_ENABLE
        /* 冻结首错，低频重发使重新接入的只读程序也能取回现场。 */
        if (have_fault && (uint32_t)(now-last_fault_report) >= 250000u &&
            wheel_fault_frame(&wheels, &out, safety.boot_id, fault_esr)) {
            last_fault_report = now;
            publish(&out, &safety, &tx_seq);
        }
#endif
        if ((uint32_t)(now - last_status) >= 20000u) {
            uint8_t caps = match_capabilities(now);
#if BOARD_CHASSIS_ENABLE
            if (wheel_group_ready(&wheels, &safety))
                caps |= CAP_MOTION;
#endif
            last_status = now;
            safety_status(&safety, &out, now, caps, parser.errors);
            publish(&out, &safety, &tx_seq);
        }
#if BOARD_CHASSIS_ENABLE
        /* CAN 已建事务至发送完成期间不启动同步 I2C。下一拍继续服务
         * 会话和邮箱；进入等回包阶段即放行整对采样，不消耗未采的时间戳。 */
        now = board_micros();
        if (!wheel_group_tx_pending(&wheels) && match_encoder_frame(&out, now)) {
            publish(&out, &safety, &tx_seq);
            if (match_imu_frame(&out, now))
                publish(&out, &safety, &tx_seq);
        }
#else
        if (match_encoder_frame(&out, board_micros()))
            publish(&out, &safety, &tx_seq);
        if (match_imu_frame(&out, board_micros()))
            publish(&out, &safety, &tx_seq);
#endif
        match_display_tick(board_micros());

#if BOARD_UART_LOG
        if (board_log_service(board_micros()))
            match_log_report(safety.state, safety.faults, parser.errors);
#endif
#if BOARD_IMU_TRACE && !BOARD_DUAL_MODE
        /* 1Hz IMU 诊断行（仅诊断构建）：状态机阶段 + 最近失败现场，见 match_peripherals.c */
        if ((uint32_t)(now - last_trace) >= 1000000u) {
            last_trace = now;
            match_imu_trace_report(now);
        }
#endif

        now = board_micros();
        safety_tick(&safety, now);
        if ((uint32_t)(now - loop_start) < 10000u)
            board_watchdog_feed();
    }
}
#endif /* !BOARD_USB_TEST */
