/* 比赛固件主循环。本阶段只接 Pi 通信、传感器与屏幕。 */
#include "board.h"

#if !BOARD_USB_TEST
#include "match_peripherals.h"
#include "safety.h"
#include "pd42_sched.h"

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
#if BOARD_CAN_SCHED_ENABLE
    PD42Sched sched;
    unsigned k;
#endif

    board_init();
#if BOARD_USB_ENABLE
    board_usb_init();
#endif
    match_peripherals_init();
    safety_init(&safety, board_boot_id());
    if (!board_boot_id())
        safety_fault(&safety, FAULT_PLATFORM);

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
            if (wire_feed(&parser, byte, &in) && !match_display_receive(&in))
                safety_receive(&safety, &in, last_rx, board_live_faults());
        }
#if BOARD_CAN_SCHED_ENABLE
        if (!safety.faults)
            can_service(&sched, &safety);
#endif
        now = board_micros();
        if ((uint32_t)(now - last_status) >= 20000u) {
            last_status = now;
            safety_status(&safety, &out, now, match_capabilities(now), parser.errors);
            publish(&out, &safety, &tx_seq);
        }
        if (match_encoder_frame(&out, board_micros()))
            publish(&out, &safety, &tx_seq);
        if (match_imu_frame(&out, board_micros()))
            publish(&out, &safety, &tx_seq);
        match_display_tick(board_micros());

        now = board_micros();
        safety_tick(&safety, now);
        if ((uint32_t)(now - loop_start) < 10000u)
            board_watchdog_feed();
    }
}
#endif /* !BOARD_USB_TEST */
