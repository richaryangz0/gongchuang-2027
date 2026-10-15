/* Bench firmware; original board examples: LXB / ALIENTEK.
 * No CAN/PWM output path. Never auto-start a motor on boot. */
#include "board.h"
#include "safety.h"
#include <string.h>
int main(void) {
    Safety safety;
    WireParser parser;
    WireFrame in, out;
    MPU6050 imu;
    uint32_t now, last_status = 0, loop_start, last_rx = 0;
    uint16_t fault, tx_seq = 0;
    uint8_t byte, caps;
    unsigned budget, i;
    int tx;
    memset(&parser, 0, sizeof(parser));
    memset(&imu, 0, sizeof(imu));
    board_init();
    safety_init(&safety, board_boot_id());
    if (!board_boot_id())
        safety_fault(&safety, FAULT_PLATFORM);
#if BOARD_IMU_ENABLE
    mpu6050_init(&imu, board_imu_bus(), 0x68, board_micros());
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
        caps = BOARD_CAPABILITIES;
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
