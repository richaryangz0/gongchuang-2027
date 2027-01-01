#ifndef GC_MATCH_PERIPHERALS_H
#define GC_MATCH_PERIPHERALS_H

#include "wire.h"

/* 主循环独占状态。服务只采集传感器及驱动显示，不操作会话和执行器。 */
void match_peripherals_init(void);
uint8_t match_capabilities(uint32_t now);
int match_encoder_frame(WireFrame *out, uint32_t now);
int match_imu_frame(WireFrame *out, uint32_t now);
int match_display_receive(const WireFrame *frame);
void match_display_tick(uint32_t now);
void match_log_report(uint8_t state, uint16_t faults, uint32_t parse_errors);

/* IMU 诊断探针（BOARD_IMU_TRACE=1 时可用）：经 CDC 发一条当前状态与
 * 最近一次失败现场的文本行。正常构建中不编译。 */
#if BOARD_IMU_TRACE
void match_imu_trace_report(uint32_t now);
#endif

/* 四轮首错诊断（底盘构建）：首错锁存时经 CDC 发一行文本，补上分片与回包时序。
 * 只在上行二进制帧之外增一条文本，不改帧格式。 */
#if BOARD_CHASSIS_ENABLE
#include "wheel_group.h"
void match_wheel_diag_report(const WheelFailure *fault, uint32_t boot, uint32_t esr);
#endif

#endif
