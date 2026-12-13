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

#endif
