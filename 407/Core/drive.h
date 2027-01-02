/* 直线轴与单轴回零模型。实机底盘主循环未接机械臂。 */
#ifndef GC_DRIVE_H
#define GC_DRIVE_H
#include "pd42.h"

enum { DRIVE_LIFT = 0, DRIVE_EXTEND = 1 };
int drive_linear(PD42Request *r, uint8_t addr, uint8_t axis, int32_t um,
                 uint8_t reverse, uint16_t rpm, uint8_t accel);
int drive_wheel(PD42Request *r, uint8_t addr, int32_t steps_s, uint8_t accel);

enum { HOME_IDLE, HOME_CONFIG, HOME_POLL, HOME_DONE, HOME_FAULT };
typedef struct {
    uint8_t addr, input, reverse;
    uint16_t current_ma;
    uint32_t rpm, timeout_ms;
} HomeConfig;
typedef struct {
    HomeConfig config;
    uint8_t state, running;
    uint32_t started_ms;
} HomeAxis;

/* 只在显式初始化后的 IDLE 启动。调用方每次最多挂一笔事务，超时也要调用。 */
int home_start(HomeAxis *h, HomeConfig config, uint32_t now_ms, PD42Request *next);
/* ack=经 pd42_receive 校验的事务。NULL 表示没有新回执，返回 1 表示有新请求。 */
int home_step(HomeAxis *h, const PD42Transaction *ack, uint32_t now_ms, PD42Request *next);
#endif
