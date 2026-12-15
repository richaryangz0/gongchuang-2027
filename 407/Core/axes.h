/* 可移植的五轴协议层。仅虚拟 407 调用，无 GPIO、CAN 或 PWM 写入。 */
#ifndef GC_AXES_H
#define GC_AXES_H
#include "safety.h"

/* 固定顺序为云台、升降、伸缩、单指张角、后盘。单位 0.001° 或 0.001 mm。 */
typedef struct {
    uint32_t token, id;
    int32_t goal[5];
} AxesTarget;

typedef struct {
    int32_t position[5];
    uint8_t valid, homed, reached, lower, upper, fault;
} AxesSample;

void axes_sync(AxesTarget *a, const Safety *s);
int axes_receive(AxesTarget *a, const Safety *s, const WireFrame *f);
int axes_state(WireFrame *out, const AxesTarget *a, const Safety *s,
               uint32_t now_us, const AxesSample *sample);
#endif
