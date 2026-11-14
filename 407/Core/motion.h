#ifndef GC_MOTION_H
#define GC_MOTION_H
#include <stdint.h>
/* 单轴台架动作决策：只驱动 MOTION_AXIS 这一根，其余三轮必须为零。
 *
 * 这里只决定"下一步该做什么"，不碰 CAN、不读时钟、不碰 GPIO；执行由 main 完成。
 * 这样每个分支都能在主机上测出来，而不是等真板接上才知道会怎样。
 *
 * 目标单位沿用接口契约的"等效步/s"；换算到电机轴 RPM 需要 steps_per_rev
 * （整步/转 × 细分），没实测就不能填，所以本模块对非法换算直接拒绝。 */
#define MOTION_AXIS 0

enum { MOTION_NONE = 0, MOTION_BRAKE = 1, MOTION_SPEED = 2 };

typedef struct {
    int16_t sent;        /* 最近一次成功发出的目标（等效步/s） */
    uint32_t epoch;      /* 已处理的 stop_epoch */
    uint32_t rejects;    /* 无法执行的目标计数（多轴 / 过小 / 换算非法） */
    uint8_t stopped;     /* 已发过制动，不每拍重复发 */
    uint8_t unsupported; /* 收到多轴非零目标：本固件不执行，保持停车 */
} Motion;

void motion_init(Motion *m, uint32_t stop_epoch);
/* armed: safety 是否处于 SAFE_ARMED；wheel: 四轮目标；steps_per_rev: 电机轴每转等效步数。
 * rpm 仅在返回 MOTION_SPEED 时写入。返回 MOTION_NONE 表示本拍不发任何帧。 */
int motion_step(Motion *m, int armed, const int16_t wheel[4], uint32_t stop_epoch,
                float steps_per_rev, float *rpm);
/* 动作真正发出成功之后再调用；发送失败不要调用，否则会误以为已经执行。 */
void motion_sent(Motion *m, int action, int16_t target);
#endif
