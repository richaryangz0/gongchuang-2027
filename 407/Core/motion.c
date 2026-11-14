#include "motion.h"

void motion_init(Motion *m, uint32_t stop_epoch) {
    m->sent = 0;
    m->epoch = stop_epoch;
    m->rejects = 0;
    m->stopped = 0;
    m->unsupported = 0;
}

int motion_step(Motion *m, int armed, const int16_t wheel[4], uint32_t stop_epoch,
                float steps_per_rev, float *rpm) {
    int16_t target;
    float v;
    /* 停车条件优先于一切：未使能、或换了会话（stop_epoch 变化）都不允许发速度。 */
    if (!armed || stop_epoch != m->epoch) {
        m->epoch = stop_epoch;
        m->unsupported = 0; /* 新会话重新判断，不把上一轮的多轴指令带过来 */
        return m->stopped ? MOTION_NONE : MOTION_BRAKE;
    }
    if (m->unsupported)
        return MOTION_NONE;
    /* 单轴固件：其它轴非零说明上层发的是四轮指令，本机没有能力执行，
     * 保持停车而不是只执行其中一根——否则场上会变成"半辆车在动"。 */
    if (wheel[1] || wheel[2] || wheel[3]) {
        ++m->rejects;
        m->unsupported = 1;
        return m->stopped ? MOTION_NONE : MOTION_BRAKE;
    }
    target = wheel[MOTION_AXIS];
    if (!target)
        return m->stopped ? MOTION_NONE : MOTION_BRAKE;
    if (target == m->sent && !m->stopped)
        return MOTION_NONE; /* 目标没变，不重复占总线 */
    if (!(steps_per_rev > 0.0f)) {
        ++m->rejects; /* 换算没标定，不允许猜一个转速出来 */
        return m->stopped ? MOTION_NONE : MOTION_BRAKE;
    }
    v = (float)target * 60.0f / steps_per_rev;
    /* F1 拒绝 0 与过小幅值；|rpm|<0.1 的目标按"太小，不执行"处理，不塞给驱动器。 */
    if (!(v >= 0.1f || v <= -0.1f)) {
        ++m->rejects;
        return m->stopped ? MOTION_NONE : MOTION_BRAKE;
    }
    *rpm = v;
    return MOTION_SPEED;
}

void motion_sent(Motion *m, int action, int16_t target) {
    if (action == MOTION_BRAKE) {
        m->stopped = 1;
        m->sent = 0;
    } else if (action == MOTION_SPEED) {
        m->sent = target;
        m->stopped = 0;
    }
}
