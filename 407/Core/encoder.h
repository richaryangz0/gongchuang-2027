#ifndef GC_ENCODER_H
#define GC_ENCODER_H
#include <stdint.h>
/* 独立里程计编码器计数换算（PD-1503-ENC，ABZ 增量，装在 58mm 从动全向轮轴，传动比 1:1）。
 *
 * 分辨率 1024 线（购买时 x1 口径）× A/B 正交四倍频 = 4096 counts/rev；
 * 每计数 π×58/4096 ≈ 44.48µm。分摊到整转换算，避免把 44.48 截断成 44 后累积漂移。
 *
 * 本模块只做纯算术：输入是定时器原始计数，输出有符号增量与累计里程，
 * 不碰寄存器、不假设 A/B 相序（符号由接线决定，标定前不写死正方向）。 */
#define ENCODER_PPR_X1 1024
#define ENCODER_COUNTS_PER_REV 4096
#define ENCODER_WHEEL_DIAM_MM 58
#define ENCODER_UM_PER_REV 182212 /* π×58mm 周长，单位 µm */

typedef struct {
    uint32_t mask;  /* 计数器位宽掩码：32 位定时器 0xFFFFFFFF，16 位 0xFFFF */
    uint32_t last;  /* 上次读到的原始计数（已按 mask 归一） */
    int32_t total;  /* 自 encoder_init 起的累计有符号计数，跨回绕连续 */
    uint8_t ready;
} Encoder;

void encoder_init(Encoder *e, uint32_t raw, uint32_t mask);  /* 用初始计数和位宽掩码初始化 */
int32_t encoder_update(Encoder *e, uint32_t raw);             /* 喂新计数，返回这一拍的有符号增量 */
int64_t encoder_distance_um(const Encoder *e);                /* 累计计数→换算成行驶距离（微米） */
#endif
