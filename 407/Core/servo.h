#ifndef GC_SERVO_H
#define GC_SERVO_H
/* 舵机角度 -> PWM 计数换算（纯函数，主机可测）。
 *
 * 时基约定（与资料 2.1 舵机控制原理一致，board.c 按此配置 TIM8）：
 *   - PWM 周期 20ms（50Hz），计数时钟 500kHz，周期 = 10000 计数；
 *   - 高电平 0.5ms(=250 计数) 对应 0°，2.5ms(=1250 计数) 对满行程；
 *   - 目标计数值 = (角度 / 行程) * 1000 + 250，行程默认 180°
 *     （270° 舵机改 SERVO_ANGLE_RANGE）。
 *
 * 计数值 0 表示不输出脉冲（TIM 比较值 0 → 持续低电平，舵机脱力），
 * 用 servo_pwm_off() 获取，上电默认与急停都应是这个值。
 */

#define SERVO_PERIOD_COUNTS 10000u /* ARR+1，20ms @ 500kHz */
#define SERVO_MIN_COUNTS 250u      /* 0.5ms，0° */
#define SERVO_MAX_COUNTS 1250u     /* 2.5ms，满行程 */
#define SERVO_ANGLE_RANGE 180      /* 行程角度；270° 舵机改 270 */

/* 角度(度) -> 计数，输入按 [0, SERVO_ANGLE_RANGE] 截断。 */
unsigned servo_pwm_from_angle(int angle_deg);

/* 不输出脉冲（舵机脱力）。 */
unsigned servo_pwm_off(void);

#endif
