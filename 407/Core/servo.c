#include "servo.h"

/* 资料公式：目标PWM = (角度/行程)*1000 + 250，行程 = SERVO_ANGLE_RANGE(270°)。
 * 计数时钟 500kHz（每计数 2µs）：250 计数=0.5ms，1250 计数=2.5ms。
 * 纯整数运算，避免引入浮点。 */
unsigned servo_pwm_from_angle(int angle_deg) {
    long counts;
    if (angle_deg <= 0)
        return SERVO_MIN_COUNTS;
    if (angle_deg >= SERVO_ANGLE_RANGE)
        return SERVO_MAX_COUNTS;
    counts = SERVO_MIN_COUNTS +
             ((long)angle_deg * (long)(SERVO_MAX_COUNTS - SERVO_MIN_COUNTS)) / SERVO_ANGLE_RANGE;
    if (counts < (long)SERVO_MIN_COUNTS)
        counts = SERVO_MIN_COUNTS;
    if (counts > (long)SERVO_MAX_COUNTS)
        counts = SERVO_MAX_COUNTS;
    return (unsigned)counts;
}

unsigned servo_pwm_off(void) {
    return 0u;
}
