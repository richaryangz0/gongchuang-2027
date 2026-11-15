/* 手算金标准对拍靶：只打印数值，不做任何断言。
 *
 * 期望值由 l1_mutation.py 依据资料公式 PWM = 角度/180*1000 + 250 独立算出，
 * 不复用 servo.c 的任何逻辑，也不读它的返回值反推。
 */
#include "servo.h"

#include <stdio.h>

int main(void) {
    static const int angles[] = {0, 1, 45, 90, 180};
    unsigned i;
    for (i = 0; i < sizeof angles / sizeof angles[0]; i++) {
        printf("%d %u\n", angles[i], servo_pwm_from_angle(angles[i]));
    }
    printf("off %u\n", servo_pwm_off());
    return 0;
}
