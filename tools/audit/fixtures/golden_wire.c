/* 手算金标准对拍靶：只打印数值，不做断言，也不依赖 main 之外的模块。
 *
 * 期望值由 l1_mutation.py 依据接口契约独立算出（CRC-16/CCITT-FALSE 与帧布局），
 * 既不复用 wire.c 的字面常量，也不读它的返回值反推。
 */
#include "wire.h"

#include <stdio.h>

int main(void) {
    static const unsigned char check[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    WireFrame f;
    unsigned char out[WIRE_MAX_FRAME];
    size_t n, i;

    printf("crc %04X\n", (unsigned)wire_crc(check, sizeof check));

    f.type = MSG_CMD;
    f.len = 3;
    f.seq = 0x1234;
    f.data[0] = 0x01;
    f.data[1] = 0x00;
    f.data[2] = 0xff;
    n = wire_encode(out, &f);
    printf("len %u\n", (unsigned)n);
    printf("frame ");
    for (i = 0; i < n; i++)
        printf("%02X", (unsigned)out[i]);
    printf("\n");
    return 0;
}
