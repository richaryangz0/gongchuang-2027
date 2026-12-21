/* ============================================================================
 * wire —— 串口帧协议（纯逻辑，不碰硬件，可在电脑上测试）
 *
 * 干什么：定义 Pi↔F407 之间的字节帧格式，负责「发送前打包」「接收后拆包」。
 * 帧格式：AA 55 | TYPE(1) | LEN(1) | SEQ(2,小端) | PAYLOAD(LEN 字节) | CRC16(2)
 *   - 帧头 AA 55 用于同步；LEN 是 payload 长度（≤64）；CRC 覆盖 TYPE 到 payload；
 *   - 多字节字段（SEQ、payload 里的数值）一律小端。
 * 本文件全是纯函数：只做字节流↔结构体互转 + CRC 校验，不碰寄存器，主机可直接测。
 * ============================================================================
 */
#ifndef GC_WIRE_H
#define GC_WIRE_H
#include <stdint.h>
#include <stddef.h>
#define WIRE_MAX_PAYLOAD 64u   /* payload 最大长度 */
#define WIRE_MAX_FRAME 72u     /* 整帧最大长度 = 6 字节头 + 64 payload + 2 CRC */
/* 消息类型（TYPE 字段取值） */
#define MSG_CMD 0x01u          /* v1 运行指令（16B，本固件只接受 mode=0/flags=0 作撤销） */
#define MSG_CONTROL 0x10u      /* v2 控制：HELLO/ARM/DISARM/CLEAR */
#define MSG_STATUS 0x11u       /* v2 状态上报 */
#define MSG_SESSION_CMD 0x12u  /* v2 会话指令（token + 目标） */
#define MSG_IMU 0x13u          /* v2 IMU 采样 */
#define MSG_ENC 0x14u          /* v2 编码器原始采样（tot 累计 + Z 相计数，Pi 侧差分出增量） */
#define MSG_DISPLAY 0x15u      /* v2 屏幕显示（Pi→F407：task_code + picked + placed，F407 拼淘晶驰指令发 UART4） */
#define MSG_AXES_TARGET 0x16u  /* 仅虚拟端点启用。独立于 SESSION_CMD */
#define MSG_AXES_STATE  0x17u
#define MSG_WHEEL_FAULT 0x18u  /* 仅上报，底盘首次 CAN 异常 */
/* 一帧的语义表示：type=类型, len=payload 长度, seq=序号, data=payload */
typedef struct {
    uint8_t type, len;
    uint16_t seq;
    uint8_t data[64];
} WireFrame;
/* 接收解析器：bytes=待解析缓冲, used=已缓冲字节数, errors=解析错误计数 */
typedef struct {
    uint8_t bytes[72];
    uint8_t used;
    uint32_t errors;
} WireParser;
uint16_t wire_crc(const uint8_t *p, size_t n);           /* CRC16-CCITT-FALSE 校验 */
uint16_t wire_u16(const uint8_t *p);                     /* 从字节流读小端 16 位 */
uint32_t wire_u32(const uint8_t *p);                     /* 从字节流读小端 32 位 */
void wire_put16(uint8_t *p, uint16_t v);                 /* 往字节流写小端 16 位 */
void wire_put32(uint8_t *p, uint32_t v);                 /* 往字节流写小端 32 位 */
size_t wire_encode(uint8_t *out, const WireFrame *f);    /* 结构体→字节流，返回帧长，非法返回 0 */
int wire_feed(WireParser *p, uint8_t byte, WireFrame *out); /* 喂一字节→解析，出一帧返回 1 */
#endif
