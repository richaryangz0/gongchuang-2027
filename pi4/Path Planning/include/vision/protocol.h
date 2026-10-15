#pragma once
// protocol.h —— 树莓派 ↔ F407 串口协议（与 docs/technical-route.md §7.2 一一对应）
//
// 帧格式（小端）:
//   | 0xAA 0x55 | TYPE(1) | LEN(1) | SEQ u16 | PAYLOAD(LEN) | CRC16 u16 |
//   CRC 覆盖 TYPE..PAYLOAD；CRC-16/CCITT-FALSE（init 0xFFFF, poly 0x1021）
//
// F407 侧的 C 实现必须与本文件逐字节一致；本文件是唯一权威定义
#include <cstddef>
#include <cstdint>

namespace vision {

constexpr uint8_t  FRAME_HEAD0   = 0xAA;
constexpr uint8_t  FRAME_HEAD1   = 0x55;
constexpr uint8_t  TYPE_CMD      = 0x01;   // Pi→F407，100Hz
constexpr uint8_t  TYPE_SENSOR   = 0x02;   // F407→Pi，200Hz
constexpr uint8_t  TYPE_DEBUG    = 0x03;   // 双向文本，可选

constexpr size_t   PAYLOAD_MAX   = 64;
constexpr size_t   FRAME_MAX     = 2 + 1 + 1 + 2 + PAYLOAD_MAX + 2;   // 72
constexpr size_t   CMD_PAYLOAD_LEN  = 16;   // mode+flags+wheel[4]+servo[3]
constexpr size_t   SENSOR_PAYLOAD_LEN = 32; // ts+gyro[3]+accel[3]+mag[3]+wheel[4]+temp

// ---- 字节序助手（显式小端，不依赖平台） ----
inline void putU16(uint8_t* p, uint16_t v) { p[0] = uint8_t(v & 0xFF); p[1] = uint8_t(v >> 8); }
inline void putU32(uint8_t* p, uint32_t v) { putU16(p, uint16_t(v & 0xFFFF)); putU16(p + 2, uint16_t(v >> 16)); }
inline void putI16(uint8_t* p, int16_t v)  { putU16(p, uint16_t(v)); }
inline uint16_t getU16(const uint8_t* p)   { return uint16_t(p[0] | (p[1] << 8)); }
inline uint32_t getU32(const uint8_t* p)   { return uint32_t(getU16(p)) | (uint32_t(getU16(p + 2)) << 16); }
inline int16_t  getI16(const uint8_t* p)   { return int16_t(getU16(p)); }

// ---- CRC-16/CCITT-FALSE（"123456789" → 0x29B1，测试用已知向量校验） ----
uint16_t crc16_ccitt(const uint8_t* data, size_t len);

// ---- 帧编码：写入 out，返回帧总长；payload 超长返回 0 ----
size_t buildFrame(uint8_t type, uint16_t seq,
                  const uint8_t* payload, size_t payload_len,
                  uint8_t* out);

// ---- 帧解码：流式解析（容忍粘包/断包/垃圾前缀；坏帧丢一个字节重同步并计数） ----
class FrameParser {
public:
    // 输入任意长度字节流；返回本次解析出的完整帧个数
    // 最近一帧存于 lastType / lastSeq / lastPayload / lastLen
    int feed(const uint8_t* data, size_t len);

    uint8_t  lastType = 0;
    uint16_t lastSeq  = 0;
    uint8_t  lastPayload[PAYLOAD_MAX] = {};
    size_t   lastLen  = 0;
    uint32_t crcErrors() const { return crc_errors_; }

private:
    void consume(size_t k);
    int  extract();

    uint8_t  buf_[512];
    size_t   n_ = 0;
    uint32_t crc_errors_ = 0;
};

// ---- CMD (0x01) 载荷 16B：mode u8 + flags u8 + wheel[4] i16 + servo[3] u16 ----
size_t packCmd(const struct CmdMsg& m, uint8_t out[CMD_PAYLOAD_LEN]);
void   unpackCmd(const uint8_t* p, struct CmdMsg& m);

// ---- SENSOR (0x02) 载荷 32B：ts u32 + gyro[3] + accel[3] + mag[3] + wheel[4] i16 + temp i16 ----
size_t packSensor(const struct SensorMsg& s, uint8_t out[SENSOR_PAYLOAD_LEN]);
void   unpackSensor(const uint8_t* p, struct SensorMsg& s);

} // namespace vision
