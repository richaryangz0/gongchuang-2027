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

namespace motion {

constexpr uint8_t  FRAME_HEAD0   = 0xAA;
constexpr uint8_t  FRAME_HEAD1   = 0x55;
constexpr uint8_t  TYPE_CMD      = 0x01;   // v1 Pi→F407，100Hz（仿真冒烟保留）
constexpr uint8_t  TYPE_SENSOR   = 0x02;   // v1 F407→Pi，200Hz（仿真冒烟保留）
constexpr uint8_t  TYPE_DEBUG    = 0x03;   // 双向文本，可选

// ---- v2（F407 台架新 TYPE，Pi 真机唯一权威；与 docs/接口契约.md 一致）----
constexpr uint8_t  TYPE_CONTROL     = 0x10;   // Pi→F407 会话控制
constexpr uint8_t  TYPE_STATUS      = 0x11;   // F407→Pi 状态，目标 50Hz
constexpr uint8_t  TYPE_SESSION_CMD = 0x12;   // Pi→F407 会话内指令，100Hz
constexpr uint8_t  TYPE_IMU         = 0x13;   // F407→Pi 原始 IMU，200Hz
constexpr uint8_t  TYPE_ENCODER     = 0x14;   // F407→Pi 编码器原始采样，200Hz（#50）
constexpr uint8_t  TYPE_DISPLAY     = 0x15;   // Pi→F407 屏幕显示（task_code+picked+placed）

constexpr uint8_t  TYPE_AXES_TARGET = 0x16;
constexpr uint8_t  TYPE_AXES_STATE  = 0x17;
constexpr uint8_t  TYPE_WHEEL_FAULT = 0x18;  // 只读首错，不能用作停车回执
constexpr size_t   WHEEL_FAULT_PAYLOAD_LEN = 40;
constexpr uint8_t  CAP_AXES         = 0x08;
constexpr uint8_t  CAP_MOTION       = 0x04;
constexpr uint8_t  CAP_IMU          = 0x02;
constexpr size_t   AXES_TARGET_LEN  = 28;
constexpr size_t   AXES_STATE_LEN   = 38;

constexpr uint8_t  CTRL_HELLO   = 1;   // token 必须 0，设备返回新 token
constexpr uint8_t  CTRL_ARM     = 2;   // token 匹配
constexpr uint8_t  CTRL_DISARM  = 3;   // token 不检查
constexpr uint8_t  CTRL_CLEAR   = 4;   // token 必须 0 且当前 FAULT、live_faults=0

constexpr uint8_t  STATE_DISARMED = 0;
constexpr uint8_t  STATE_READY    = 1;
constexpr uint8_t  STATE_ARMED    = 2;
constexpr uint8_t  STATE_FAULT    = 3;

constexpr uint8_t  PROTO_V2_VERSION = 2;

constexpr size_t   PAYLOAD_MAX   = 64;
constexpr size_t   FRAME_MAX     = 2 + 1 + 1 + 2 + PAYLOAD_MAX + 2;   // 72
constexpr size_t   CMD_PAYLOAD_LEN  = 16;   // mode+flags+wheel[4]+servo[3]
constexpr size_t   SENSOR_PAYLOAD_LEN = 32; // ts+gyro[3]+accel[3]+mag[3]+wheel[4]+temp

constexpr size_t   CONTROL_PAYLOAD_LEN     = 8;    // op+version+reserved u16+token u32
constexpr size_t   SESSION_CMD_PAYLOAD_LEN = 20;   // token u32 + CMD16
constexpr size_t   STATUS_PAYLOAD_LEN      = 40;
constexpr size_t   IMU_PAYLOAD_LEN         = 20;   // ts+accel[3]+gyro[3]+temp+sample_seq
constexpr size_t   ENCODER_PAYLOAD_LEN     = 24;   // ts+tot×2+z×2+enc_seq+rsv
constexpr size_t   DISPLAY_PAYLOAD_LEN     = 20;   // task_code[16]+picked u16+placed u16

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
    // 是否已确认处在帧内（帧头已匹配、整帧还没凑齐）。extract() 会把帧头前的
    // 垃圾丢掉，只保留单个候选字节，所以这里判前两字节即可。帧内字节不能当
    // 诊断文本（Issue #94）。
    bool inFrame() const {
        return n_ >= 2 && buf_[0] == FRAME_HEAD0 && buf_[1] == FRAME_HEAD1;
    }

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

// ---- v2 CONTROL (0x10) ----
size_t packControl(const struct ControlMsg& c, uint8_t out[CONTROL_PAYLOAD_LEN]);
void   unpackControl(const uint8_t* p, struct ControlMsg& c);

// ---- v2 SESSION_CMD (0x12)：token + CMD16（CMD16 复用 v1 CMD 布局）----
size_t packSessionCmd(const struct SessionCmd& c, uint8_t out[SESSION_CMD_PAYLOAD_LEN]);
void   unpackSessionCmd(const uint8_t* p, struct SessionCmd& c);

// ---- v2 STATUS (0x11) ----
size_t packStatus(const struct StatusMsg& s, uint8_t out[STATUS_PAYLOAD_LEN]);
void   unpackStatus(const uint8_t* p, struct StatusMsg& s);

// ---- v2 IMU (0x13)：accel 在 gyro 之前（与 v1 SENSOR 顺序不同）----
size_t packImu(const struct ImuMsg& m, uint8_t out[IMU_PAYLOAD_LEN]);
void   unpackImu(const uint8_t* p, struct ImuMsg& m);

// ---- v2 ENCODER (0x14)：只接收精确 24B 且 reserved=0 的载荷 ----
bool unpackEncoder(const uint8_t* p, size_t len, struct EncoderMsg& m);

// ---- v2 DISPLAY (0x15)：Pi→F407 屏幕显示 ----
size_t packDisplay(const struct DisplayMsg& d, uint8_t out[DISPLAY_PAYLOAD_LEN]);
void   unpackDisplay(const uint8_t* p, struct DisplayMsg& d);

void packAxesTarget(const struct AxesTarget& t, uint8_t out[AXES_TARGET_LEN]);
bool unpackAxesState(const uint8_t* p, size_t len, struct AxesState& state);

} // namespace motion
