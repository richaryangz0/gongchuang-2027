#pragma once
// config.h —— 全项目共享常数（唯一权威，改这里别散落魔数）
// M1 用编译期常数即可；M2 起可逐步挪到 config/default.yaml
// ⚠️ 底盘几何/传感器量程当前是占位值，上车实测后回填（checklist C1/C2/B6）
#include <cstdint>

namespace motion {

// ---- 底盘几何（技术路线 §5.3）----
constexpr double WHEEL_RADIUS_M    = 0.04;    // 轮半径 r（主动麦轮 Φ80 mm；不是里程计从动轮 Φ58 mm）
constexpr double HALF_TRACK_M      = 0.075;   // 半轮距 lx
constexpr double HALF_WHEELBASE_M  = 0.10;    // 半轴距 ly
constexpr float  GEAR_RATIO        = 30.0f;   // 减速比（输出轴转 1 圈电机转 30 圈）
constexpr uint32_t STEPS_PER_REV   = 200;     // 整步/转（高速段不做细分）

// ---- 传感器原始值换算（MPU-6050 ±500°/s、±4g，见 docs/接口契约.md）----
// 65.5 是 LSB/(°/s)，不是 LSB/(rad/s)。1 rad/s = 57.2958°/s，故 rad 版要大 57.3 倍。
constexpr float GYRO_LSB_PER_DEGPS  = 65.5f;                       // ±500°/s 量程
constexpr float GYRO_LSB_PER_RADPS  = 65.5f * 57.29577951f;        // ≈3752.87 LSB/(rad/s)
constexpr float ACCEL_LSB_PER_G     = 8192.0f;                     // ±4g 量程
constexpr float GRAVITY_MPS2        = 9.80665f;
// 互补滤波的陀螺死区：0.5°/s。用物理单位写，避免再被 LSB 比例混淆；
// 覆盖 int16 量化与静止慢漂，超过它才信任陀螺、否则用轮速补角速度。
constexpr float GYRO_DEADZONE_RADPS = 0.5f * 0.01745329252f;       // ≈0.00873 rad/s

// ---- 链路与频率 ----
constexpr int      SERIAL_BAUD     = 921600;  // v1/USART 参考；USB CDC（ttyACM）无波特率概念
constexpr uint32_t SENSOR_HZ       = 200;
constexpr uint32_t CMD_HZ          = 100;
constexpr uint32_t WATCHDOG_MS     = 200;     // 决策 #16（F407 侧 + Pi 侧新鲜度共用）

// ---- 规划限幅（防超调/防步进失步；对准段限速见 V_ALIGN_MAX，决策 #7）----
constexpr float V_MAX_MPS      = 0.30f;   // GLOBAL_NAV 最大车速
constexpr float V_ALIGN_MPS    = 0.05f;   // 视觉对准段限速
constexpr float W_MAX_RADPS    = 1.50f;   // 最大角速度
// 单轮步进目标上限（步/秒）。必须与 407/Core/safety.h 的 CMD_LIMIT_STEPS_S 一致：
// F407 对超包络帧整帧拒绝，连续拒绝会走 200ms 超时锁 FAULT，而不是限幅。
// 3200 步/转、Φ80 mm 轮 → 12733 步/m，6400 步/s ≈ 0.50 m/s。
constexpr float MAX_WHEEL_STEPS = 6400.0f;

} // namespace motion
