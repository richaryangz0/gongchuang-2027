#pragma once
// config.h —— 全项目共享常数（唯一权威，改这里别散落魔数）
// M1 用编译期常数即可；M2 起可逐步挪到 config/default.yaml
// ⚠️ 底盘几何/传感器量程当前是占位值，上车实测后回填（checklist C1/C2/B6）
#include <cstdint>

namespace vision {

// ---- 底盘几何（技术路线 §5.3）----
constexpr double WHEEL_RADIUS_M    = 0.03;    // 轮半径 r
constexpr double HALF_TRACK_M      = 0.075;   // 半轮距 lx
constexpr double HALF_WHEELBASE_M  = 0.10;    // 半轴距 ly
constexpr float  GEAR_RATIO        = 30.0f;   // 减速比（输出轴转 1 圈电机转 30 圈）
constexpr uint32_t STEPS_PER_REV   = 200;     // 整步/转（高速段不做细分）

// ---- 传感器原始值换算（按 MPU-6050 量程假设，F407 到货后核对）----
constexpr float GYRO_LSB_PER_RADPS = 65.5f;   // ±500°/s 量程
constexpr float ACCEL_LSB_PER_G    = 8192.0f; // ±4g 量程
constexpr float GRAVITY_MPS2       = 9.80665f;

// ---- 链路与频率 ----
constexpr int      SERIAL_BAUD     = 921600;  // v1/USART 参考；USB CDC（ttyACM）无波特率概念
constexpr uint32_t SENSOR_HZ       = 200;
constexpr uint32_t CMD_HZ          = 100;
constexpr uint32_t WATCHDOG_MS     = 200;     // 决策 #16（F407 侧 + Pi 侧新鲜度共用）

// ---- 规划限幅（防超调/防步进失步；对准段限速见 V_ALIGN_MAX，决策 #7）----
constexpr float V_MAX_MPS      = 0.30f;   // GLOBAL_NAV 最大车速
constexpr float V_ALIGN_MPS    = 0.05f;   // 视觉对准段限速
constexpr float W_MAX_RADPS    = 1.50f;   // 最大角速度
constexpr float MAX_WHEEL_STEPS = 8000.0f; // 单轮步进目标上限（步/秒）

} // namespace vision
