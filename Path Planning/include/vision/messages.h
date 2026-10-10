#pragma once
// messages.h —— 节点间消息结构体（等价 ROS .msg）
// 字段与 docs/technical-route.md 的设计一一对应；所有时间统一 CLOCK_MONOTONIC 秒
// 注意：FrameMsg（含 cv::Mat）在 M2 接入 OpenCV 时加入本文件
#include <cstdint>

namespace vision {

// 串口上行 SENSOR 帧(0x02)解析后的镜像，字段与 technical-route.md §7.2 一一对应
// ts_us 为 F407 本地 µs 计时器（采样时刻），FusionNode 的 dt 必须用它差分，禁止用到达时间
struct SensorMsg {
    uint32_t seq;
    uint32_t ts_us;        // F407 本地 µs 时间戳
    int16_t  gyro[3];      // 陀螺仪原始角速度
    int16_t  accel[3];     // 加速度计原始值（仅异常/打滑检测，不积位置）
    int16_t  mag[3];       // 磁力计原始值（默认不启用，见决策 #8）
    int16_t  wheel[4];     // 实测四轮转速（轮序 FL/FR/RL/RR）
    int16_t  temp;         // 温度
};

// VisionNode 输出：物块检测结果（含单应性映射后的地面坐标）
struct DetectionMsg {
    uint32_t seq;
    double   t;
    bool     found;        // 本帧是否检测到物块
    float    u, v, r;      // 像素坐标与半径（调试/画图用）
    float    dx_mm, dy_mm; // 物块中心相对相机光轴落地点的地面偏移（对准用）
    float    dist_mm;      // 物块到相机的地面距离（规划用）
};

// FusionNode 输出：EKF 融合后的车身位姿
struct PoseMsg {
    uint32_t seq;
    double   t;
    float    x, y, theta;  // 世界系位姿，theta 弧度
    float    vx, vy, w;    // 车体系速度与角速度
};

// PlannerNode 输出 → 串口下行 CMD 帧(0x01)，字段与 technical-route.md §7.2 一一对应
struct CmdMsg {
    uint32_t seq;
    uint8_t  mode;             // 0x00急停 0x01全局导航 0x02视觉对准 0x03抓取
    uint8_t  flags;            // 预留
    int16_t  wheel[4];         // 四个麦轮步进电机目标速度（步/秒）
    uint16_t servo[3];         // 三个舵机角度，0.1° 为单位
};

} // namespace vision
