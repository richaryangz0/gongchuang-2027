#pragma once
// messages.h —— 节点间消息结构体（等价 ROS .msg）
// 字段与 docs/technical-route.md 的设计一一对应；所有时间统一 CLOCK_MONOTONIC 秒
// 注意：FrameMsg（含 cv::Mat）在 M2 接入 OpenCV 时加入本文件
#include <cstdint>

namespace motion {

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

// ---- v2 帧（F407 台架，docs/接口契约.md 是唯一权威）----

// IMU 帧(0x13) 载荷镜像：传感器寄存器原轴；无轮速、无磁力计
struct ImuMsg {
    uint32_t seq;         // 帧头 SEQ（丢帧检测用）
    uint32_t ts_us;       // F407 采样时刻 µs（轮询开始，非 DRDY 同步）
    int16_t  accel[3];    // accel/8192 → g（IMU660RA 配 ±4g，与旧 MPU6050 常量一致）
    int16_t  gyro[3];     // gyro/65.5 → °/s；gyro×π/(180×65.5) → rad/s（±500°/s）
    int16_t  temp;        // 仅诊断。MPU6050: temp/340 + 36.53；IMU660RA: temp/132.48 + 25
    uint16_t sample_seq;  // 成功新样本 +1；TX 忙丢遥测会跳号
};

// ENCODER 帧(0x14) 原始读数。不在串口层假定实物安装方向或轮径。
struct EncoderMsg {
    uint16_t seq;        // 帧头序号
    uint32_t ts_us;
    int32_t  tot[2];     // 累计计数（补码回绕）
    uint32_t z[2];       // Z 相脉冲总数
    uint16_t enc_seq;    // 采样序号
};

// STATUS 帧(0x11) 载荷镜像
struct StatusMsg {
    uint8_t  version;     // =2
    uint8_t  state;       // 0=DISARMED 1=READY 2=ARMED 3=FAULT
    uint16_t faults;      // timeout1、RX2、CAN4、platform8
    uint32_t token;       // 会话 token（无会话 0）
    uint32_t boot_id;     // 本次启动 RNG 值
    uint32_t age_us;      // 距最后合法 SESSION_CMD 的 us；无已接受序号时 FFFFFFFF
    uint16_t last_seq;    // 最后合法 SESSION_CMD 序号；无序号 0（非有效标志）
    uint8_t  capabilities;// BENCH1、IMU_VALID2、MOTION4、AXES8
    uint8_t  reserved;    // =0
    uint32_t rejected;    // 语义拒绝计数
    uint32_t rx_errors;   // CRC/坏长度/残帧计数
    uint32_t stop_epoch;  // 每次撤销/故障递增
    int16_t  wheel[4];    // 接受的目标等效步/s（非电机实际反馈）
};

// CONTROL 帧(0x10) 载荷
struct ControlMsg {
    uint8_t  op;          // 1=HELLO 2=ARM 3=DISARM 4=CLEAR
    uint8_t  version;     // =2
    uint16_t reserved;    // =0
    uint32_t token;       // HELLO/CLEAR 必须 0；ARM 必须匹配；DISARM 不检查
};

// SESSION_CMD 帧(0x12) 载荷 = token + CMD16（CMD16 复用 v1 CMD 16B 布局）
struct SessionCmd {
    uint32_t token;
    uint8_t  mode;        // 0=撤销/停止 1=目标
    uint8_t  flags;       // 必须 0
    int16_t  wheel[4];    // 四轮 i16 等效步/s，±6400 软件包络（2026-12-20 起）
    uint16_t servo[3];    // 必须全 0（保留，当前不执行）
};

// DISPLAY 帧(0x15) 载荷：Pi→F407 屏幕显示（show_stats 指令落地）
struct DisplayMsg {
    char     task_code[16];  // 任务码原文 ASCII，null 终止，未用字节填 0
    uint16_t picked;         // 正确抓取数（Pi 决策层统计，当前占位 0）
    uint16_t placed;         // 正确放置数
};

// 工程量按 1000 倍定点。顺序为云台、升降、伸缩、夹爪、后盘。
struct AxesTarget {
    uint32_t token, id;
    int32_t goal[5];
};

struct AxesState {
    uint32_t token, id, ts_us;
    int32_t position[5];
    uint8_t valid, homed, reached, lower, upper, fault;

    bool healthy(bool linear_only) const {
        const uint8_t required = linear_only ? 0x06 : 0x1f;
        return valid == required && homed == required && !fault &&
               !((reached | lower | upper) & ~required);
    }
};

} // namespace motion
