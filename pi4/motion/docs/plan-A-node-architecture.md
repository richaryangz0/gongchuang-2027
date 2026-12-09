# 决策一方案 A 详解：不用 ROS 的 C++ "节点"架构

> 2026-10-15 审查：本文保留原讨论/教学/测试记录；当前路线与实现状态以[项目技术基线](../../../docs/当前技术基线.md)为准。历史“定稿/已完成/实测”只对当时版本和验证环境成立。

> **2026-12-07 基线变更（后补）**：系统已统一 **Ubuntu 24.04**（GCC 13 / Python 3.12 / OpenCV 4.6），开发机与目标机同版本。本文正文里的 `22.04`、`OpenCV 4.5.4`、`Python 3.10` 属当时的记录，按历史保留，不再作为现行要求；现行口径见[当前技术基线](../../../docs/当前技术基线.md)。

> 适用项目：树莓派 5 (Ubuntu 22.04) 上层算法 —— 视觉识别 + 传感器融合 + 路径规划 + 串口下发
> 读者假设：熟悉 ROS 的节点/话题模型，不需要预先懂多线程

---

## 0. 一句话概括

**ROS 的"节点"我们照搬，"话题"换成进程内的一个队列，全部塞进同一个程序里。**
每个"节点"= 一个 C++ 类 + 一个专属线程；"话题"= 一个只保留最新消息的信箱；
连线在 `main.cpp` 里写死，没有 roscore、没有 DDS、没有序列化。

```
ROS2 世界:   node1 --DDS序列化--> 网络回环 --> 反序列化 --> node2     (约 50~200 µs/条)
方案A 世界:  node1 --内存拷贝--> node2                                (约 1 µs/条, 零依赖)
```

---

## 1. ROS 概念对照表

| ROS 里你熟悉的 | 方案 A 里的对应物 | 说明 |
|---|---|---|
| 节点 (Node) | 一个 C++ 类 + 一个专属线程 | 类构造时拿到自己需要的"话题"（信箱引用） |
| 话题 (Topic) | `Mailbox<T>` 模板类（单槽信箱） | 相当于 `depth=1, best_effort` 的 QoS：永远只传最新值 |
| 消息 (msg) | 普通 C++ 结构体 (POD) | 字段随便定，编译期检查，不需要 `.msg` 文件 |
| publish() | `mailbox.publish(msg)` | 一次内存赋值 |
| subscribe + callback | 线程循环里 `mailbox.consume(msg, last_seq, timeout)` | 拿到新数据就返回 true |
| Executor / spin() | 每个节点线程里的 `while(running_) step();` | 没有回调队列那套抽象，就是死循环 |
| 参数服务器 | 启动时加载的 YAML → 一个 `Config` 结构体 | 全节点共享 const 引用 |
| roscore / DDS 发现机制 | 不需要 | 连线在 `main.cpp` 里编译期写死 |
| rosbag | 可选的 LoggerNode | 订阅各信箱，把数据落盘成二进制，离线用 Python 画图 |
| 里程计/TF | FusionNode 输出的 `PoseMsg` | 就是同一个东西，只是名字朴素了点 |

**关键认知**：ROS 话题里你几乎总是设 `queue_size=1`（只要最新数据，旧的扔掉）。
方案 A 的 `Mailbox` 就是把这件事做成唯一选项——对实时控制来说，旧数据本来就没有价值。

---

## 2. 本项目的节点划分与数据流

每个节点 = 一个类 + 一个线程。共 5 个核心节点 + 1 个可选：

```
                    [USB相机]                [串口 /dev/ttyACM0]
                       |                       ↑下行(CmdMsg)  ↓上行(ImuMsg/WheelMsg)
                 ┌─────▼─────┐          ┌──────┴──────┐
   30fps        │ CameraNode │          │ SerialNode  │
   FrameMsg     └─────┬─────┘          └──────┬──────┘
            ┌──────────▼──────────┐            │
            │     VisionNode      │    200Hz   │ SensorMsg(同帧:IMU原始+四轮转速+F407µs时间戳)
            │ 映射(像素→地面mm)   │            ▼
            └──────────┬──────────┐    ┌────────────┐
                30Hz   │Detection │    │ FusionNode │  EKF融合
                       ▼          │    │ (位姿解算) │
                 ┌──────────────────────────┐ └─────┬──────┘
                 │        PlannerNode       │ 200Hz │
                 │  状态机 + 位置环PID       │◄──────┘
                 │  + 麦轮逆运动学           │ 100Hz
                 └────────────┬─────────────┘
                              ▼ CmdMsg (四轮速度 + 三舵机角度)
                        [SerialNode → F407]
```

| 节点 | 频率 | 输入 | 输出 | 职责 |
|---|---|---|---|---|
| CameraNode | 30 fps | 相机设备 | FrameMsg | 抓帧，打时间戳和序号 |
| VisionNode | 事件驱动(有新帧才跑) | FrameMsg | DetectionMsg | 检测圆形物块中心像素坐标 → 单应性映射成地面坐标偏移 |
| SerialNode | 收 200Hz / 发 100Hz | 串口 | ImuMsg, WheelMsg ↓ CmdMsg | 帧协议收发、CRC 校验、序号检查 |
| FusionNode | 200 Hz | ImuMsg + WheelMsg | PoseMsg | EKF 融合 IMU 与轮式里程计 → 车身位姿 (x, y, θ) 与速度 |
| PlannerNode | 100 Hz | DetectionMsg + PoseMsg | CmdMsg | 任务状态机(导航→对准→抓取) + 位置环 PID + 麦轮逆解 |
| LoggerNode(可选) | 跟随各信箱 | 全部 | 磁盘文件 | 调试回放 |

### 消息结构体定义（示例，字段以后按实际调整）

```cpp
// 所有结构体保持简单固定字段；带 seq 和时间戳方便对齐与查丢包
struct FrameMsg {
    uint32_t seq;
    double   t;        // 系统单调时钟秒
    cv::Mat  img;      // Mat 是引用计数浅拷贝，传它很便宜
};

struct DetectionMsg {
    uint32_t seq;
    double   t;
    bool     found;        // 本帧是否检测到物块
    float    u, v, r;      // 像素坐标与半径（调试/画图用）
    float    dx_mm, dy_mm; // 物块中心相对相机光轴的地面偏移（对准用）
    float    dist_mm;      // 物块到相机的地面距离（规划用）
};

struct PoseMsg {
    uint32_t seq;
    double   t;
    float    x, y, theta;      // 融合后的车身位姿
    float    vx, vy, w;        // 车身速度、角速度
};

struct CmdMsg {
    uint32_t seq;
    uint8_t  mode;             // 0停止 1全局导航 2视觉对准 3抓取
    int16_t  wheel[4];         // 四个麦轮步进电机目标速度（步/秒）
    uint16_t servo[3];         // 三个舵机角度，0.1° 为单位
};
```

---

## 3. 核心原语 1：Mailbox（最新值信箱，代替话题）

```cpp
// mailbox.h —— 相当于 ROS 的 depth=1 best_effort 话题
// 语义：随时可写；读方只关心"有没有比我上次拿的更新"的数据
#include <mutex>
#include <condition_variable>
#include <chrono>

template <typename T>
class Mailbox {
public:
    void publish(const T& v) {
        {
            std::lock_guard<std::mutex> lk(m_);
            slot_ = v;
            ++seq_;                 // 序号自增 = "有新货"
        }
        cv_.notify_all();
    }

    // last_seq 由读方持有：第一次用 0（0 表示"从没拿过，愿意等第一条"）
    // timeout: -1 = 无限等新数据；0 = 不等直接看一眼；>0 = 最多等这么久
    // 返回 false = 超时没等到新数据（out 内容无意义）
    bool consume(T& out, uint32_t& last_seq,
                 std::chrono::milliseconds timeout = std::chrono::milliseconds{-1}) {
        std::unique_lock<std::mutex> lk(m_);
        auto has_new = [&] { return seq_ != last_seq; };
        if (timeout.count() < 0) {
            cv_.wait(lk, has_new);
        } else if (!cv_.wait_for(lk, timeout, has_new)) {
            return false;
        }
        out      = slot_;
        last_seq = seq_;
        return true;
    }

private:
    std::mutex              m_;
    std::condition_variable cv_;
    T        slot_{};
    uint32_t seq_ = 0;
};
```

**为什么用 mutex 而不是更炫的无锁写法？**
30~100 Hz 的数据量下，一次加锁约 100 ns，condition_variable 唤醒约 5~50 µs——
在你的总延迟预算（相机一帧就 33 ms）里是**九牛一毛**。
先保证正确、可读、好调试；哪天 profiling 真的证明这里卡脖子（几乎不可能），
再换无锁版本，接口一个字都不用改。这是工程上的正确顺序。

> 进阶备选（现在不用）：SPSC 无锁环形缓冲。适用于"每条都必须处理"的流（如日志落盘），
> 控制数据流用不上，附录 A 给了实现备用。

---

## 4. 核心原语 2：Node 基类（代替 ROS Node + Executor）

```cpp
// node.h
#include <thread>
#include <atomic>

class NodeBase {
public:
    void start() {
        running_ = true;
        th_ = std::thread([this] { while (running_) step(); });
    }
    void stop() {
        running_ = false;
        if (th_.joinable()) th_.join();
    }
    virtual ~NodeBase() { stop(); }

protected:
    virtual void step() = 0;          // 子类实现一个循环周期
    std::atomic<bool> running_{false};
    std::thread       th_;
};
```

子类长这样（以 VisionNode 为例）：

```cpp
class VisionNode : public NodeBase {
public:
    VisionNode(const Config& cfg,
               Mailbox<FrameMsg>&     in_frame,      // 订阅"图像"话题
               Mailbox<DetectionMsg>& out_detect)    // 发布"检测结果"话题
        : cfg_(cfg), in_(in_frame), out_(out_detect) {}

protected:
    void step() override {
        FrameMsg f;
        // 带超时等待新帧：没帧就睡着不占 CPU；
        // 超时返回是为了让外层 while 能回头检查 running_，保证 stop() 能退出
        if (!in_.consume(f, last_seq_, std::chrono::milliseconds{100})) return;

        DetectionMsg d;
        d.seq = f.seq;  d.t = f.t;
        detectBlock(f.img, d);        // OpenCV: 阈值/轮廓圆度/Hough → (u, v, r)
        if (d.found) {
            mapToGround(d);           // 单应性矩阵: (u,v) → (dx_mm, dy_mm)
        }
        out_.publish(d);
    }

private:
    const Config&          cfg_;
    Mailbox<FrameMsg>&     in_;
    Mailbox<DetectionMsg>& out_;
    uint32_t               last_seq_ = 0;
};
```

对比一下你熟悉的 ROS2 写法，语义一模一样：

```cpp
// ROS2 版本                                  // 方案A版本
rclcpp::Subscription<FrameMsg>::SharedPtr    FrameMsg f;
sub_ = create_subscription<FrameMsg>(         if (in_.consume(f, last_seq_)) {
    "frame", 1,                                  /* 处理 */
    [this](FrameMsg f) { /* 处理 */          }
});
```

---

## 5. main.cpp = "编译期连线"（代替 launch 文件 + DDS 发现）

```cpp
#include "mailbox.h"
#include "nodes.h"

int main() {
    Config cfg = loadYaml("config.yaml");

    // 所有"话题"在这里声明——整张数据流图一目了然
    Mailbox<FrameMsg>     mb_frame;
    Mailbox<DetectionMsg> mb_detect;
    Mailbox<PoseMsg>      mb_pose;
    Mailbox<CmdMsg>       mb_cmd;
    Mailbox<SensorMsg>    mb_sensor;   // SerialNode 发布（协议 0x02 帧的解析结果，IMU+轮速同帧）

    CameraNode  camera (cfg, mb_frame);
    VisionNode  vision (cfg, mb_frame, mb_detect);
    SerialNode  serial (cfg, mb_cmd, mb_sensor);
    FusionNode  fusion (cfg, mb_sensor, mb_pose);
    PlannerNode planner(cfg, mb_detect, mb_pose, mb_cmd);

    camera.start(); vision.start(); serial.start(); fusion.start(); planner.start();

    waitCtrlC();          // Ctrl+C 或 systemd 停止信号
    camera.stop(); vision.stop(); serial.stop(); fusion.stop(); planner.stop();
}
```

没有 master，没有启动发现，谁连谁一眼看完。
**改数据流 = 改这几行；加节点 = 写一个类 + 在这里加两行。**

---

## 6. 性能预算（用数据说明"怎么快怎么来"已经满足）

| 环节 | 延迟 | 说明 |
|---|---|---|
| 相机曝光→出帧 | 15~35 ms | 硬件决定，是**全链路大头** |
| VisionNode 检测 720p | 5~15 ms | Pi 5 上阈值+轮廓足够快；比 Hough 便宜 |
| Mailbox 传递 | < 1 µs | 一次互斥锁 + 浅拷贝 |
| Planner 100Hz 取数等待 | 0~10 ms | 平均 5 ms |
| 串口 100Hz 下发 | 10 ms 周期 | 一帧 CmdMsg ~30 字节，任何波特率都秒到 |
| **端到端（物块动→轮子反应）** | **~40~70 ms** | **瓶颈 95% 在相机，不在通信** |

工程结论：通信层已经不是瓶颈，**把精力花在相机选型（曝光时间短的）和对准段降速（≤50 mm/s 慢速微调防超调）上，收益比换任何通信方案都大一个数量级**。

内存开销对比：方案 A 整个程序约 30~60 MB；ROS2 空跑就要 200~400 MB。
Pi 5 建议 4GB/8GB 内存，省下的都是给 OpenCV 的。

---

## 7. 没有 ROS，怎么调试？（你真正会想念的东西）

| 你在 ROS 里用的 | 这里的替代 | 说明 |
|---|---|---|
| `ros2 topic echo` | 每个 Mailbox 可选挂一个 `debug_print` 开关 | 或 LoggerNode 统一打印 |
| rqt_graph | 就在 main.cpp 里，5 行 | 没有比这更直观的"图" |
| rosbag + 离线画图 | LoggerNode 落盘二进制 → Python 脚本离线画曲线 | Python 只出现在离线分析，不进实时链路 |
| rviz 看视觉结果 | 开发时 `cv::imshow`；无桌面时用一个 20 行的 MJPEG HTTP 小线程，浏览器看 | 可选 |
| 单元测试 | **模块化的最大红利**：PID、麦轮逆解、EKF、单应性映射都是"结构体进结构体出"的纯函数，直接上 GoogleTest，不需要硬件 | |
| 仿真联调 | SerialNode 后面接一个"假 F407"模拟器（回读指令、模拟里程计上传），**在 24.04 x86 机上就能把全链路跑通**，上树莓派只是换个编译目标 | |

最后一条是决策二的另一半：同一份代码在 24.04 x86（连模拟器）和 22.04 aarch64（连真 F407）都能编译运行，移植 = `git clone && cmake && make`。

---

## 8. Python + C++ "联合编译"问题（你现在唯一犹豫的点）

明确建议，按优先级：

1. **实时链路 100% C++**（相机→视觉→融合→规划→串口）。
   原因：a) Python 在 22.04 是 3.10、24.04 是 3.12，解释器和 numpy/OpenCV 绑定都要两套，正是移植坑源；b) GIL 会让 30 Hz 图像处理抖动直接打进控制周期。
2. **Python 只做三件事，全部离线/旁路**：标定脚本（算单应性矩阵）、数据回放画图、一次性实验。
   这些脚本就算写得不兼容，也只会影响你自己的分析，不会让机器人趴窝。
3. 如果确实想要 Python 写在线视觉原型：用 **pybind11** 把 C++ 节点包成 Python 模块，在 Pi 上本地编译毫无障碍（pip install pybind11 即可）。
   但仅限桌面调试期用，**上车版本一律纯 C++**。

这条纪律同时回答了移植问题：纯 C++17 + CMake 的代码，
在 24.04 x86 和 22.04 aarch64 上的唯一差异就是编译器版本（GCC 13 vs 11），而我们只写两者都支持的标准 C++17，不碰任何一方的"新玩具"。

---

## 9. 可移植性纪律清单（建议贴在仓库 README 顶部）

- [ ] C++17，CMake 最低 3.16（22.04 自带 3.22）
- [ ] OpenCV 只用 4.5.4（Ubuntu 22.04 apt 版本）就有的 API；24.04 的 4.6.0 向下兼容没问题
- [ ] 不引 Python 进实时链路；第三方库一律用 apt 版本，不自己编
- [ ] 每个节点一个头文件 + 源文件，节点间只通过 Mailbox 和消息结构体，**不共享可写状态**
- [ ] 节点内一切阻塞等待必须带超时（否则 `stop()` 会卡死在 join 上，Ctrl+C 退不出来）
- [ ] 热路径（VisionNode/PlannerNode 循环内）零动态内存分配（cv::Mat 复用 `create()`）
- [ ] 每周在 x86 机上对模拟器全链路冒烟一次，移植问题当场暴露

---

## 附录 A：SPSC 无锁环形缓冲（备用，现阶段不接线）

```cpp
// 适用场景：每条消息都不能丢的流（如日志）。控制数据请用 Mailbox。
// N 必须是 2 的幂；单生产者单消费者，多核安全
#include <array>
#include <atomic>
#include <cstddef>

template <typename T, size_t N>
class SpscRing {
    static_assert((N & (N - 1)) == 0, "N must be power of 2");
public:
    bool push(const T& v) {                      // 生产者线程调用
        size_t h = head_.load(std::memory_order_relaxed);
        size_t t = tail_.load(std::memory_order_acquire);
        if (h - t == N) return false;            // 满：调用方决定重试或放弃
        buf_[h & (N - 1)] = v;
        head_.store(h + 1, std::memory_order_release);
        return true;
    }
    bool pop(T& out) {                           // 消费者线程调用
        size_t t = tail_.load(std::memory_order_relaxed);
        size_t h = head_.load(std::memory_order_acquire);
        if (t == h) return false;                // 空
        out = buf_[t & (N - 1)];
        tail_.store(t + 1, std::memory_order_release);
        return true;
    }
private:
    std::array<T, N> buf_{};
    alignas(64) std::atomic<size_t> head_{0};    // 只被生产者写
    alignas(64) std::atomic<size_t> tail_{0};    // 只被消费者写
};
```

## 附录 B：可运行的最小示例（单文件，编译验证整条链路）

把下面存成 `demo.cpp`，树莓派上 `g++ -std=c++17 -O2 demo.cpp -pthread -o demo && ./demo`：

```cpp
#include <chrono>
#include <cstdio>
#include <thread>
#include "mailbox.h"   // 第 3 节的代码

struct Msg { uint32_t seq; float value; };

int main() {
    Mailbox<Msg> mb;
    uint32_t last = 0;

    std::thread producer([&] {              // 这就是"发布者节点"
        for (uint32_t i = 1; i <= 5; ++i) {
            mb.publish({i, i * 1.5f});
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    });
    std::thread consumer([&] {              // 这就是"订阅者节点"
        Msg m;
        while (mb.consume(m, last, std::chrono::milliseconds{1000}))
            printf("收到: seq=%u value=%.1f\n", m.seq, m.value);
        printf("1秒没新数据，退出\n");
    });

    producer.join(); consumer.join();
}
```

预期输出：`收到: seq=1 value=1.5` … `收到: seq=5 value=7.5`，然后 1 秒后退出。
**这个 20 行的程序就是你整套架构的原子**——剩下全部节点都是它的复制粘贴换内容。
