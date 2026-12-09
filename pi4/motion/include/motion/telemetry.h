#pragma once
// telemetry.h —— 调试遥测（决策 #27）：NDJSON 逐行 JSON 流
// M1 用文件落盘；M1.5c 起支持 TCP 推流（listenTcp，PC 上位机直连看实时图）：
// 文件与 TCP 两个汇可同时开也可只开其一，写行接口不变；比赛时整体不构造/不打开。
// 断链策略：对端断开/发送失败 → 丢弃该连接继续等 accept 重连，只影响调试不影响车端。
// 每行格式：{"type":"pose","t":...,"ts":...,"x":...,...}（字段全数值，无需转义）
// 行类型：map(底图点) / path(规划路径) / target(当前目标) / pose / cmd / sensor / event
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>

namespace motion {

class Telemetry {
public:
    Telemetry() = default;
    ~Telemetry() { close(); }
    Telemetry(const Telemetry&) = delete;
    Telemetry& operator=(const Telemetry&) = delete;

    bool open(const std::string& path);          // 文件汇；false = 打不开（允许无遥测继续跑）
    bool listenTcp(uint16_t port);               // TCP 汇（M1.5c）：后台 accept 线程，一次一个客户端
    void close();
    bool enabled() const { return any_sink_; }
    uint32_t lines() const { return lines_; }
    int  clients() const;                        // 当前 TCP 客户端数（0/1，调试观察用）

    void mapPoints(const float* xy, size_t n);   // 底图：关键点序列 [[x,y],...]
    void path(double t, const float* xy, size_t n);    // 规划路径（M1.5c）：航点序列 [[x,y],...]
    void target(double t, float x, float y, float th); // 当前目标航点（M1.5c）：换航点时发
    void pose(double t, double ts_sim, float x, float y, float th,
              float vx, float vy, float w);
    void truth(double t, float x, float y, float th);     // 真值轨迹（回放对齐用）
    void cmd(double t, uint8_t mode, const int16_t wheel[4]);
    void sensor(double t, const int16_t wheel_meas[4]);   // 低频采样，看轮速归零用
    void event(double t, const std::string& name);
    void eventAt(double t, const std::string& name, float x, float y);  // 带位置的事件点

private:
    void raw(const std::string& s, std::string* memo = nullptr);  // 已带 \n 的整行（文件+TCP 双汇，唯一写入口）
    void sendLocked(const char* s);              // 持锁发送到当前客户端（断链置 cli_fd_=-1）
    void acceptLoop();
    std::FILE* f_ = nullptr;
    int  srv_fd_ = -1;                           // TCP 监听 fd
    int  cli_fd_ = -1;                           // 当前客户端 fd（一次一个，新的顶掉旧的）
    std::string replay_map_, replay_path_, replay_target_;  // 最新状态行，新客户端接入时按序补发
    std::mutex tx_mu_;                           // 保护 f_/cli_fd_/replay_* 写入与 fd 交换
    std::thread acc_thr_;
    std::atomic<bool> acc_run_{false};
    std::atomic<bool> any_sink_{false};
    uint32_t lines_ = 0;
};

} // namespace motion
