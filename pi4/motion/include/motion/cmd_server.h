#pragma once
// cmd_server.h —— 实机运动解算进程的指令服务（header-only，motion_main 与
// 回环测试 test_motion_cmd 共用；逻辑说明见 src/motion_main.cpp 文件头）
//
// 片 1（Issue #35，2026-12-09）：nav 指令位姿闭环——
//   nav → NavController 三段式（include/motion/nav_controller.h）→ 麦轮 IK →
//   步进换算 → SESSION_CMD mode=1 帧编码（仍不发送，无执行器纪律不变）。
//   位姿源 = 内置完美底盘模型（sim 模式，默认开）：把发出的车体系速度按
//   激光点杆臂口径积分回灌，闭环在纯软件内自洽——验证层级是"模型仿真"，
//   不是真机。真位姿源（F407 编码器/IMU 上报）待接口冻结后接（后续片）。
//   到位边沿回发 "arrived 1"；新 nav 重置为 "arrived 0"。
//
// 无执行器输出纪律：不连串口、不发送任何帧；帧只编码进内存缓冲供测试断言。
// 真串口链路待会话/安全验收后接 serial_node_v2（Issue #35 后续片）。
#include <motion/messages.h>
#include <motion/protocol.h>
#include <motion/kinematics.h>
#include <motion/nav_controller.h>
#include <motion/fusion_node.h>   // kLaserOffset（激光点杆臂，与 FusionNode 同口径）

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace motion {

// 控制周期：50Hz。决策层指令是低频事件，闭环 tick 无需 100Hz；
// 模型积分步长 20ms 对 0.3m/s 车速 = 6mm/步，到位阈值 5mm 量级下足够平滑。
constexpr int kNavTickMs = 20;

// 解析计数与最近一次状态（测试断言用）
struct CmdStats {
    std::atomic<int> nav{0};
    std::atomic<int> align{0};
    std::atomic<int> pick{0};
    std::atomic<int> place{0};
    std::atomic<int> showStats{0};
    std::atomic<int> badLines{0};
    std::atomic<int> encodedFrames{0};
    std::atomic<int> arrivedSent{0};   // 回发 "arrived 1" 的次数

    // 最近一次 nav 目标（世界系 m/rad）
    std::atomic<double> navX{0.0};
    std::atomic<double> navY{0.0};
    std::atomic<double> navTheta{0.0};
};

// SESSION_CMD v2 帧编码（调用方保证 wheel 已按 ±MAX_WHEEL_STEPS 限幅）。
// token=0 占位：真会话 token 待 CONTROL 握手接入（Issue #35 后续片）。
// 减速比用 GEAR_RATIO：与 v1 仿真链路（planner/sim_f407/fusion）同口径自洽；
// v2 帧到 PD42S1 的真实单位映射按接口契约"待冻结"，接入真串口前单独确认。
inline size_t encodeSessionFrame(uint16_t seq, uint8_t mode, const int16_t wheel[4],
                                 uint8_t* out) {
    SessionCmd c{};
    c.token = 0;
    c.mode = mode;
    c.flags = 0;
    for (int i = 0; i < 4; ++i) c.wheel[i] = wheel[i];
    for (int i = 0; i < 3; ++i) c.servo[i] = 0;   // v2 契约：必须全 0（当前不执行）
    uint8_t payload[SESSION_CMD_PAYLOAD_LEN];
    packSessionCmd(c, payload);
    return buildFrame(TYPE_SESSION_CMD, seq, payload, SESSION_CMD_PAYLOAD_LEN, out);
}

// 零速停止帧（mode=0，撤销/停止语义）——保留给"断线/急停"场景用
inline size_t encodeStopFrame(uint16_t seq, uint8_t* out) {
    const int16_t zero[4] = {0, 0, 0, 0};
    return encodeSessionFrame(seq, 0, zero, out);
}

class MotionMain {
public:
    explicit MotionMain(int port, NavPose init_pose = {}, bool sim_pose = true)
        : pose_(init_pose), simPose_(sim_pose) {
        listen_ = socket(AF_INET, SOCK_STREAM, 0);
        int one = 1;
        setsockopt(listen_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        addr.sin_port = htons(uint16_t(port));
        if (bind(listen_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 ||
            listen(listen_, 1) != 0) {
            std::perror("bind/listen");
            std::exit(1);
        }
        socklen_t len = sizeof(addr);
        getsockname(listen_, reinterpret_cast<sockaddr*>(&addr), &len);
        port_ = ntohs(addr.sin_port);
    }

    int port() const { return port_; }
    const CmdStats& stats() const { return stats_; }
    const std::vector<uint8_t>& lastFrame() const { return lastFrame_; }
    NavPose pose() const { return pose_; }                 // 当前仿真位姿
    NavController::Phase navPhase() const { return ctrl_.phase(); }

    void stop() { running_ = false; }

    // 阻塞主循环；seconds<=0 不限时。每轮 poll 连接 + 一个 50Hz 控制 tick。
    void run(double seconds) {
        const double deadline = seconds <= 0 ? 0.0 : nowSec() + seconds;
        lastTick_ = nowSec();
        while (running_) {
            if (deadline > 0 && nowSec() >= deadline) break;
            if (conn_ < 0) {
                acceptOnce();
            } else {
                pollConn();
            }
            controlTick();
        }
        if (conn_ >= 0) close(conn_);
        close(listen_);
    }

private:
    static double nowSec() {
        using namespace std::chrono;
        return duration_cast<duration<double>>(steady_clock::now().time_since_epoch()).count();
    }

    void acceptOnce() {
        fd_set rs;
        FD_ZERO(&rs);
        FD_SET(listen_, &rs);
        timeval tv{0, kNavTickMs * 1000};
        if (select(listen_ + 1, &rs, nullptr, nullptr, &tv) <= 0) return;
        sockaddr_in peer{};
        socklen_t plen = sizeof(peer);
        conn_ = accept(listen_, reinterpret_cast<sockaddr*>(&peer), &plen);
        if (conn_ < 0) return;
        int one = 1;
        setsockopt(conn_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        std::printf("[motion] 决策层已连接\n");
        sendLine("f407 DISARMED");   // 占位：待接真 407 STATUS 解析（后续片）
    }

    void pollConn() {
        fd_set rs;
        FD_ZERO(&rs);
        FD_SET(conn_, &rs);
        timeval tv{0, kNavTickMs * 1000};
        if (select(conn_ + 1, &rs, nullptr, nullptr, &tv) <= 0) return;
        uint8_t buf[512];
        ssize_t n = recv(conn_, buf, sizeof(buf), 0);
        if (n <= 0) {
            std::printf("[motion] 决策层断开，等待重连\n");
            close(conn_);
            conn_ = -1;
            return;
        }
        buf_.append(reinterpret_cast<char*>(buf), size_t(n));
        size_t pos;
        while ((pos = buf_.find('\n')) != std::string::npos) {
            std::string line = buf_.substr(0, pos);
            buf_.erase(0, pos + 1);
            handleLine(line);
        }
    }

    // ---------- 50Hz 控制 tick：闭环 → 麦轮 IK → v2 帧编码（不发送） ----------
    void controlTick() {
        const double now = nowSec();
        double dt = now - lastTick_;
        lastTick_ = now;
        if (dt <= 0 || dt > 0.5) dt = double(kNavTickMs) / 1000.0;   // 首帧/挂起兜底

        const BodyVel v = ctrl_.update(pose_, dt);
        if (ctrl_.phase() == NavController::Phase::Idle) return;   // 无目标不发帧

        // 车体系速度 → 四轮角速度 → 步进目标（限幅 ±MAX_WHEEL_STEPS，与 F407 包络一致）
        const WheelSpeeds ws = mecanumIK(v, MecanumParams{
            float(HALF_TRACK_M), float(HALF_WHEELBASE_M), float(WHEEL_RADIUS_M)});
        int16_t steps[4];
        const float raw[4] = {ws.fl, ws.fr, ws.rl, ws.rr};
        for (int i = 0; i < 4; ++i)
            steps[i] = int16_t(std::clamp(
                wheelToSteps(raw[i], GEAR_RATIO, STEPS_PER_REV),
                -MAX_WHEEL_STEPS, MAX_WHEEL_STEPS));

        // v2 帧编码入缓冲（不发送——无执行器输出纪律）
        uint8_t frame[FRAME_MAX];
        const size_t n = encodeSessionFrame(
            uint16_t(stats_.encodedFrames.load() + 1), 1, steps, frame);
        if (n > 0) {
            lastFrame_.assign(frame, frame + n);
            stats_.encodedFrames.fetch_add(1);
        }

        // 完美底盘模型（sim 模式）：车中心速度 → 激光点位姿积分。
        // 车体系激光点速度 = (vx, vy + kLaserOffset·ω)（fusion_node.h 口径），
        // 经 R(θ) 旋转到世界系累加；θ 直接积分。
        if (simPose_) {
            const double c = std::cos(double(pose_.theta));
            const double s = std::sin(double(pose_.theta));
            const double vlx = double(v.vx);
            const double vly = double(v.vy) + double(kLaserOffset) * double(v.w);
            pose_.x += float((c * vlx - s * vly) * dt);
            pose_.y += float((s * vlx + c * vly) * dt);
            pose_.theta = angleWrap(pose_.theta + float(v.w * dt));
        }

        // 到位边沿：一次目标只发一次 arrived 1（决策层 main.py 消费该边沿）
        if (ctrl_.arrived() && !arrivedSent_) {
            arrivedSent_ = true;
            stats_.arrivedSent.fetch_add(1);
            std::printf("[motion] nav 到位 (%.3f, %.3f, %.3f) → arrived 1\n",
                        pose_.x, pose_.y, pose_.theta);
            sendLine("arrived 1");
        }
    }

    // ---------- 指令行解析（唯一格式定义：pi4/decision/commands.py fmt_cmd）----------
    void handleLine(const std::string& line) {
        double t = 0, a = 0, b = 0, c = 0;
        // nav <t> <x> <y> <theta>
        if (std::sscanf(line.c_str(), "nav %lf %lf %lf %lf", &t, &a, &b, &c) == 4) {
            stats_.nav.fetch_add(1);
            stats_.navX.store(a);
            stats_.navY.store(b);
            stats_.navTheta.store(c);
            std::printf("[motion] nav: 目标(%.3f, %.3f, %.3f)\n", a, b, c);
            ctrl_.setTarget(float(a), float(b), float(c));
            arrivedSent_ = false;        // 新目标重置到位边沿
            sendLine("arrived 0");       // 决策层语义：发 nav 后清 arrived，等 1
            return;
        }
        // align <t> <du> <dv>
        if (std::sscanf(line.c_str(), "align %lf %lf %lf", &t, &a, &b) == 3) {
            stats_.align.fetch_add(1);
            std::printf("[motion] align: du=%.2f dv=%.2f（伺服外环待实现，后续片）\n", a, b);
            return;
        }
        // pick <t> <target>
        char target[64] = {};
        if (std::sscanf(line.c_str(), "pick %lf %63s", &t, target) == 2) {
            stats_.pick.fetch_add(1);
            std::printf("[motion] pick: target=%s（抓取动作序列待实现，后续片）\n", target);
            return;
        }
        // place <t> <station> <ring>
        char station[16] = {};
        if (std::sscanf(line.c_str(), "place %lf %15s %lf", &t, station, &a) == 3) {
            stats_.place.fetch_add(1);
            std::printf("[motion] place: station=%s ring=%.0f（放置动作待实现，后续片）\n",
                        station, a);
            return;
        }
        // show_stats <t> <task_code> <picked> <placed>
        char code[64] = {};
        int picked = 0, placed = 0;
        if (std::sscanf(line.c_str(), "show_stats %lf %63s %d %d",
                        &t, code, &picked, &placed) == 4) {
            stats_.showStats.fetch_add(1);
            std::printf("[motion] show_stats: %s 抓%d 放%d\n", code, picked, placed);
            // 编码 DISPLAY 帧——只入缓冲不发送（与 nav 零速帧同纪律，真串口待接）
            DisplayMsg d{};
            std::memset(d.task_code, 0, sizeof(d.task_code));
            std::strncpy(d.task_code, code, sizeof(d.task_code) - 1);
            d.picked = uint16_t(picked);
            d.placed = uint16_t(placed);
            uint8_t payload[DISPLAY_PAYLOAD_LEN];
            packDisplay(d, payload);
            uint8_t frame[FRAME_MAX];
            size_t n = buildFrame(TYPE_DISPLAY, uint16_t(stats_.encodedFrames.load() + 1),
                                 payload, DISPLAY_PAYLOAD_LEN, frame);
            if (n > 0) {
                lastFrame_.assign(frame, frame + n);
                stats_.encodedFrames.fetch_add(1);
                std::printf("[motion] 已编码 DISPLAY 帧 %zu B（不发送）\n", n);
            }
            return;
        }
        stats_.badLines.fetch_add(1);
        std::printf("[motion] 未知/坏指令行，忽略: %s\n", line.c_str());
    }

    void sendLine(const std::string& line) {
        if (conn_ < 0) return;
        std::string out = line + "\n";
        ssize_t n = send(conn_, out.data(), out.size(), 0);
        (void)n;
    }

    int listen_ = -1;
    int conn_ = -1;
    int port_ = 0;
    std::string buf_;
    std::vector<uint8_t> lastFrame_;
    CmdStats stats_;
    std::atomic<bool> running_{true};

    // nav 闭环状态
    NavController ctrl_{};
    NavPose pose_{};            // 仿真位姿（激光点口径）
    bool simPose_ = true;       // --no-sim 关闭：位姿恒定，arrived 永不触发
    bool arrivedSent_ = false;
    double lastTick_ = 0;
};

} // namespace motion
