#pragma once
#include <motion/serial_node_v2.h>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <sstream>

namespace motion {

// C++ 进程只转送当前会话的目标和反馈。串口由 SerialNodeV2 独占。
class AxesBridge {
    AxesTarget last{};
    uint32_t stamp = 0;
    bool sampled = false;
    uint32_t token = 0, seen = 0, id = 0;
    std::chrono::steady_clock::time_point deadline{};
    bool reached = false;

public:
    AxesChannel channel;

    bool settled() const { return reached; }

    bool issue(const std::string& line, std::chrono::steady_clock::time_point now) {
        if (!token || line.rfind("axes ", 0) != 0) return false;
        AxesTarget t{};
        std::istringstream values(line.substr(5));
        if ((id && !reached) || !(values >> t.id) || !t.id || t.id != id+1) return false;
        for (auto& v : t.goal) if (!(values >> v)) return false;
        if (!(values >> std::ws).eof()) return false;
        t.token = token;
        id = t.id;
        last = t;
        reached = false;
        deadline = now + std::chrono::milliseconds(300);
        channel.goals.publish(t);
        return true;
    }

    bool poll(const StatusMsg& st, uint32_t encoder_us, std::chrono::steady_clock::time_point now) {
        if (st.state != STATE_ARMED || st.faults) return false;
        if (!token) token = st.token;
        if (!token || st.token != token || !(st.capabilities & CAP_AXES) ||
            channel.failed || (id && now >= deadline)) return false;
        AxesState f{};
        if (!channel.feedback.consume(f, seen, std::chrono::milliseconds(0))) return true;
        if (f.id < id) return true; // 新目标刚写出，可能还有上一组回执在途
        if (f.token != token || f.id != id ||
            std::min(f.ts_us-encoder_us, encoder_us-f.ts_us) >= 300000u) return false;
        if (sampled && (f.ts_us == stamp || f.ts_us-stamp >= 0x80000000u)) return true;
        sampled = true;
        stamp = f.ts_us;
        deadline = now + std::chrono::milliseconds(300);
        for (int i=0; i<5; ++i) {
            if ((f.reached & (1u << i)) && std::abs(int64_t(f.position[i])-last.goal[i]) > 1)
                return false;
        }
        // 舵机估时模式下这里只断言两直线轴，Pi 工位层另等舵机时间。
        reached = f.reached == f.valid;
        std::printf("axes %u %u", f.id, f.ts_us);
        for (auto v : f.position) std::printf(" %d", v);
        std::printf(" %u %u %u %u %u %u\n", f.valid, f.homed, f.reached, f.lower, f.upper, f.fault);
        std::fflush(stdout);
        return true;
    }
};

} // namespace motion
