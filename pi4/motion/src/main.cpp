// main.cpp —— M0 框架验证 demo
// 验证目标：1) 节点能启动/干净停止  2) Mailbox 最新值语义正确（忙时丢旧帧、seq 有洞是预期行为）
// 运行约 2 秒自动退出，打印统计。编译运行见 docs/technical-route.md M0 验收标准。
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

#include <motion/mailbox.h>
#include <motion/node.h>

namespace {

struct SampleMsg {          // demo 专用消息
    uint32_t seq;
    double   t;
    float    value;
};

} // namespace

// 生产者节点：100Hz 发正弦样本
class ProducerNode : public motion::NodeBase {
public:
    explicit ProducerNode(motion::Mailbox<SampleMsg>& out) : out_(out) {}

protected:
    void step() override {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));   // 100Hz
        out_.publish({++seq_, nowSec(), std::sin(seq_ * 0.1f)});
    }

private:
    static double nowSec() {
        using namespace std::chrono;
        return duration_cast<duration<double>>(steady_clock::now().time_since_epoch()).count();
    }
    motion::Mailbox<SampleMsg>& out_;
    uint32_t seq_ = 0;
};

// 消费者节点：等新样本，校验 seq 连续性，周期性打印
class ConsumerNode : public motion::NodeBase {
public:
    explicit ConsumerNode(motion::Mailbox<SampleMsg>& in) : in_(in) {}

    uint32_t received() const { return received_; }
    uint32_t dropped()  const { return dropped_; }

protected:
    void step() override {
        SampleMsg s;
        // 带超时阻塞等待：超时返回让外层 while 能检查 running_，保证 stop() 能退出
        if (!in_.consume(s, last_seq_, std::chrono::milliseconds{100})) return;

        if (last_seq_prev_ != 0 && s.seq != last_seq_prev_ + 1)
            dropped_ += s.seq - last_seq_prev_ - 1;   // 最新值语义：忙时丢帧，seq 出洞
        last_seq_prev_ = s.seq;
        ++received_;

        if (s.seq % 50 == 0)
            std::printf("[consumer] seq=%u t=%.3f value=%+.3f\n", s.seq, s.t, s.value);
    }

private:
    motion::Mailbox<SampleMsg>& in_;
    uint32_t last_seq_      = 0;
    uint32_t last_seq_prev_ = 0;
    uint32_t received_ = 0;
    uint32_t dropped_  = 0;
};

int main() {
    std::printf("=== motion_demo: Mailbox/Node 框架验证 ===\n");

    motion::Mailbox<SampleMsg> mb_sample;   // "话题"：Producer -> Consumer

    ConsumerNode consumer(mb_sample);
    ProducerNode producer(mb_sample);

    consumer.start();
    producer.start();

    std::this_thread::sleep_for(std::chrono::seconds(2));

    producer.stop();     // 先停生产端
    consumer.stop();     // 再停消费端（有 100ms 超时，最多 100ms 后退出）

    std::printf("=== 统计: 收到 %u 条, 因最新值语义丢弃 %u 条, 干净退出 ===\n",
                consumer.received(), consumer.dropped());
    return 0;
}
