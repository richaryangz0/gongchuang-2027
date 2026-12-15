// test_obs_node.cpp -- 视觉观测 TCP 监听的本地回环测试
//
// 只测“收纸条”：绑定一个高位端口，客户端发 grasp 行，Mailbox 能收到；
// 坏行计数增加；同一包多条只保留最新（Mailbox latest-wins）。
// 不测 bench_main / 伺服状态机（分别在 test_servo 与手工联调里）。

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include <motion/mailbox.h>
#include <motion/obs.h>
#include <motion/obs_node.h>

static int g_checks = 0;
static int g_fails = 0;

#define CHECK(cond) do {                                                    \
    ++g_checks;                                                             \
    if (!(cond)) {                                                          \
        ++g_fails;                                                          \
        std::printf("    [FAIL] %s:%d  %s\n", __FILE__, __LINE__, #cond);   \
    }                                                                       \
} while (0)

#define CHECK_NEAR(a, b, eps) do {                                          \
    ++g_checks;                                                             \
    if (std::fabs((a) - (b)) > (eps)) {                                     \
        ++g_fails;                                                          \
        std::printf("    [FAIL] %s:%d  %s=%.6f vs %s=%.6f\n",               \
                    __FILE__, __LINE__, #a, double(a), #b, double(b));      \
    }                                                                       \
} while (0)

struct TestCase { const char* name; void (*fn)(); };
static std::vector<TestCase>& tests() { static std::vector<TestCase> t; return t; }
#define TEST(name)                                       \
    static void test_##name();                           \
    static const bool reg_##name =                       \
        (tests().push_back({#name, test_##name}), true); \
    static void test_##name()

namespace {

using namespace motion;

int connectTo(uint16_t port) {
    for (int i = 0; i < 100; ++i) {
        const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
        if (fd < 0) return -1;
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_port = htons(port);
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (::connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) == 0) return fd;
        ::close(fd);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return -1;
}

bool sendAll(int fd, const std::string& s) {
    size_t off = 0;
    while (off < s.size()) {
        const ssize_t n = ::send(fd, s.data() + off, s.size() - off, MSG_NOSIGNAL);
        if (n <= 0) return false;
        off += size_t(n);
    }
    return true;
}

} // namespace

TEST(obs_node_receives_grasp) {
    Mailbox<GraspObs> mb;
    const uint16_t port = uint16_t(16027 + (::getpid() % 1000));
    ObsNode node(mb, port);
    node.start();

    const int fd = connectTo(port);
    CHECK(fd >= 0);
    if (fd < 0) {
        node.stop();
        return;
    }

    CHECK(sendAll(fd, "grasp 1234.500 2.44 -4.89 225.92 5.00 -3.00 0.900\n"));
    GraspObs o;
    uint32_t seq = 0;
    CHECK(mb.consume(o, seq, std::chrono::milliseconds(1000)));
    CHECK_NEAR(o.t, 1234.5, 1e-9);
    CHECK_NEAR(o.x_mm, 2.44, 1e-5);
    CHECK_NEAR(o.z_mm, 225.92, 1e-5);
    CHECK_NEAR(o.du_px, 5.0, 1e-5);

    ::close(fd);
    node.stop();
}

TEST(obs_node_bad_line_counted) {
    Mailbox<GraspObs> mb;
    const uint16_t port = uint16_t(17027 + (::getpid() % 1000));
    ObsNode node(mb, port);
    node.start();

    const int fd = connectTo(port);
    CHECK(fd >= 0);
    if (fd < 0) {
        node.stop();
        return;
    }

    CHECK(sendAll(fd, "grasp 1.0 0 0 200 0 0\n"));   // 少字段
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    CHECK(node.badLines() >= 1);
    CHECK(node.goodLines() == 0);

    ::close(fd);
    node.stop();
}

TEST(obs_node_latest_wins) {
    Mailbox<GraspObs> mb;
    const uint16_t port = uint16_t(18027 + (::getpid() % 1000));
    ObsNode node(mb, port);
    node.start();

    const int fd = connectTo(port);
    CHECK(fd >= 0);
    if (fd < 0) {
        node.stop();
        return;
    }

    CHECK(sendAll(fd,
        "grasp 1.000 0.00 0.00 200.00 1.00 1.00 0.900\n"
        "grasp 2.000 0.00 0.00 200.00 2.00 2.00 0.900\n"
        "grasp 3.000 0.00 0.00 200.00 3.00 3.00 0.900\n"));
    // TCP 可以分段，第一次 publish 已能唤醒 consume。等三行均已投递后，
    // 再断言未读取的信箱只保留第三条。goodLines 在 publish 后递增。
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (node.goodLines() < 3 && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    CHECK(node.goodLines() == 3);
    GraspObs o;
    uint32_t seq = 0;
    CHECK(mb.consume(o, seq, std::chrono::milliseconds(0)));
    CHECK(seq == 3);
    CHECK_NEAR(o.t, 3.0, 1e-9);
    CHECK_NEAR(o.du_px, 3.0, 1e-5);
    CHECK(!mb.consume(o, seq, std::chrono::milliseconds(0)));

    ::close(fd);
    node.stop();
}

TEST(obs_node_ignores_other_kind) {
    Mailbox<GraspObs> mb;
    const uint16_t port = uint16_t(19027 + (::getpid() % 500));
    ObsNode node(mb, port);
    node.start();

    const int fd = connectTo(port);
    CHECK(fd >= 0);
    if (fd < 0) {
        node.stop();
        return;
    }

    CHECK(sendAll(fd, "disk 1.0 2.0 3.0 0.5\n"));
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    CHECK(node.ignoredLines() >= 1);
    CHECK(node.badLines() == 0);
    CHECK(node.goodLines() == 0);

    ::close(fd);
    node.stop();
}

int main() {
    std::printf("=== motion_test_obs_node: 观测 TCP 监听 ===\n");
    int passed = 0;
    for (const auto& t : tests()) {
        const int fail0 = g_fails;
        t.fn();
        const bool ok = (g_fails == fail0);
        if (ok) ++passed;
        std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", t.name);
    }
    std::printf("=== 汇总: %zu 项测试, %d 通过, %d 失败, %d 断言 ===\n",
                tests().size(), passed, g_fails, g_checks);
    return g_fails == 0 ? 0 : 1;
}
