// test_servo.cpp -- V2 观测行解析 + 抓取伺服状态机（纯逻辑，无硬件）
//
// 覆盖：
//   * grasp 行合法解析、逐字节格式化、坏行拒绝
//   * 伺服：到位判定、连续帧、超时、总时长、发散、乱序、abort/restart
//
// 运行：./build/motion_test_servo；全部通过返回 0。

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <motion/obs.h>
#include <motion/servo.h>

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
        std::printf("    [FAIL] %s:%d  %s=%.6f vs %s=%.6f (eps=%g)\n",      \
                    __FILE__, __LINE__, #a, double(a), #b, double(b),       \
                    double(eps));                                           \
    }                                                                       \
} while (0)

struct TestCase { const char* name; void (*fn)(); };
static std::vector<TestCase>& tests() { static std::vector<TestCase> t; return t; }

#define TEST(name)                                       \
    static void test_##name();                           \
    static const bool reg_##name =                       \
        (tests().push_back({#name, test_##name}), true); \
    static void test_##name()

using motion::GraspObs;
using motion::ServoConfig;
using motion::ServoController;
using motion::ServoState;

namespace {

GraspObs mk(double t, double du, double dv, double conf = 0.9) {
    GraspObs o;
    o.t = t;
    o.x_mm = 2.0f;
    o.y_mm = -3.0f;
    o.z_mm = 220.0f;
    o.du_px = float(du);
    o.dv_px = float(dv);
    o.conf = float(conf);
    return o;
}

ServoConfig cfg(double tol = 1.0, int settle = 3, double timeout = 0.5,
                double max_dur = 5.0, int worse = 3, double margin = 0.1) {
    ServoConfig c;
    c.tol_px = tol;
    c.settle_frames = settle;
    c.timeout_s = timeout;
    c.max_duration_s = max_dur;
    c.worse_frames = worse;
    c.worse_margin_px = margin;
    return c;
}

} // namespace

// ================= 观测行 =================

TEST(parse_grasp_valid) {
    GraspObs o;
    std::string err;
    CHECK(motion::parseGraspLine(
        "grasp 1234.500 2.44 -4.89 225.92 5.00 -3.00 0.900", o, &err));
    CHECK_NEAR(o.t, 1234.5, 1e-9);
    CHECK_NEAR(o.x_mm, 2.44, 1e-5);
    CHECK_NEAR(o.y_mm, -4.89, 1e-5);
    CHECK_NEAR(o.z_mm, 225.92, 1e-5);
    CHECK_NEAR(o.du_px, 5.0, 1e-5);
    CHECK_NEAR(o.dv_px, -3.0, 1e-5);
    CHECK_NEAR(o.conf, 0.9, 1e-5);
    CHECK(motion::formatGraspLine(o) ==
          "grasp 1234.500 2.44 -4.89 225.92 5.00 -3.00 0.900");
}

TEST(parse_grasp_tolerates_ws) {
    GraspObs o;
    CHECK(motion::parseGraspLine("  grasp\t1.000 0.00 0.00 200.00 0.00 0.00 0.500\r\n", o));
    CHECK_NEAR(o.t, 1.0, 1e-9);
    CHECK_NEAR(o.z_mm, 200.0, 1e-5);
}

TEST(parse_grasp_rejects_bad) {
    GraspObs o;
    const char* bad[] = {
        "",
        "grasp",
        "grasp 1.0 0 0 200 0 0",                 // 少 conf
        "grasp 1.0 0 0 200 0 0 0.5 extra",       // 多字段
        "grasp -1.0 0 0 200 0 0 0.5",            // t<0
        "grasp 1.0 0 0 0 0 0 0.5",               // z=0
        "grasp 1.0 0 0 -200 0 0 0.5",            // z<0
        "grasp 1.0 0 0 200 0 0 1.5",             // conf>1
        "grasp 1.0 0 0 200 0 0 -0.1",            // conf<0
        "grasp nan 0 0 200 0 0 0.5",             // NaN
        "grasp inf 0 0 200 0 0 0.5",             // Inf
        "grasp 1.0 0 0 200 0 0 0.5x",            // 尾部垃圾
        "disk 1.0 0 0 0.5",                      // 不是 grasp
    };
    for (const char* line : bad) {
        const bool ok = motion::parseGraspLine(line, o);
        CHECK(!ok);
    }
}

// ================= 伺服状态机 =================

TEST(servo_idle_before_start) {
    ServoController c;
    CHECK(c.state() == ServoState::Idle);
    const auto st = c.update(mk(0.1, 5, 0), 0.1);
    CHECK(st.state == ServoState::Idle);
    c.start(1.0);
    CHECK(c.state() == ServoState::Running);
}

TEST(servo_converges_after_settle) {
    ServoController c(cfg());
    c.start(0.0);
    CHECK(c.update(mk(0.1, 0.5, 0.2), 0.1).state == ServoState::Running);
    CHECK(c.update(mk(0.2, 0.4, 0.1), 0.2).state == ServoState::Running);
    const auto st = c.update(mk(0.3, 0.3, 0.0), 0.3);
    CHECK(st.state == ServoState::Converged);
    CHECK(st.newly_converged);
    CHECK(st.settle_count == 3);
    CHECK(st.err_px < 1.0);
}

TEST(servo_converged_does_not_timeout) {
    ServoController c(cfg());
    c.start(0.0);
    for (int i = 1; i <= 3; ++i) c.update(mk(0.1 * i, 0.5, 0.0), 0.1 * i);
    CHECK(c.state() == ServoState::Converged);
    const auto st = c.tick(2.0);
    CHECK(st.state == ServoState::Converged);
    CHECK(!st.newly_converged);
}

TEST(servo_reopens_after_big_error) {
    ServoController c(cfg());
    c.start(0.0);
    for (int i = 1; i <= 3; ++i) c.update(mk(0.1 * i, 0.5, 0.0), 0.1 * i);
    CHECK(c.state() == ServoState::Converged);
    const auto st = c.update(mk(0.4, 5.0, 0.0), 0.4);
    CHECK(st.state == ServoState::Running);
    CHECK(!st.newly_converged);
    CHECK(st.settle_count == 0);
}

TEST(servo_timeout_without_obs) {
    ServoController c(cfg(1.0, 3, 0.5, 5.0));
    c.start(0.0);
    CHECK(c.tick(0.3).state == ServoState::Running);
    CHECK(c.tick(0.6).state == ServoState::Timeout);
}

TEST(servo_timeout_after_obs_gap) {
    ServoController c(cfg(1.0, 3, 0.5, 5.0));
    c.start(0.0);
    CHECK(c.update(mk(0.1, 5, 0), 0.1).state == ServoState::Running);
    CHECK(c.tick(0.3).state == ServoState::Running);
    const auto st = c.tick(0.7);
    CHECK(st.state == ServoState::Timeout);
    CHECK(std::string(st.reason) == "observation timeout");
}

TEST(servo_max_duration) {
    ServoController c(cfg(1.0, 3, 0.5, 2.0));
    c.start(0.0);
    CHECK(c.update(mk(0.1, 5, 0), 0.1).state == ServoState::Running);
    const auto st = c.update(mk(2.1, 4, 0), 2.1);
    CHECK(st.state == ServoState::Timeout);
    CHECK(std::string(st.reason) == "max duration");
}

TEST(servo_diverging) {
    ServoController c(cfg(1.0, 3, 0.5, 5.0, 3, 0.1));
    c.start(0.0);
    CHECK(c.update(mk(0.1, 10, 0), 0.1).state == ServoState::Running);
    CHECK(c.update(mk(0.2, 20, 0), 0.2).state == ServoState::Running);
    CHECK(c.update(mk(0.3, 30, 0), 0.3).state == ServoState::Running);
    const auto st = c.update(mk(0.4, 40, 0), 0.4);
    CHECK(st.state == ServoState::Diverging);
    CHECK(std::string(st.reason) == "error increasing");
}

TEST(servo_out_of_order_ignored) {
    ServoController c(cfg());
    c.start(0.0);
    CHECK(c.update(mk(1.0, 5.0, 0), 0.1).state == ServoState::Running);
    const auto st = c.update(mk(0.5, 0.1, 0.0), 0.2);
    CHECK(st.state == ServoState::Running);
    CHECK(st.settle_count == 0);
    CHECK(std::string(st.reason) == "out of order");
}

TEST(servo_settle_resets) {
    ServoController c(cfg());
    c.start(0.0);
    c.update(mk(0.1, 0.5, 0), 0.1);
    c.update(mk(0.2, 0.4, 0), 0.2);
    CHECK(c.update(mk(0.3, 5.0, 0), 0.3).settle_count == 0);
    CHECK(c.update(mk(0.4, 0.3, 0), 0.4).settle_count == 1);
}

TEST(servo_abort) {
    ServoController c(cfg());
    c.start(0.0);
    c.update(mk(0.1, 5, 0), 0.1);
    c.abort();
    CHECK(c.state() == ServoState::Aborted);
    CHECK(c.update(mk(0.2, 0, 0), 0.2).state == ServoState::Aborted);
}

TEST(servo_restart) {
    ServoController c(cfg());
    c.start(0.0);
    c.tick(1.0);
    CHECK(c.state() == ServoState::Timeout);
    c.start(10.0);
    CHECK(c.state() == ServoState::Running);
    CHECK(c.update(mk(10.1, 0.5, 0), 10.1).state == ServoState::Running);
}

TEST(servo_nan_obs_ignored) {
    ServoController c(cfg());
    c.start(0.0);
    c.update(mk(0.1, 5, 0), 0.1);
    GraspObs bad = mk(0.2, 0, 0);
    bad.du_px = std::nanf("");
    const auto st = c.update(bad, 0.2);
    CHECK(st.state == ServoState::Running);
    CHECK(std::string(st.reason) == "non-finite");
}

// ================= 主入口 =================

int main() {
    std::printf("=== motion_test_servo: V2 观测行 + 伺服状态机 ===\n");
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
