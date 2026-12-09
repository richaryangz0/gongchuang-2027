// test_motion.cpp -- 运动解算缺口单测（伺服外环 + 地标校正，纯函数无硬件）
//
// 覆盖 issue #35 的两个纯逻辑缺口：
//   * servoDrive：像素偏差→车速、夹爪偏移补偿、死区、限幅、低置信度/坏值拒绝
//   * correctByLandmark：位置校正、增益、门控、θ 不变、坏值拒绝
// 运行：./build/motion_test_motion；全部通过返回 0。

#include <cmath>
#include <cstdio>
#include <vector>

#include <motion/obs.h>
#include <motion/servo_drive.h>
#include <motion/landmark_correct.h>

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
    if (std::fabs(double(a) - double(b)) > (eps)) {                          \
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

namespace {

motion::GraspObs grasp(float du, float dv, float conf = 0.9f, float z = 220.0f) {
    motion::GraspObs o;
    o.z_mm = z;
    o.du_px = du;
    o.dv_px = dv;
    o.conf = conf;
    return o;
}

} // namespace

// ================= 伺服外环 servoDrive =================

TEST(servo_drive_maps_pixel_error_to_body_velocity) {
    // mm_per_px=1, kp=2, 无偏移: du=+10px → dx=+10mm → vx=2*0.010=0.020 m/s
    motion::ServoDriveConfig c;
    c.mm_per_px = 1.0f; c.kp = 2.0f; c.v_max_mps = 0.05f;
    auto d = motion::servoDrive(grasp(10, 0), c);
    CHECK(d.active);
    CHECK_NEAR(d.vx, 0.020f, 1e-6);
    CHECK_NEAR(d.vy, 0.0f, 1e-6);
    // dv=+8px（图像下=车体左, cam_yaw=0）→ vy=+0.016
    d = motion::servoDrive(grasp(0, 8), c);
    CHECK(d.active);
    CHECK_NEAR(d.vy, 0.016f, 1e-6);
}

TEST(servo_drive_claw_offset_compensation) {
    motion::ServoDriveConfig c;
    c.mm_per_px = 1.0f; c.kp = 1.0f; c.claw_bx_mm = 4.0f;
    // du=+4px → 地面 4mm − 夹爪偏移 4mm = 0 → 死区内 → 不驱动
    auto d = motion::servoDrive(grasp(4, 0), c);
    CHECK(!d.active);
    // du=+14px → 14−4=10mm → vx=1*0.010=0.010
    d = motion::servoDrive(grasp(14, 0), c);
    CHECK(d.active);
    CHECK_NEAR(d.vx, 0.010f, 1e-6);
}

TEST(servo_drive_deadzone_and_saturation) {
    motion::ServoDriveConfig c;
    // 死区内不驱动
    CHECK(!motion::servoDrive(grasp(1, 1), c).active);
    // 大偏差被限幅到 v_max
    c.kp = 100.0f; c.v_max_mps = 0.05f;
    auto d = motion::servoDrive(grasp(50, 0), c);
    CHECK(d.active);
    CHECK_NEAR(d.vx, 0.05f, 1e-6);
    CHECK(d.vx <= 0.05f + 1e-9);
    // 反向同样限幅
    d = motion::servoDrive(grasp(-50, 0), c);
    CHECK_NEAR(d.vx, -0.05f, 1e-6);
}

TEST(servo_drive_rejects_bad_inputs) {
    motion::ServoDriveConfig c;
    CHECK(!motion::servoDrive(grasp(10, 0, 0.4f), c).active);  // conf 低
    CHECK(!motion::servoDrive(grasp(10, 0, 0.9f, 0.0f), c).active);  // z=0
    CHECK(!motion::servoDrive(grasp(10, 0, 0.9f, -5.0f), c).active); // z<0
    motion::GraspObs nan = grasp(10, 0);
    nan.du_px = std::nanf("");
    CHECK(!motion::servoDrive(nan, c).active);
}

TEST(servo_drive_yaw_rotation) {
    motion::ServoDriveConfig c;
    c.mm_per_px = 1.0f; c.kp = 1.0f;
    c.cam_yaw_rad = float(M_PI / 2.0);  // 相机 x 轴转到车体系 +y(左)
    // du=+10 → 相机系 dx=10mm → 车体系 vy=+0.010, vx≈0
    auto d = motion::servoDrive(grasp(10, 0), c);
    CHECK(d.active);
    CHECK_NEAR(d.vx, 0.0f, 1e-6);
    CHECK_NEAR(d.vy, 0.010f, 1e-6);
}

// ================= 地标校正 correctByLandmark =================

TEST(landmark_correct_moves_toward_truth) {
    motion::LandmarkCorrectConfig c;
    c.gain = 0.5f; c.gate_m = 1.0f; c.conf_min = 0.5f;
    // est=(0,0), θ=0；地标世界真值 (1,0)；观测 dx=1m(前方),dy=0 → 观测点=(1,0)
    // 与真值残差=0 → 无需校正... 改成观测 dx=0.8 → 观测点(0.8,0)，残差=0.2 → 校正 +0.5*0.2=+0.1
    auto r = motion::correctByLandmark(0, 0, 0, 1.0f, 0.0f,
                                       {0.8f, 0.0f, 0.9f}, c);
    CHECK(r.applied);
    CHECK_NEAR(r.residual_m, 0.2f, 1e-5);
    CHECK_NEAR(r.x, 0.1f, 1e-5);
    CHECK_NEAR(r.y, 0.0f, 1e-5);
    CHECK_NEAR(r.theta, 0.0f, 1e-6);  // θ 永远不变
}

TEST(landmark_correct_respects_gain_zero) {
    motion::LandmarkCorrectConfig c;
    c.gain = 0.0f; c.gate_m = 1.0f;
    auto r = motion::correctByLandmark(0, 0, 0, 1.0f, 0.0f,
                                       {0.5f, 0.0f, 0.9f}, c);
    CHECK(r.applied);          // 残差在门内，仍标记 applied
    CHECK_NEAR(r.x, 0.0f, 1e-6);  // 但 gain=0 → 位置不动
}

TEST(landmark_correct_gates_bad_association) {
    motion::LandmarkCorrectConfig c;
    c.gain = 0.5f; c.gate_m = 0.30f;
    // 残差 0.8m > gate → 拒绝
    auto r = motion::correctByLandmark(0, 0, 0, 1.0f, 0.0f,
                                       {0.2f, 0.0f, 0.9f}, c);
    CHECK(!r.applied);
    CHECK_NEAR(r.x, 0.0f, 1e-6);
    CHECK(r.residual_m > 0.30f);
}

TEST(landmark_correct_rejects_low_conf_and_bad) {
    motion::LandmarkCorrectConfig c;
    c.gate_m = 1.0f;
    CHECK(!motion::correctByLandmark(0, 0, 0, 1.0f, 0.0f,
                                     {0.8f, 0, 0.3f}, c).applied);  // conf 低
    CHECK(!motion::correctByLandmark(std::nanf(""), 0, 0, 1.0f, 0.0f,
                                     {0.8f, 0, 0.9f}, c).applied);  // est 坏
}

TEST(landmark_correct_theta_transform) {
    // est θ=90°：车系 dx=1(前方) → 世界系 (0,1)；地标真值(0,1) → 残差0
    motion::LandmarkCorrectConfig c;
    c.gain = 0.5f; c.gate_m = 1.0f;
    const float half_pi = float(M_PI / 2.0);
    auto r = motion::correctByLandmark(0, 0, half_pi, 0.0f, 1.0f,
                                       {1.0f, 0.0f, 0.9f}, c);
    CHECK(r.applied);
    CHECK_NEAR(r.residual_m, 0.0f, 1e-4);
    CHECK_NEAR(r.theta, half_pi, 1e-6);  // θ 原样带回
}

// ================= 主入口 =================

int main() {
    std::printf("=== motion_test_motion: 伺服外环 + 地标校正（issue #35 纯逻辑缺口） ===\n");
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
