// test_m1.cpp —— M1 新增模块单元测试（地图解析 / PID / 一阶惯性 / 角度归一化 / ClockSync / 遥测 NDJSON）
// 框架与 test_base.cpp 相同（极简零依赖）
#include <cmath>
#include <cstdio>
#include <algorithm>
#include <fstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <vision/fusion_node.h>
#include <vision/map.h>
#include <vision/pathplanner.h>
#include <vision/pid.h>
#include <vision/planner_node.h>
#include <vision/sim_model.h>
#include <vision/telemetry.h>

// ---- 极简测试框架（与 test_base.cpp 一致）----
static int g_checks = 0;
static int g_fails  = 0;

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

// ================= 杆臂修复（2026-09-20）：旋转绕车中心，激光点画弧 =================

TEST(fusion_pure_spin_laser_arc) {
    // 轮速=0（车中心不动）+ 陀螺=常值 ω：激光点绕车中心画弧，半径恒 0.14。
    // 旧模型缺杆臂项时转身 (x,y) 钉死不动——本测试在旧代码下必挂。
    // 初始 (0,0,0)：车中心 (−0.14,0)；转 90° 后激光 = 车中心 + R(90°)(0.14,0) = (−0.14,0.14)
    struct TestableFusion : vision::FusionNode {   // 仅暴露 protected step() 供逐帧驱动
        using FusionNode::FusionNode;
        void stepOnce() { step(); }
    };
    vision::Mailbox<vision::SensorMsg> in;
    vision::Mailbox<vision::PoseMsg>   out;
    TestableFusion f(in, out);
    const float w = 1.0f;                                    // rad/s
    const uint32_t dt_us = 5000;
    uint32_t ts = 1000;
    auto feed = [&](int n) {
        for (int i = 0; i < n; ++i) {
            vision::SensorMsg m{};
            m.ts_us = ts;
            ts += dt_us;
            // 手算值，刻意不走 GYRO_LSB_PER_RADPS：1 rad/s = 65.5 LSB/(°/s) × 180/π ≈ 3753 LSB。
            // 用共享常量会让"常量本身写错"的缺陷自洽通过。
            m.gyro[2] = int16_t(3753.0f * w);
            in.publish(m);
            f.stepOnce();
        }
    };
    const float half_pi = 3.14159265f / 2;
    const int quarter = int(half_pi / w / (dt_us * 1e-6)) + 1;
    feed(quarter);                                           // 转 ~90°
    CHECK(std::fabs(f.lastPose().theta - half_pi) < 0.03f);
    CHECK_NEAR(f.lastPose().x, -0.14f, 0.01f);
    CHECK_NEAR(f.lastPose().y,  0.14f, 0.01f);
    feed(quarter);                                           // 共 ~180°
    CHECK_NEAR(f.lastPose().x, -0.28f, 0.01f);
    CHECK_NEAR(f.lastPose().y,  0.00f, 0.01f);
    const float dx = f.lastPose().x + 0.14f, dy = f.lastPose().y;
    CHECK_NEAR(std::sqrt(dx * dx + dy * dy), 0.14f, 0.01f);  // 杆臂长度恒定
}

TEST(fusion_wheel_fill_gyro_deadzone) {
    // 决策 #37：陀螺 int16 死区（1 LSB≈0.0153°/s，死区取 0.5°/s）内的慢旋转，
    // est 陀螺积分逐样本看不见；轮速差动 ω 量化更细，在陀螺落进死区时互补拉回 θ。
    // 场景 = record d-T8 实测：航向保持环细 w 修正 0.0066 rad/s（0.38°/s），陀螺恒 0。
    struct TestableFusion : vision::FusionNode {
        using FusionNode::FusionNode;
        void stepOnce() { step(); }
    };
    vision::Mailbox<vision::SensorMsg> in;
    vision::Mailbox<vision::PoseMsg>   out;
    TestableFusion f(in, out);
    const uint32_t dt_us = 5000;
    uint32_t ts = 1000;
    auto feed = [&](int gyro_raw, const int16_t wheel[4], int n) {
        for (int i = 0; i < n; ++i) {
            vision::SensorMsg m{};
            m.ts_us = ts; ts += dt_us;
            m.gyro[2] = int16_t(gyro_raw);
            for (int k = 0; k < 4; ++k) m.wheel[k] = wheel[k];
            in.publish(m);
            f.stepOnce();
        }
    };
    // 纯旋转轮速 (−a,+a,−a,+a)：步/秒 → 轮 ω 与 r 无关，FK w = r·Δω/(4(lx+ly))。
    // r=0.04 时 w≈0.00886 rad/s，vx=vy=0；陀螺死区内（raw=0）
    const int16_t spin_w[4] = {-37, 37, -37, 37};
    feed(0, spin_w, 400);                                    // 2s
    // 补后 θ 被轮速航向拉起：θ_wheel≈0.0177，一阶互补 τ=1s → θ≈0.0101
    CHECK(f.lastPose().theta > 0.005f);
    CHECK(f.lastPose().theta < 0.0128f);                     // 落后 θ_wheel(0.0177)，互补滞后合理
    CHECK_NEAR(f.lastPose().x, 0.0f, 1e-5f);                 // vx=vy=0：位置不动
    CHECK_NEAR(f.lastPose().y, 0.0f, 1e-5f);
    // 滑转拒绝：陀螺死区外（raw=65≈0.99°/s=0.0173 rad/s）+ 轮速为 0（车被架空纯滑转）
    // → 以陀螺为准，不拉回。0.5s 增量手算 65/65.5°/s × 0.5s = 0.00866 rad。
    const int16_t still[4] = {0, 0, 0, 0};
    const float th_before = f.lastPose().theta;
    feed(65, still, 100);
    CHECK_NEAR(f.lastPose().theta - th_before, 0.00866f, 0.0015f);
}

// ================= 地图解析 =================

TEST(map_parse_waypoints_and_params) {
    const char* yml =
        "# 注释行\n"
        "waypoints:\n"
        "  - {x: 1.0, y: 0.5, theta: 1.57}\n"
        "  - {x: 2.0, y: -0.25}\n"
        "params:\n"
        "  v_max: 0.2\n";
    vision::MapData m;
    std::string err;
    CHECK(vision::parseMapText(yml, m, err));
    CHECK(m.waypoints.size() == 2);
    CHECK_NEAR(m.waypoints[0].x, 1.0, 1e-6);
    CHECK_NEAR(m.waypoints[0].y, 0.5, 1e-6);
    CHECK_NEAR(m.waypoints[0].theta, 1.57, 1e-6);
    CHECK_NEAR(m.waypoints[1].theta, 0.0, 1e-6);      // theta 缺省 0
    CHECK_NEAR(m.params.at("v_max"), 0.2, 1e-6);
}

TEST(map_parse_errors) {
    vision::MapData m;
    std::string err;
    CHECK(!vision::parseMapText("params:\n  a: 1\n", m, err));   // 无航点/工位
    CHECK(err.find("航点") != std::string::npos);
    CHECK(!vision::parseMapText("waypoints:\n  - {x: 1, w: 2}\n", m, err));  // 未知字段
    CHECK(err.find("未知航点字段") != std::string::npos);
    CHECK(!vision::parseMapText("waypoints:\n  - x: 1\n", m, err));          // 缺大括号
}

TEST(map_parse_reverse_flag) {
    // M1.5b-r1 倒车腿：reverse 布尔字段（true/false 或 1/0），缺省 false；
    // 语义见 map.h Waypoint 注释——zone1 出发段保持 +90° 倒退扫 QR
    vision::MapData m;
    std::string err;
    CHECK(vision::parseMapText(
        "waypoints:\n"
        "  - {x: 0.14, y: 1.20, theta: 1.5708, reverse: true}\n"
        "  - {x: 0.14, y: 2.12, reverse: 1}\n"
        "  - {x: 1.20, y: 2.22, reverse: false}\n"
        "  - {x: 2.26, y: 1.20, reverse: 0}\n", m, err));
    CHECK(m.waypoints.size() == 4);
    CHECK(m.waypoints[0].reverse == true);
    CHECK(m.waypoints[1].reverse == true);
    CHECK(m.waypoints[2].reverse == false);
    CHECK(m.waypoints[3].reverse == false);
    CHECK(!vision::parseMapText("waypoints:\n  - {x: 1, reverse: yes}\n", m, err));  // 非法值
    CHECK(err.find("reverse") != std::string::npos);
    // 工位同样接受该字段（KV→Waypoint 共用）
    CHECK(vision::parseMapText("stations:\n  qr: {x: 0.14, y: 1.20, reverse: true}\n", m, err));
    CHECK(m.stations.at("qr").reverse == true);
}

TEST(map_parse_motion_flag) {
    // M1.6 路线B（决策 #36）：腿运动类型 auto/spin/translate，缺省 AUTO（T5 旧骨架兼容）
    vision::MapData m;
    std::string err;
    CHECK(vision::parseMapText(
        "waypoints:\n"
        "  - {x: 1.0, y: 1.0, motion: translate}\n"
        "  - {x: 1.2, y: 1.0, motion: spin}\n"
        "  - {x: 1.4, y: 1.0, motion: auto}\n"
        "  - {x: 1.6, y: 1.0}\n", m, err));
    CHECK(m.waypoints.size() == 4);
    CHECK(m.waypoints[0].motion == vision::Motion::TRANSLATE);
    CHECK(m.waypoints[1].motion == vision::Motion::SPIN);
    CHECK(m.waypoints[2].motion == vision::Motion::AUTO);
    CHECK(m.waypoints[3].motion == vision::Motion::AUTO);       // 缺省 AUTO
    CHECK(!vision::parseMapText("waypoints:\n  - {x: 1, motion: slide}\n", m, err));
    CHECK(err.find("motion") != std::string::npos);
    CHECK(vision::parseMapText("stations:\n  a: {x: 0, y: 0, motion: translate}\n", m, err));
    CHECK(m.stations.at("a").motion == vision::Motion::TRANSLATE);
}

// ================= 地图 v3：单用户系全局地图 + 出发区（competition-map.md §2，决策 #34）=================

TEST(map_parse_field_style) {
    const char* yml =
        "start_zone1: {x: 0.14, y: 2.40, theta: 1.5708}\n"
        "start_zone2: {x: 0.14, y: 0.28, theta: 1.5708}\n"
        "forbidden:\n"
        "  - {x0: 0.55, y0: 0.55, x1: 1.00, y1: 1.00}\n"
        "  - {x0: 1.40, y0: 1.40, x1: 1.85, y1: 1.85}\n"
        "stations:\n"
        "  qr:      {x: 0.14,  y: 1.20,  theta: 1.5708}\n"
        "  coarse2: {x: 1.20,  y: 0.14,  theta: -1.5708}\n"
        "  store1:  {x: 2.26,  y: 1.10,  theta: 0.0}\n"
        "params:\n"
        "  v_max: 0.2\n";
    vision::MapData m;
    std::string err;
    CHECK(vision::parseMapText(yml, m, err));
    CHECK(m.waypoints.empty());                              // 工位图不需要航点
    CHECK(m.has_start[0] && m.has_start[1]);
    CHECK_NEAR(m.start_zone[0].y, 2.40, 1e-6);
    CHECK_NEAR(m.start_zone[1].y, 0.28, 1e-6);
    CHECK(m.forbidden.size() == 2);
    CHECK_NEAR(m.forbidden[1].x0, 1.40, 1e-6);
    CHECK(m.stations.size() == 3);
    CHECK_NEAR(m.stations.at("store1").theta, 0.0, 1e-6);

    // selectStartZone：抽签选出发区 → 写入 initial_pose（EKF 初值 / 停车目标都用它）
    CHECK(vision::selectStartZone(m, 2, err));
    CHECK_NEAR(m.initial_pose.x, 0.14, 1e-6);
    CHECK_NEAR(m.initial_pose.y, 0.28, 1e-6);
    CHECK_NEAR(m.initial_pose.theta, 1.5708, 1e-6);
    CHECK(vision::selectStartZone(m, 1, err));
    CHECK_NEAR(m.initial_pose.y, 2.40, 1e-6);
    CHECK(!vision::selectStartZone(m, 3, err));              // 非法区号
    CHECK(!vision::selectStartZone(m, 0, err));

    // 缺 start_zoneN 时报错且带原因
    vision::MapData m2;
    CHECK(vision::parseMapText("stations:\n  a: {x: 0, y: 0}\n", m2, err));
    CHECK(!vision::selectStartZone(m2, 1, err));
    CHECK(err.find("start_zone1") != std::string::npos);
}

TEST(map_rect_corner_order_normalized) {
    // 角点写反（x0>x1 / y0>y1）应自动归一
    const char* yml =
        "forbidden:\n"
        "  - {x0: 0.86, y0: 0.72, x1: 0.41, y1: 0.27}\n"
        "stations:\n"
        "  a: {x: 0, y: 0}\n";
    vision::MapData m;
    std::string err;
    CHECK(vision::parseMapText(yml, m, err));
    CHECK(m.forbidden.size() == 1);
    CHECK_NEAR(m.forbidden[0].x0, 0.41, 1e-6);
    CHECK_NEAR(m.forbidden[0].y1, 0.72, 1e-6);
}

TEST(map_parse_zone_errors) {
    vision::MapData m;
    std::string err;
    CHECK(!vision::parseMapText("stations:\n  a: {x: 0, z: 1}\n", m, err));
    CHECK(err.find("未知") != std::string::npos);
    CHECK(!vision::parseMapText("stations:\n  a: {x: 0}\n  a: {x: 1}\n", m, err));   // 工位重复
    CHECK(err.find("重复") != std::string::npos);
    CHECK(!vision::parseMapText("forbidden:\n  - {x0: 1, q: 2}\nstations:\n  a: {x: 0}\n", m, err));
    CHECK(!vision::parseMapText("foo: {x: 1}\n", m, err));                           // 未知顶层键
    CHECK(err.find("顶层键") != std::string::npos);
    CHECK(!vision::parseMapText("start_zone3: {x: 0}\n", m, err));                   // 区号只有 1/2
    CHECK(err.find("顶层键") != std::string::npos);
}

TEST(map_field_file_matches_doc) {
    // 实际 config 文件必须与 competition-map.md §1~§2 一致
    // （单用户系地图：坐标 = 官方图纸数字，无任何换算；两区只差出发点）
    const std::string root = [] {
        std::string f = __FILE__;                    // …/tests/test_m1.cpp
        return f.substr(0, f.find_last_of("/\\") + 1) + "..";
    }();
    vision::MapData m;
    std::string err;
    CHECK(vision::loadMapFile(root + "/config/map_field.yaml", m, err));

    // 出发点：两区均 θ0=+90°（车头朝 y+），只差摆放位置
    CHECK_NEAR(m.start_zone[0].x, 0.14, 1e-3);
    CHECK_NEAR(m.start_zone[0].y, 2.40, 1e-3);
    CHECK_NEAR(m.start_zone[1].x, 0.14, 1e-3);
    CHECK_NEAR(m.start_zone[1].y, 0.28, 1e-3);
    CHECK_NEAR(m.start_zone[0].theta, 1.5708, 1e-6);
    CHECK_NEAR(m.start_zone[1].theta, 1.5708, 1e-6);
    CHECK(vision::selectStartZone(m, 1, err));       // 抽 zone1：initial_pose 被写入
    CHECK_NEAR(m.initial_pose.y, 2.40, 1e-6);

    // 工位 = 官方图纸数字（用户系）；语义约定（决策 #38）：stations 坐标一律 = 红点激光坐标，
    // "车中心应到的坐标"须换算 激光 = 中心 + 0.14·(cosθ,sinθ) —— 只有 qr 是中心语义换算来的。
    CHECK_NEAR(m.stations.at("qr").x, 0.24, 1e-3);        // 中心(0.24,1.20) 板带中点；发车先 x+ 10cm
    CHECK_NEAR(m.stations.at("qr").y, 1.34, 1e-3);        // 1.20 + 0.14·sin90°；右缘距板面 100mm=摄像头工作距离
    CHECK_NEAR(m.stations.at("raw").x, 1.20, 1e-3);
    CHECK_NEAR(m.stations.at("raw").y, 2.29, 1e-3);       // 决策 #42：抓取停位（前缘距盘 25mm）
    CHECK_NEAR(m.stations.at("raw_spin").y, 2.15, 1e-3);  // 转身位（扫掠圆北缘对真盘净 107mm）
    CHECK_NEAR(m.stations.at("raw_far").y, 2.29, 1e-3);   // 与 raw 同坐标（机构前伸 0.23 达远块 2.52）
    CHECK_NEAR(m.stations.at("coarse1").x, 1.10, 1e-3);
    CHECK_NEAR(m.stations.at("coarse2").y, 0.20, 1e-3);   // 决策 #46 0.2 方案：前缘贴外扩带外缘（孔在前缘前方 125mm）
    CHECK_NEAR(m.stations.at("coarse3").x, 1.30, 1e-3);
    CHECK_NEAR(m.stations.at("coarse1").theta, -1.5708, 1e-6);
    CHECK_NEAR(m.stations.at("store1").x, 2.20, 1e-3);    // 决策 #46 0.2 方案：前缘贴外扩带内缘（孔在前缘前方 125mm）
    CHECK_NEAR(m.stations.at("store1").theta, 0.0, 1e-6); // 决策 #34：与粗加工前向放块对称
    CHECK_NEAR(m.stations.at("store3").y, 1.30, 1e-3);
    CHECK(m.stations.count("coarse_out") == 0);           // 决策 #40：微步清板位已删（一步斜移出场）
    CHECK(m.stations.count("via_store") == 0);            // 决策 #40：暂存避角经由已删（一步斜移进出）
    CHECK(m.stations.count("park") == 0);                 // 停车 = 回出发点，无 park 工位

    // 走廊点/安全枢轴（M1.6 路线B 决策 #36；theta = 平移腿保持航向，缺省会触发原地对准）
    CHECK_NEAR(m.stations.at("via_top").x, 0.14, 1e-3);
    CHECK_NEAR(m.stations.at("via_top").y, 2.15, 1e-3);
    CHECK_NEAR(m.stations.at("via_top").theta, 1.5708, 1e-6);
    CHECK_NEAR(m.stations.at("pivot_se").x, 2.18, 1e-3);
    CHECK_NEAR(m.stations.at("pivot_se").y, 0.18, 1e-3);
    CHECK_NEAR(m.stations.at("pivot_n").x, 2.18, 1e-3);
    CHECK_NEAR(m.stations.at("pivot_n").y, 2.12, 1e-3);
    CHECK_NEAR(m.stations.at("pivot_s").x, 2.26, 1e-3);
    CHECK_NEAR(m.stations.at("pivot_s").y, 0.28, 1e-3);
    CHECK_NEAR(m.stations.at("west_s").x, 0.14, 1e-3);
    CHECK_NEAR(m.stations.at("west_s").y, 0.50, 1e-3);    // d-T17：外扩带/禁区夹窗（0.48<y<0.52）
    CHECK_NEAR(m.stations.at("west_s").theta, 1.5708, 1e-6);
    CHECK_NEAR(m.stations.at("via_west").x, 1.60, 1e-3);  // 西行爬高经由（d-T10 爬高 / d-T17 抬到 0.50）
    CHECK_NEAR(m.stations.at("via_west").y, 0.50, 1e-3);  // 外扩带顶 0.20+车 0.28 → 激光 y≥0.48；F1/F3 膨胀界 0.52
    CHECK_NEAR(m.stations.at("via_west").theta, 1.5708, 1e-6);

    // 环号方向：粗加工沿 x+、暂存沿 y+
    CHECK(m.stations.at("coarse1").x < m.stations.at("coarse2").x);
    CHECK(m.stations.at("coarse2").x < m.stations.at("coarse3").x);
    CHECK(m.stations.at("store1").y < m.stations.at("store2").y);
    CHECK(m.stations.at("store2").y < m.stations.at("store3").y);

    // 禁行区：4 块 450x450，中心距中轴 0.425（内缘 0.2 / 净距 0.4）
    CHECK(m.forbidden.size() == 4);
    CHECK_NEAR(m.forbidden[0].x0, 0.55, 1e-6);
    CHECK_NEAR(m.forbidden[0].x1, 1.00, 1e-6);
    CHECK_NEAR(m.forbidden[3].x0, 1.40, 1e-6);
    CHECK_NEAR(m.forbidden[3].y1, 1.85, 1e-6);
}

// ================= M1.6 路线B：骨架结构与扫掠合法性（决策 #36，用户规则）=================
// 用户规则：路径全程车廓（0.28×0.28 外接方）扫过面积不得与禁区/边界外重叠。
// 数学模型（严格、免密集采样）：
//   平移腿（等航向）扫掠 = 起点车方 ∪ 终点车方 的凸包（Minkowski 和）→ SAT vs 禁区膨胀 30mm；
//   原地转身扫掠 = 车中心圆盘 R=0.198（0.14√2 外接半径；90°/180° 转身恰好铺满该盘）。

namespace sweepgeo {

struct Vec2 { float x, y; };

// 激光位姿 → 车外接方四角（车中心 = 激光 − 0.14·朝向；kLaserOffset=0.14 与 fusion_node.h 同步）
static std::vector<Vec2> carCorners(float lx, float ly, float th) {
    const float hx = std::cos(th), hy = std::sin(th);
    const float cx = lx - 0.14f * hx, cy = ly - 0.14f * hy;
    const float lx_ = -hy, ly_ = hx;                       // 左向轴
    std::vector<Vec2> c;
    for (int s1 = -1; s1 <= 1; s1 += 2)
        for (int s2 = -1; s2 <= 1; s2 += 2)
            c.push_back({cx + 0.14f * (s1 * hx + s2 * lx_),
                         cy + 0.14f * (s1 * hy + s2 * ly_)});
    return c;
}

// Andrew 单调链凸包（返回逆时针；8 点共 6~8 顶点）
static std::vector<Vec2> convexHull(std::vector<Vec2> p) {
    std::sort(p.begin(), p.end(), [](Vec2 a, Vec2 b) {
        return a.x < b.x || (a.x == b.x && a.y < b.y);
    });
    p.erase(std::unique(p.begin(), p.end(), [](Vec2 a, Vec2 b) {
        return std::fabs(a.x - b.x) < 1e-9f && std::fabs(a.y - b.y) < 1e-9f;
    }), p.end());
    const int n = int(p.size());
    if (n < 3) return p;
    std::vector<Vec2> h(2 * n);
    int k = 0;
    auto cross = [](Vec2 o, Vec2 a, Vec2 b) {
        return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
    };
    for (int i = 0; i < n; ++i) {
        while (k >= 2 && cross(h[k - 2], h[k - 1], p[i]) <= 0) --k;
        h[k++] = p[i];
    }
    for (int i = n - 2, t = k + 1; i >= 0; --i) {
        while (k >= t && cross(h[k - 2], h[k - 1], p[i]) <= 0) --k;
        h[k++] = p[i];
    }
    h.resize(size_t(k - 1));
    return h;
}

// SAT：两凸多边形相交判定（分离轴 = 双方边法线）
static bool convexIntersect(const std::vector<Vec2>& A, const std::vector<Vec2>& B) {
    auto separated = [](const std::vector<Vec2>& P, const std::vector<Vec2>& Q) {
        for (size_t i = 0; i < P.size(); ++i) {
            const Vec2& a = P[i];
            const Vec2& b = P[(i + 1) % P.size()];
            const float nx = b.y - a.y, ny = a.x - b.x;    // 边法线（朝向不影响判定）
            float pmin = 1e18f, pmax = -1e18f, qmin = 1e18f, qmax = -1e18f;
            for (const auto& v : P) {
                const float d = v.x * nx + v.y * ny;
                pmin = std::min(pmin, d); pmax = std::max(pmax, d);
            }
            for (const auto& v : Q) {
                const float d = v.x * nx + v.y * ny;
                qmin = std::min(qmin, d); qmax = std::max(qmax, d);
            }
            if (pmax < qmin || qmax < pmin) return true;   // 该轴投影分离
        }
        return false;
    };
    return !(separated(A, B) || separated(B, A));
}

} // namespace sweepgeo

TEST(mission_skeleton_route_b) {
    // 骨架结构（决策 #46 对准位 0.2 + #47 序列化，缺省序列 raw→coarse2→store2）：
    // 两区各 3 次转身（raw 180°、pivot_se 90°、回程枢轴 90°），末腿 = 贴角停车；
    // 0.2 方案后北退腿删除（对准位已贴带外缘，出场窗直接正东出发），对准线 y=0.20 /
    // 纵移线 x=2.20 各腿零豁免交 A* 真查，仅 raw 抓取/南退、pivot_se 落轴+转身、
    // z2 pivot_s 落轴保留豁免（贴边转身窗 / 抓取几何的设计必然）。
    const std::string root = [] {
        std::string f = __FILE__;
        return f.substr(0, f.find_last_of("/\\") + 1) + "..";
    }();
    vision::MapData m;
    std::string err;
    CHECK(vision::loadMapFile(root + "/config/map_field.yaml", m, err));

    using vision::Motion;
    auto checkZone = [&](int zone, size_t n_wp, std::string err2) {
        CHECK(vision::selectStartZone(m, zone, err2));
        CHECK(vision::buildMissionSkeleton(m, zone, err2));
        CHECK(m.waypoints.size() == n_wp);
        // motion 序列：5×T(发车斜腿/qr/via_top/raw/raw_spin南退) → S(raw_spin)
        //              → 3×T(走廊对准/正东/落pivot_se) → S(pivot_se)
        //              → 3×T(正西对齐/store2/出站) → S(回程枢轴) → 2×/3×T(回程中继…→贴角停车)
        const Motion pat[] = {Motion::TRANSLATE, Motion::TRANSLATE, Motion::TRANSLATE,
                              Motion::TRANSLATE, Motion::TRANSLATE,
                              Motion::SPIN,
                              Motion::TRANSLATE, Motion::TRANSLATE, Motion::TRANSLATE,
                              Motion::SPIN,
                              Motion::TRANSLATE, Motion::TRANSLATE, Motion::TRANSLATE,
                              Motion::SPIN,
                              Motion::TRANSLATE, Motion::TRANSLATE, Motion::TRANSLATE};
        for (size_t i = 0; i < n_wp; ++i) CHECK(m.waypoints[i].motion == pat[i]);
        // 发车一步斜腿（决策 #44）：出发点 → qr_pre=(qr.x, 内收 y)，内收+x+ 合并斜线
        const float inset_y = m.initial_pose.y + (zone == 1 ? -0.10f : 0.10f);
        CHECK_NEAR(m.waypoints[0].x, 0.24, 1e-4);   // qr_pre（斜腿终点）
        CHECK_NEAR(m.waypoints[0].y, inset_y, 1e-4);
        CHECK_NEAR(m.waypoints[1].x, 0.24, 1e-4);   // qr
        CHECK_NEAR(m.waypoints[1].y, 1.34, 1e-4);
        // 出发段抓取/南退（TE 豁免转盘外扩）→ raw_spin 转身（P，不豁免）
        CHECK_NEAR(m.waypoints[3].y, 2.29, 1e-4);   // raw 抓取停位
        CHECK(m.waypoints[3].rect_exempt);
        CHECK_NEAR(m.waypoints[4].x, 1.20, 1e-4);   // raw_spin 南退平移腿（决策 #42 拆分：
        CHECK_NEAR(m.waypoints[4].y, 2.15, 1e-4);   //   raw 停位转身扫掠撞盘）
        CHECK(m.waypoints[4].rect_exempt);
        CHECK_NEAR(m.waypoints[5].x, 1.20, 1e-4);   // S = raw_spin 转身
        CHECK_NEAR(m.waypoints[5].y, 2.15, 1e-4);
        CHECK(!m.waypoints[5].rect_exempt);
        // 决策 #46 对准线零豁免：走廊下行对准 / 正东 / 正西对齐 / 进 store2 全部真查
        CHECK_NEAR(m.waypoints[6].x, 1.20, 1e-4);   // 走廊下行对准（前缘贴粗板外扩带外缘 y=0.20）
        CHECK_NEAR(m.waypoints[6].y, 0.20, 1e-4);
        CHECK(!m.waypoints[6].rect_exempt);
        CHECK_NEAR(m.waypoints[7].x, 2.18, 1e-4);   // 正东平移（对准线横移到出场窗，不豁免）
        CHECK_NEAR(m.waypoints[7].y, 0.20, 1e-4);
        CHECK(!m.waypoints[7].rect_exempt);
        CHECK_NEAR(m.waypoints[8].x, 2.18, 1e-4);   // 正南 2cm 落 pivot_se（贴边转身窗，豁免）
        CHECK_NEAR(m.waypoints[8].y, 0.18, 1e-4);
        CHECK(m.waypoints[8].rect_exempt);
        CHECK_NEAR(m.waypoints[9].x, 2.18, 1e-4);   // S = pivot_se 转身（豁免标记，纯语义）
        CHECK_NEAR(m.waypoints[9].y, 0.18, 1e-4);
        CHECK(m.waypoints[9].rect_exempt);
        CHECK_NEAR(m.waypoints[10].x, 2.20, 1e-4);  // 转身后正西对齐（激光 (2.32,0.32)→(2.20,0.32)）
        CHECK_NEAR(m.waypoints[10].y, 0.32, 1e-4);
        CHECK(!m.waypoints[10].rect_exempt);
        CHECK_NEAR(m.waypoints[11].x, 2.20, 1e-4);  // store2 进站（前缘贴暂存外扩带内缘，不豁免）
        CHECK_NEAR(m.waypoints[11].y, 1.20, 1e-4);
        CHECK(!m.waypoints[11].rect_exempt);
        // 出站腿分区别：z1=正北出暂存 (2.18,2.12) 不豁免 / z2=南下东漂落 pivot_s (2.26,0.28) 豁免
        if (zone == 1) {
            CHECK_NEAR(m.waypoints[12].x, 2.18, 1e-4);
            CHECK_NEAR(m.waypoints[12].y, 2.12, 1e-4);
            CHECK(!m.waypoints[12].rect_exempt);
        } else {
            CHECK_NEAR(m.waypoints[12].x, 2.26, 1e-4);
            CHECK_NEAR(m.waypoints[12].y, 0.28, 1e-4);
            CHECK(m.waypoints[12].rect_exempt);
        }
        const int last_spin = int(n_wp) - (zone == 1 ? 3 : 4);  // 两区均为 [13]
        CHECK(m.waypoints[size_t(last_spin)].motion == Motion::SPIN);
        CHECK(m.waypoints.back().motion == Motion::TRANSLATE);
        const vision::Waypoint park = m.stations.at(zone == 1 ? "park1" : "park2");
        CHECK_NEAR(m.waypoints.back().x, park.x, 1e-4);         // 停车贴角（决策 #44）
        CHECK_NEAR(m.waypoints.back().y, park.y, 1e-4);
        CHECK_NEAR(m.waypoints.back().theta, park.theta, 1e-4);
    };
    checkZone(1, 16, err);   // z1: 斜腿 qr via_top raw raw_spin [S] 对准 东 落轴 [S] 西 store2 pivot_n [S] via_top park1
    checkZone(2, 17, err);   // z2: 同前 + pivot_s 落轴 [S] via_west west_s → park2（d-T10 爬高避块带）

    // 回程段分区别：z1 [14]=via_top 中继 / z2 [14]=via_west [15]=west_s（转身均在 [13]）
    CHECK(vision::selectStartZone(m, 1, err));
    CHECK(vision::buildMissionSkeleton(m, 1, err));
    CHECK_NEAR(m.waypoints[13].x, 2.18, 1e-4);   // [13] = pivot_n 转身
    CHECK_NEAR(m.waypoints[13].y, 2.12, 1e-4);
    CHECK_NEAR(m.waypoints[14].x, 0.14, 1e-4);   // 回程中继 via_top（决策 #44：避开转盘外扩贴顶横穿）
    CHECK_NEAR(m.waypoints[14].y, 2.15, 1e-4);
    CHECK(vision::selectStartZone(m, 2, err));
    CHECK(vision::buildMissionSkeleton(m, 2, err));
    CHECK_NEAR(m.waypoints[13].x, 2.26, 1e-4);   // [13] = pivot_s 转身
    CHECK_NEAR(m.waypoints[13].y, 0.28, 1e-4);
    CHECK_NEAR(m.waypoints[14].x, 1.60, 1e-4);   // via_west（y=0.50：外扩带 y≤0.20 需激光 y≥0.48+
    CHECK_NEAR(m.waypoints[14].y, 0.50, 1e-4);   //   裕量，F1/F3 膨胀界 0.52 需激光 y≤0.52——唯一可行窗）
    CHECK_NEAR(m.waypoints[15].x, 0.14, 1e-4);   // west_s
    CHECK_NEAR(m.waypoints[15].y, 0.50, 1e-4);

    // 缺工位 → 报错并指名缺哪个
    vision::MapData m3;
    CHECK(vision::parseMapText("stations:\n  qr: {x: 0, y: 0}\n", m3, err));
    CHECK(!vision::buildMissionSkeleton(m3, 1, err));
    CHECK(err.find("via_top") != std::string::npos);
}

TEST(mission_skeleton_station_sequence) {
    // 决策 #47 通用启动模式：--stations 工位序列驱动骨架（用户手动编排测鲁棒性，
    // 实物调试同形态）。组约束：raw 仅首位（固定出发段必经，可省略）；粗加工组先于
    // 暂存组（出场窗单向）；相邻不重复；至少一个 coarse*/store*。
    const std::string root = [] {
        std::string f = __FILE__;
        return f.substr(0, f.find_last_of("/\\") + 1) + "..";
    }();
    vision::MapData m;
    std::string err;
    CHECK(vision::loadMapFile(root + "/config/map_field.yaml", m, err));
    using vision::Motion;

    // 合法序列 {coarse1,coarse3,store1,store3}（z1）：固定出发段 0-5 → 走廊对准 [6]
    // → coarse1 [7] → coarse3 [8] → 出场窗 [9-12] → store1 [13] → store3 [14]
    // → 出站 [15] → 转身 [16] → via_top [17] → park1 [18]，共 19 点
    CHECK(vision::selectStartZone(m, 1, err));
    CHECK(vision::buildMissionSkeleton(m, 1, {"coarse1", "coarse3", "store1", "store3"}, err));
    CHECK(m.waypoints.size() == 19);
    CHECK_NEAR(m.waypoints[6].x, 1.20, 1e-4);    // 走廊下行对准
    CHECK_NEAR(m.waypoints[6].y, 0.20, 1e-4);
    CHECK_NEAR(m.waypoints[7].x, 1.10, 1e-4);    // coarse1 横移（对准线上）
    CHECK_NEAR(m.waypoints[7].y, 0.20, 1e-4);
    CHECK_NEAR(m.waypoints[8].x, 1.30, 1e-4);    // coarse3 横移
    CHECK_NEAR(m.waypoints[8].y, 0.20, 1e-4);
    CHECK_NEAR(m.waypoints[9].x, 2.18, 1e-4);    // 出场窗正东
    CHECK_NEAR(m.waypoints[9].y, 0.20, 1e-4);
    CHECK_NEAR(m.waypoints[13].x, 2.20, 1e-4);   // store1 纵移进站
    CHECK_NEAR(m.waypoints[13].y, 1.10, 1e-4);
    CHECK_NEAR(m.waypoints[14].x, 2.20, 1e-4);   // store3 换环
    CHECK_NEAR(m.waypoints[14].y, 1.30, 1e-4);
    CHECK_NEAR(m.waypoints[18].x, m.stations.at("park1").x, 1e-4);  // 末腿 = park1
    CHECK_NEAR(m.waypoints[18].y, m.stations.at("park1").y, 1e-4);
    // motion 全序列：T×5 S T×5 S T×4 S T×2
    const Motion pat19[] = {
        Motion::TRANSLATE, Motion::TRANSLATE, Motion::TRANSLATE, Motion::TRANSLATE,
        Motion::TRANSLATE, Motion::SPIN,
        Motion::TRANSLATE, Motion::TRANSLATE, Motion::TRANSLATE, Motion::TRANSLATE,
        Motion::TRANSLATE, Motion::SPIN,
        Motion::TRANSLATE, Motion::TRANSLATE, Motion::TRANSLATE, Motion::TRANSLATE,
        Motion::SPIN, Motion::TRANSLATE, Motion::TRANSLATE};
    for (size_t i = 0; i < 19; ++i) CHECK(m.waypoints[i].motion == pat19[i]);

    // z2 序列 {coarse3,store1,store3}：同为 19 点（回程多 via_west/west_s 中继）
    CHECK(vision::selectStartZone(m, 2, err));
    CHECK(vision::buildMissionSkeleton(m, 2, {"coarse3", "store1", "store3"}, err));
    CHECK(m.waypoints.size() == 19);
    CHECK_NEAR(m.waypoints[7].x, 1.30, 1e-4);    // coarse3（x=1.30≠走廊 1.20 → 显式横移）
    CHECK_NEAR(m.waypoints[7].y, 0.20, 1e-4);
    CHECK_NEAR(m.waypoints[12].x, 2.20, 1e-4);   // store1 纵移进站
    CHECK_NEAR(m.waypoints[12].y, 1.10, 1e-4);

    // raw 省略 = 缺省骨架（固定出发段必经，写与不写完全相同）
    CHECK(vision::selectStartZone(m, 1, err));
    CHECK(vision::buildMissionSkeleton(m, 1, err));
    const std::vector<vision::Waypoint> def = m.waypoints;
    CHECK(vision::buildMissionSkeleton(m, 1, {"raw", "coarse2", "store2"}, err));
    CHECK(m.waypoints.size() == def.size());
    for (size_t i = 0; i < def.size() && i < m.waypoints.size(); ++i) {
        CHECK_NEAR(m.waypoints[i].x, def[i].x, 1e-6);
        CHECK_NEAR(m.waypoints[i].y, def[i].y, 1e-6);
        CHECK_NEAR(m.waypoints[i].theta, def[i].theta, 1e-6);
        CHECK(m.waypoints[i].motion == def[i].motion);
    }

    // 非法序列 → 报错信息指明原因
    CHECK(!vision::buildMissionSkeleton(m, 1, {"coarse2", "bogus"}, err));
    CHECK(err.find("未知工位") != std::string::npos);
    CHECK(!vision::buildMissionSkeleton(m, 1, {"coarse2", "raw"}, err));
    CHECK(err.find("raw 只能") != std::string::npos);
    CHECK(!vision::buildMissionSkeleton(m, 1, {"store2", "coarse2"}, err));
    CHECK(err.find("单向") != std::string::npos);
    CHECK(!vision::buildMissionSkeleton(m, 1, {"coarse2", "coarse2"}, err));
    CHECK(err.find("重复") != std::string::npos);
    CHECK(!vision::buildMissionSkeleton(m, 1, {"raw"}, err));
    CHECK(err.find("至少一个") != std::string::npos);
}

TEST(map_parse_rect_exempt) {
    // 决策 #42：rect_exempt 腿属性（true/false 或 1/0，缺省 false）——工位对准/抓取腿
    // 豁免静态矩形外扩禁区（前缘伸进外扩区是放置/抓取几何设计必然）
    vision::MapData m;
    std::string err;
    CHECK(vision::parseMapText(
        "waypoints:\n"
        "  - {x: 1.2, y: 0.14, rect_exempt: true}\n"
        "  - {x: 1.2, y: 0.28, rect_exempt: 0}\n"
        "  - {x: 1.2, y: 0.42}\n", m, err));
    CHECK(m.waypoints.size() == 3);
    CHECK(m.waypoints[0].rect_exempt == true);
    CHECK(m.waypoints[1].rect_exempt == false);
    CHECK(m.waypoints[2].rect_exempt == false);          // 缺省 false
    CHECK(!vision::parseMapText("waypoints:\n  - {x: 1, rect_exempt: yes}\n", m, err));
    CHECK(err.find("rect_exempt") != std::string::npos); // 非法值报错含字段名
    CHECK(vision::parseMapText("stations:\n  raw: {x: 1.2, y: 2.29, rect_exempt: 1}\n", m, err));
    CHECK(m.stations.at("raw").rect_exempt == true);     // 工位共用 KV 解析
}

TEST(planner_rect_exempt_leg) {
    // 决策 #42：planLeg with_rects=false 跳过静态矩形禁区（rect_exempt 腿），
    // 但边界/禁区/黑块仍查——豁免只针对"外扩禁区"这一类；core=true 的真盘硬核
    // 豁免腿**也查**（d-T15 块场景贴上边界北绕扫过真盘的教训）。
    vision::MapData m;
    m.forbidden.push_back({0.55f, 0.55f, 1.00f, 1.00f});
    m.forbidden.push_back({0.55f, 1.40f, 1.00f, 1.85f});
    m.forbidden.push_back({1.40f, 0.55f, 1.85f, 1.00f});
    m.forbidden.push_back({1.40f, 1.40f, 1.85f, 1.85f});
    vision::PathPlanner pp(m);
    pp.setRects({
        {0.90f, 2.27f, 1.50f, 2.40f, 0.0f},   // 转盘跑道外接矩形（同 vision_main 注入）
        {0.86f, -0.05f, 1.54f, 0.20f, 0.0f},  // 粗加工板外扩 5cm
        {2.20f, 0.86f, 2.45f, 1.54f, 0.0f},   // 暂存板外扩 5cm
        {1.05f, 2.32f, 1.35f, 2.40f, 0.02f, true},   // 转盘真盘硬核（豁免腿仍查，裕量 20mm 同注入）
    });
    const float kHalfPi = 1.5707963f;
    // 决策 #46 对准位 0.2：raw_spin 转身后 → 走廊下行对准终点 (1.20,0.20)——前缘贴粗板
    // 外扩带外缘（贴缘=零面积接触），**不豁免**也直线可行 = 单点直连（严格不等式）。
    auto direct = pp.planLeg(1.20f, 1.87f, 1.20f, 0.20f, -kHalfPi, true);
    CHECK(direct.size() == 1);
    CHECK_NEAR(direct[0].first, 1.20f, 1e-4);
    CHECK_NEAR(direct[0].second, 0.20f, 1e-4);
    // 对照旧 0.14 对准位（决策 #40 方案）：车方侵粗板外扩 60mm——真查无路（空），
    // 豁免后直线可行单点。豁免机制本身仍由 raw/pivot_se 腿使用，语义对照保留。
    auto blocked = pp.planLeg(1.20f, 1.87f, 1.20f, 0.14f, -kHalfPi, true);
    CHECK(blocked.empty());
    auto exempt = pp.planLeg(1.20f, 1.87f, 1.20f, 0.14f, -kHalfPi, false);
    CHECK(exempt.size() == 1);                           // 直线可行 = 单点（零绕行）
    CHECK_NEAR(exempt[0].first, 1.20f, 1e-4);
    CHECK_NEAR(exempt[0].second, 0.14f, 1e-4);
    // 豁免不外溢：with_rects=false 但终点落在禁行区 F3 内 → 仍无路
    auto bad = pp.planLeg(1.20f, 1.16f, 1.60f, 0.80f, 0.0f, false);
    CHECK(bad.empty());
    // 真核豁免腿仍查：贴上边界 y=2.40 向东横移（d-T15 块场景北绕腿的复现），
    // 直线穿过真盘硬核 x∈[1.05,1.35] → 豁免腿也必须绕行（A* 途点 >1），不许直连扫盘。
    // 终点取 2.24 而非 2.26：终点格心 (2.265,2.395) 在 θ=90° 时车方超右边界 5mm
    //（2.265+0.14=2.405>2.4），格心离散化会把终点格误判禁行 → A* 无路；精确终点
    // 本身 FLUSH 不撞，故测试选点须避开格心越界（真实骨架终点均无此问题）。
    auto core_leg = pp.planLeg(0.30f, 2.40f, 2.24f, 2.40f, kHalfPi, false);
    CHECK(core_leg.size() > 1);                          // 绕过真核 = 至少一个中间途点
    // 对照：无真核拦截的贴上边界短腿（x 全程 < 0.91）应保持直连
    auto core_short = pp.planLeg(0.30f, 2.40f, 0.80f, 2.40f, kHalfPi, false);
    CHECK(core_short.size() == 1);
}

TEST(mission_sweep_legal) {
    // 用户规则锁定：两区骨架逐腿扫掠不压禁区（膨胀 30mm）、不出边界（贴线 FLUSH 允许）；
    // 平移腿起始航向必须已对齐（否则 planner 会原地对准 = 贴边违规转身）；
    // 转身预算 360°（旧解耦骨架 ~1400° 的量化随机游走误差源被砍 ~4×，决策 #36）。
    const std::string root = [] {
        std::string f = __FILE__;
        return f.substr(0, f.find_last_of("/\\") + 1) + "..";
    }();
    const float kField = 2.4f, kOff = 0.14f, kSweepR = 0.14f * 1.4142136f;   // 0.198
    const float kInflate = 0.03f;                                            // 禁区裕量 30mm
    for (int zone = 1; zone <= 2; ++zone) {
        vision::MapData m;
        std::string err;
        CHECK(vision::loadMapFile(root + "/config/map_field.yaml", m, err));
        CHECK(vision::selectStartZone(m, zone, err));
        CHECK(vision::buildMissionSkeleton(m, zone, err));

        float lx = m.initial_pose.x, ly = m.initial_pose.y, th = m.initial_pose.theta;
        float turn_total = 0;
        int n_spin = 0;
        for (size_t i = 0; i < m.waypoints.size(); ++i) {
            const auto& wp = m.waypoints[i];
            if (wp.motion == vision::Motion::SPIN) {
                // 纯转身绕车中心：扫掠 = 圆盘(center, 0.198)，对禁区/边界的净距必须为正
                const float cx = lx - kOff * std::cos(th), cy = ly - kOff * std::sin(th);
                bool f_clear = true;
                for (const auto& f : m.forbidden) {
                    const float qx = std::clamp(cx, f.x0, f.x1);
                    const float qy = std::clamp(cy, f.y0, f.y1);
                    const float d = std::sqrt((cx - qx) * (cx - qx) + (cy - qy) * (cy - qy));
                    if (d - kSweepR < kInflate) f_clear = false;
                }
                CHECK(f_clear);                                   // 离禁区 ≥30mm
                const bool b_clear = cx - kSweepR >= 0.02f && cx + kSweepR <= kField - 0.02f &&
                                     cy - kSweepR >= 0.02f && cy + kSweepR <= kField - 0.02f;
                CHECK(b_clear);                                   // 离边界 ≥20mm
                turn_total += std::fabs(vision::angleWrap(wp.theta - th));
                ++n_spin;
                lx = cx + kOff * std::cos(wp.theta);              // 转身后激光 = 中心 + 杆臂
                ly = cy + kOff * std::sin(wp.theta);
                th = wp.theta;
            } else if (wp.motion == vision::Motion::TRANSLATE) {
                CHECK(std::fabs(vision::angleWrap(wp.theta - th)) < 1e-3f);  // 航向已对齐
                std::vector<sweepgeo::Vec2> pts = sweepgeo::carCorners(lx, ly, th);
                const auto end = sweepgeo::carCorners(wp.x, wp.y, wp.theta);
                pts.insert(pts.end(), end.begin(), end.end());
                const auto hull = sweepgeo::convexHull(pts);
                bool b_ok = true;
                for (const auto& c : hull)                        // 边界（贴线=0 净距允许）
                    if (c.x < -1e-4f || c.x > kField + 1e-4f ||
                        c.y < -1e-4f || c.y > kField + 1e-4f) b_ok = false;
                CHECK(b_ok);
                bool f_ok = true;
                for (const auto& f : m.forbidden) {
                    const std::vector<sweepgeo::Vec2> rect = {
                        {f.x0 - kInflate, f.y0 - kInflate}, {f.x1 + kInflate, f.y0 - kInflate},
                        {f.x1 + kInflate, f.y1 + kInflate}, {f.x0 - kInflate, f.y1 + kInflate}};
                    if (sweepgeo::convexIntersect(hull, rect)) f_ok = false;
                }
                CHECK(f_ok);
                lx = wp.x; ly = wp.y; th = wp.theta;
            }
        }
        CHECK(n_spin == 3);
        CHECK_NEAR(turn_total, float(2 * M_PI), 0.01f);           // 转身预算 360°
        const auto& park = m.stations.at(zone == 1 ? "park1" : "park2");
        CHECK_NEAR(lx, park.x, 1e-4f);                            // 终点 = 贴角停车（决策 #44）
        CHECK_NEAR(ly, park.y, 1e-4f);
    }
}

// ================= M1.7 分段 A* 避障（PathPlanner，2026-09-21 用户指令）=================

TEST(astar_car_frame_conversion) {
    // 车系(前向1.0, 侧向0.5) @ 位姿(2.0,1.0,+90°)：world = R(θ)·body
    //   wx = 2.0 + 1.0·cos90° − 0.5·sin90° = 1.5；wy = 1.0 + 1.0·sin90° + 0.5·cos90° = 2.0
    const auto b = vision::PathPlanner::carFrameToWorld(1.0f, 0.5f, 2.0f, 1.0f, 1.5707963f);
    CHECK_NEAR(b.x, 1.5f, 1e-5);
    CHECK_NEAR(b.y, 2.0f, 1e-5);
}

TEST(astar_straight_when_clear) {
    vision::MapData m;                            // 无禁区
    vision::PathPlanner pp(m);
    const auto path = pp.planLeg(0.5f, 0.5f, 1.5f, 0.5f, 0.0f);
    CHECK(path.size() == 1);                      // 直线可行 → 只含终点（无块场景零行为变化）
    if (path.size() == 1) {
        CHECK_NEAR(path[0].first, 1.5f, 1e-6);
        CHECK_NEAR(path[0].second, 0.5f, 1e-6);
    }
}

TEST(astar_detour_around_block) {
    // 块 (0.14,1.80)：北向腿 (0.14,2.20)→(0.14,1.20) θ=+90°。
    // 有效半边 = 块半边 20mm + 裕量 20mm = 40mm → 封激光 x∈(−0.04,0.32)×y∈(1.76,2.12)；
    // 左侧被 x=0 边界封死（激光 x<0.14 皆侵界），唯一走廊 = 右侧 x>0.32。
    vision::MapData m;
    vision::PathPlanner pp(m);
    pp.setBlocks({{0.14f, 1.80f}});
    const auto path = pp.planLeg(0.14f, 2.20f, 0.14f, 1.20f, 1.5707963f);
    CHECK(path.size() > 1);
    if (path.size() <= 1) return;
    CHECK_NEAR(path.back().first, 0.14f, 1e-4);   // 末点 = 精确腿终点
    CHECK_NEAR(path.back().second, 1.20f, 1e-4);
    // 逐段 5mm 采样（含端点，比 planLeg 内部更严）：全程无碰
    bool all_clear = true;
    float px = 0.14f, py = 2.20f;
    for (const auto& q : path) {
        const float d = std::sqrt((q.first - px) * (q.first - px) +
                                  (q.second - py) * (q.second - py));
        const int n = std::max(2, int(d / 0.005f));
        for (int k = 0; k <= n; ++k) {
            const float t = float(k) / n;
            if (pp.collides(px + (q.first - px) * t, py + (q.second - py) * t, 1.5707963f))
                all_clear = false;
        }
        px = q.first; py = q.second;
    }
    CHECK(all_clear);
    float xmax = 0;                               // 绕行走右侧唯一走廊
    for (const auto& q : path) xmax = std::max(xmax, q.first);
    CHECK(xmax > 0.32f);
    CHECK(xmax < 0.60f);                          // 且不过度绕远
}

TEST(astar_unreachable) {
    vision::MapData m;
    vision::PathPlanner pp(m);
    pp.setBlocks({{1.20f, 1.20f}});
    CHECK(pp.planLeg(1.20f, 2.20f, 1.20f, 1.20f, 1.5707963f).empty());  // 终点在块+裕量内
}

TEST(astar_ring_blocks_skeleton_direct) {
    // 6 环块（粗加工 y=0.075 / 暂存 x=2.325）注入后，两区骨架所有 TRANSLATE 腿仍应
    // 直连（骨架几何本就避开环块带，A* 只在真被挡时介入）——锁定"无块零行为变化"
    // 与"环块场景不误绕"。z2 west 腿依赖 via_west 爬高（d-T10）。
    const std::string root = [] {
        std::string f = __FILE__;
        return f.substr(0, f.find_last_of("/\\") + 1) + "..";
    }();
    std::vector<vision::BlockObstacle> blocks;
    for (float x : {1.10f, 1.20f, 1.30f}) blocks.push_back({x, 0.075f});
    for (float y : {1.10f, 1.20f, 1.30f}) blocks.push_back({2.325f, y});
    for (int zone = 1; zone <= 2; ++zone) {
        vision::MapData m;
        std::string err;
        CHECK(vision::loadMapFile(root + "/config/map_field.yaml", m, err));
        CHECK(vision::selectStartZone(m, zone, err));
        CHECK(vision::buildMissionSkeleton(m, zone, err));
        vision::PathPlanner pp(m);
        pp.setBlocks(blocks);
        float lx = m.initial_pose.x, ly = m.initial_pose.y, th = m.initial_pose.theta;
        for (const auto& wp : m.waypoints) {
            if (wp.motion == vision::Motion::SPIN) {          // 转身：激光绕车中心移位
                const float cx = lx - 0.14f * std::cos(th), cy = ly - 0.14f * std::sin(th);
                lx = cx + 0.14f * std::cos(wp.theta);
                ly = cy + 0.14f * std::sin(wp.theta);
                th = wp.theta;
            } else if (wp.motion == vision::Motion::TRANSLATE) {
                const auto path = pp.planLeg(lx, ly, wp.x, wp.y, wp.theta);
                if (path.size() != 1)
                    std::printf("    [INFO] zone%d 腿→(%.2f,%.2f) A* %zu 点\n",
                                zone, wp.x, wp.y, path.size());
                CHECK(path.size() == 1);                      // 直连 = 物块不挡骨架
                lx = wp.x; ly = wp.y; th = wp.theta;
            }
        }
    }
}

// ================= 鲁棒性边界（2026-12-05 补强：异常输入零崩溃 + 语义锁定）=================

TEST(astar_zero_length_leg) {
    // 零长度腿（起点=终点）短路返回单点，且先于"终点在障碍内"检查——
    // 锁定语义：车已停在位（含被误注入到块+裕量内的极端情况）时不崩溃、不绕行
    vision::MapData m;
    vision::PathPlanner pp(m);
    pp.setBlocks({{0.14f, 1.80f}});
    const auto p = pp.planLeg(0.14f, 1.80f, 0.14f, 1.80f, 1.5707963f);
    CHECK(p.size() == 1);
    if (p.size() == 1) {
        CHECK_NEAR(p[0].first, 0.14f, 1e-6);
        CHECK_NEAR(p[0].second, 1.80f, 1e-6);
    }
}

TEST(astar_out_of_field_returns_empty) {
    // 出界坐标：cellOf 钳到 [0,kN-1] 保证不越界崩溃；出界点本身判阻或
    // 出界侧全为边界禁行格 → 空向量（调用方兜底），绝不返回穿墙路径
    vision::MapData m;
    vision::PathPlanner pp(m);
    CHECK(pp.planLeg(-0.3f, 1.20f, 1.20f, 1.20f, 0.0f).empty());   // 起点出西界
    CHECK(pp.planLeg(1.20f, 1.20f, -0.5f, 1.20f, 0.0f).empty());   // 终点出西界
    CHECK(pp.planLeg(1.20f, 1.20f, 1.20f, 2.60f, 1.5707963f).empty());  // 终点出北界
}

TEST(collides_flush_boundary_semantics) {
    // 贴边行驶 = FLUSH 已知接受（pointBlocked 严格不等式，接触零面积不算撞，
    // 与 sweep_check 边界 hard"角出界才算"口径一致）：
    //   激光 x=0.14（θ=+90°）车西缘恰贴 x=0；y=2.40（θ=+90°）车北缘恰贴 y=2.4；
    //   x=2.40（θ=0）车东缘恰贴 x=2.4——均不判撞，出界即判撞
    //   （θ=0 时激光在车东缘：车中心 = 激光 − 0.14·(1,0)，东缘 = 激光 x）
    const float hp = 3.14159265f / 2;
    vision::MapData m;
    vision::PathPlanner pp(m);
    CHECK(!pp.collides(0.14f, 1.20f, hp));
    CHECK(pp.collides(0.1399f, 1.20f, hp));
    CHECK(!pp.collides(1.20f, 2.40f, hp));
    CHECK(pp.collides(1.20f, 2.4001f, hp));
    CHECK(!pp.collides(2.40f, 1.20f, 0.0f));
    CHECK(pp.collides(2.4001f, 1.20f, 0.0f));
}

TEST(astar_grid_cache_invalidation) {
    // setBlocks 必须作废网格缓存（grid_key_ 复位）：同航向同腿
    // 直连 → 有块绕行 → 清块恢复直连，三段行为全部跟随最新块集；
    // 缓存不失效时第二段会错误返回直连（回归哨兵）
    vision::MapData m;
    vision::PathPlanner pp(m);
    CHECK(pp.planLeg(0.14f, 2.20f, 0.14f, 1.20f, 1.5707963f).size() == 1);
    pp.setBlocks({{0.14f, 1.80f}});
    CHECK(pp.planLeg(0.14f, 2.20f, 0.14f, 1.20f, 1.5707963f).size() > 1);
    pp.setBlocks({});
    const auto cleared = pp.planLeg(0.14f, 2.20f, 0.14f, 1.20f, 1.5707963f);
    CHECK(cleared.size() == 1);
    if (cleared.size() == 1) CHECK_NEAR(cleared[0].second, 1.20f, 1e-6);
}

TEST(astar_theta_wrap_consistency) {
    // 航向折叠：-90° 与 +270°（3π/2 rad）折到同一缓存键（270°），
    // 同一块场景绕行路径必须逐点一致（thetaDeg [0,360) 折叠语义）。
    // 注意场景几何：θ=270°（朝南平移）时车体在激光北侧 0.14m——终点 y=2.10
    // 使车北缘 2.38 < 2.4 合法；y=2.20 会真出界（车北缘 2.48）判阻，不能用作测试
    vision::MapData m;
    vision::PathPlanner pp(m);
    pp.setBlocks({{0.50f, 1.80f}});
    const float pi = 3.14159265f;
    const auto a = pp.planLeg(0.50f, 1.20f, 0.50f, 2.10f, -pi / 2);
    const auto b = pp.planLeg(0.50f, 1.20f, 0.50f, 2.10f, 3 * pi / 2);
    CHECK(a.size() == b.size() && a.size() > 1);
    for (size_t i = 0; i < a.size() && i < b.size(); ++i) {
        CHECK_NEAR(a[i].first, b[i].first, 1e-6);
        CHECK_NEAR(a[i].second, b[i].second, 1e-6);
    }
}

TEST(rect_exempt_with_rects_flag_semantics) {
    // 决策 #42 豁免语义：with_rects=false 只跳过外扩禁区（core=false），
    // core=true 硬核照查；边界/禁区/块不受该开关影响
    vision::MapData m;
    vision::PathPlanner pp(m);
    pp.setRects({{1.2f, 0.9f, 1.5f, 1.1f, 0.0f, false}});   // 非核外扩禁区横跨腿
    CHECK(pp.planLeg(1.0f, 1.0f, 2.0f, 1.0f, 0.0f, false).size() == 1);  // 豁免腿直连穿过
    CHECK(pp.planLeg(1.0f, 1.0f, 2.0f, 1.0f, 0.0f, true).size() > 1);    // 正常腿绕行
    pp.setRects({{1.2f, 0.9f, 1.5f, 1.1f, 0.0f, true}});    // 同矩形改硬核
    CHECK(pp.planLeg(1.0f, 1.0f, 2.0f, 1.0f, 0.0f, false).size() > 1);   // core 豁免腿也查
}

TEST(astar_negative_dir_penalty_clamped) {
    // setDirPenalty 负值防御性钳到 0（负切换代价会破坏启发可容许性 → 次优解风险）：
    // penalty=-7 与 penalty=0 的绕行路径必须逐点一致
    vision::MapData m;
    vision::PathPlanner pp(m);
    pp.setBlocks({{0.14f, 1.80f}});
    const auto zero = pp.planLeg(0.14f, 2.20f, 0.14f, 1.20f, 1.5707963f);
    CHECK(zero.size() > 1);
    pp.setDirPenalty(-7.0f);
    const auto neg = pp.planLeg(0.14f, 2.20f, 0.14f, 1.20f, 1.5707963f);
    CHECK(zero.size() == neg.size());
    for (size_t i = 0; i < zero.size() && i < neg.size(); ++i) {
        CHECK_NEAR(zero[i].first, neg[i].first, 1e-6);
        CHECK_NEAR(zero[i].second, neg[i].second, 1e-6);
    }
}

TEST(astar_duplicate_blocks_no_crash) {
    // 重复块注入：与单块行为逐点一致（重复项不放大禁区），不崩溃
    vision::MapData m;
    vision::PathPlanner pp(m);
    pp.setBlocks({{0.14f, 1.80f}});
    const auto single = pp.planLeg(0.14f, 2.20f, 0.14f, 1.20f, 1.5707963f);
    std::vector<vision::BlockObstacle> many(50, vision::BlockObstacle{0.14f, 1.80f});
    pp.setBlocks(many);
    const auto dup = pp.planLeg(0.14f, 2.20f, 0.14f, 1.20f, 1.5707963f);
    CHECK(dup.size() == single.size() && dup.size() > 1);
    for (size_t i = 0; i < dup.size() && i < single.size(); ++i) {
        CHECK_NEAR(dup[i].first, single[i].first, 1e-6);
        CHECK_NEAR(dup[i].second, single[i].second, 1e-6);
    }
}

// ================= PID =================

TEST(pid_clamp_and_limits) {
    vision::PidConfig c;
    c.kp = 1.0f; c.out_min = -0.1f; c.out_max = 0.1f; c.i_max = 0;
    vision::Pid pid(c);
    CHECK_NEAR(pid.step(1.0f, 0.01f), 0.1f, 1e-6);    // kp*e=1 被限到 0.1
    CHECK_NEAR(pid.step(-5.0f, 0.01f), -0.1f, 1e-6);  // 负向限幅
}

TEST(pid_integral_windup_clamped) {
    vision::PidConfig c;
    c.kp = 0.0f; c.ki = 1.0f; c.out_min = -10.0f; c.out_max = 10.0f; c.i_max = 0.5f;
    vision::Pid pid(c);
    for (int i = 0; i < 200; ++i) pid.step(1.0f, 0.01f);   // 想积 2.0，必须被钳在 0.5
    CHECK_NEAR(pid.integral(), 0.5f, 1e-6);
    CHECK_NEAR(pid.step(1.0f, 0.01f), 0.5f, 1e-6);          // 纯 ki 时输出=积分
    pid.reset();
    CHECK_NEAR(pid.integral(), 0.0f, 1e-6);
}

// ================= 一阶惯性（sim 与主程序共享的模型）=================

TEST(first_order_step_response) {
    // τ=0.05, dt=0.005：一步增益 = 1-e^(-0.1) ≈ 0.09516
    CHECK_NEAR(vision::firstOrderStep(1.0, 0.0, 0.05, 0.005), 0.0951626, 1e-4);
    // dt = 10τ：精确解恒稳定（欧拉近似此时会发散，这就是用精确离散解的原因）
    CHECK_NEAR(vision::firstOrderStep(1.0, 0.0, 0.05, 0.5), 0.9999546, 1e-4);
    // τ=0 退化为直接跟随
    CHECK_NEAR(vision::firstOrderStep(3.0, 1.0, 0.0, 0.1), 3.0, 1e-9);
}

// ================= 角度归一化 =================

TEST(angle_wrap_basic) {
    CHECK_NEAR(vision::angleWrap(3.2f), 3.2f - float(2 * M_PI), 1e-5);   // >π 归到负
    CHECK_NEAR(vision::angleWrap(-3.2f), -3.2f + float(2 * M_PI), 1e-5); // <-π 归到正
    CHECK_NEAR(vision::angleWrap(0.5f), 0.5f, 1e-6);
    CHECK_NEAR(vision::angleWrap(float(M_PI) + 0.1f), -float(M_PI) + 0.1f, 1e-5);
}

// ================= ClockSync（决策 #21 双钟对齐）=================

TEST(clocksync_min_filter) {
    vision::ClockSync cs;
    // 到达延迟只会让 offset 样本偏大 → 估计值应收敛到最小样本
    // 样本 = pi_now − ts·1e-6，pi_now 里要含 ts 本身（延迟是 pi_now 超出真实时刻的部分）
    const double true_off = 100.0;
    cs.onSample(true_off + 0.005, 0);                    // 样本 100.005（抖动 5ms）
    cs.onSample(true_off + 0.001 + 0.005, 5000);         // 样本 100.001（1ms）
    cs.onSample(true_off + 0.003 + 0.010, 10000);        // 样本 100.003（不应拉高估计）
    CHECK_NEAR(cs.offset(), true_off + 0.001, 1e-9);
    CHECK_NEAR(cs.toPi(2000), true_off + 0.001 + 0.002, 1e-9);
    CHECK(cs.jitter() >= 0.0);
}

TEST(clocksync_first_sample_is_offset) {
    vision::ClockSync cs;
    cs.onSample(7.25, 123456);
    CHECK_NEAR(cs.offset(), 7.25 - 0.123456, 1e-9);
    CHECK(cs.ready());
}

// ================= 遥测 NDJSON =================

TEST(telemetry_ndjson_lines) {
    const std::string path = "/tmp/vision_telemetry_test.ndjson";
    vision::Telemetry t;
    CHECK(t.open(path));
    const float pts[4] = {1.0f, 0.0f, 1.0f, 0.5f};
    t.mapPoints(pts, 2);
    t.path(0.05, pts, 2);                        // M1.5c 规划路径行
    t.target(0.06, 1.0f, 0.5f, 1.5708f);         // M1.5c 当前目标行
    const int16_t w[4] = {100, -100, 100, -100};
    t.cmd(0.1, 1, w);
    t.pose(0.2, 5.2, 0.5f, 0.25f, 0.01f, 0.1f, 0.0f, 0.0f);
    t.sensor(0.3, w);
    t.event(0.4, "tx_off");
    t.close();

    std::ifstream f(path);
    CHECK(f.good());
    std::string line;
    int n = 0;
    bool has_path = false, has_target = false;
    while (std::getline(f, line)) {
        ++n;
        CHECK(line.front() == '{' && line.back() == '}');
        CHECK(line.find("\"type\":\"") != std::string::npos);
        if (line.find("\"type\":\"path\"") != std::string::npos) {
            has_path = true;
            CHECK(line.find("\"pts\":[[1.0000,0.0000],[1.0000,0.5000]]") != std::string::npos);
        }
        if (line.find("\"type\":\"target\"") != std::string::npos) {
            has_target = true;
            CHECK(line.find("\"x\":1.0000") != std::string::npos);
            CHECK(line.find("\"th\":1.5708") != std::string::npos);
        }
    }
    CHECK(n == 7);
    CHECK(has_path && has_target);
    std::remove(path.c_str());
}

// ---- 速度剖面默认值契约（2026-12-06 CLI 化回归锚）：PlannerLimits 各默认值与
// M1 基线逐位一致——任何人改默认值都会在此显式失败，防止"默认基线漂移"式回归。
TEST(planner_limits_defaults_unchanged) {
    const vision::PlannerLimits lim{};
    CHECK_NEAR(lim.v_max, 0.30f, 1e-6f);        // = V_MAX_MPS（config.h）
    CHECK_NEAR(lim.kp_xy, 1.0f, 1e-6f);
    CHECK_NEAR(lim.kp_th, 2.0f, 1e-6f);
    CHECK_NEAR(lim.deadzone_m, 0.002f, 1e-6f);
    CHECK_NEAR(lim.arrive_m, 0.005f, 1e-6f);
    CHECK_NEAR(lim.via_arrive_m, 0.015f, 1e-6f);
    CHECK_NEAR(lim.arrive_th, 0.05f, 1e-6f);
    CHECK_NEAR(lim.hold_s, 0.2f, 1e-6f);
    CHECK_NEAR(lim.acc_lin, 0.35f, 1e-6f);      // 决策 #43 原 constexpr 值
    CHECK_NEAR(lim.acc_ang, 2.0f, 1e-6f);
}

// ---- 双起点速度参数档位文件解析（2026-12-07）----
TEST(speed_profile_file_parse_comments) {
    const char* path = "/tmp/test_speed_profile_parse.txt";
    {
        std::ofstream f(path);
        f << "# 档位注释\n\n  v_max: 0.25   # 行内注释\nhold: 0.1\nacc_lin: 0.4\n";
    }
    std::unordered_map<std::string, float> out;
    std::string err;
    CHECK(vision::loadKeyFloatFile(path, out, err));
    CHECK(err.empty());
    CHECK(out.size() == 3);
    CHECK_NEAR(out["v_max"], 0.25f, 1e-6f);
    CHECK_NEAR(out["hold"], 0.1f, 1e-6f);
    CHECK_NEAR(out["acc_lin"], 0.4f, 1e-6f);
    std::remove(path);
}

TEST(speed_profile_file_rejects_invalid) {
    const char* path = "/tmp/test_speed_profile_bad.txt";
    {
        std::ofstream f(path);
        f << "v_max: -0.2\n";   // 负值非法（会让限幅下限反过来）
    }
    std::unordered_map<std::string, float> out;
    std::string err;
    CHECK(!vision::loadKeyFloatFile(path, out, err));
    CHECK(!err.empty());
    {
        std::ofstream f(path);
        f << "v_max = 0.2\n";    // 缺冒号
    }
    CHECK(!vision::loadKeyFloatFile(path, out, err));
    CHECK(!err.empty());
    std::remove(path);
}

// ================= 入口 =================

int main() {
    for (const auto& tc : tests()) {
        const int before = g_fails;
        std::printf("[ RUN  ] %s\n", tc.name);
        tc.fn();
        std::printf(g_fails == before ? "[  OK  ] %s\n" : "[ FAIL ] %s\n", tc.name);
    }
    std::printf("==== M1 单元测试: %d 项检查 / %d 失败 ====\n", g_checks, g_fails);
    return g_fails == 0 ? 0 : 1;
}
