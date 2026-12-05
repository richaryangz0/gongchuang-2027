// astar_bench.cpp —— A* 平移方向切换代价对比实验（2026-12-05，时间代价实验 P0）
//
// 目的：量化"平移方向切换代价"（pathplanner.h setDirPenalty）对任务动线估计时间的
//   影响——距离代价 vs 时间代价，同一批腿、同一口径对比。
//
// 口径（与 vision_main.cpp 一致，复制处标注，主程序改动需同步）：
//   - field_rects 四矩形同表（转盘跑道/粗板外扩/暂存板外扩/真盘硬核，决策 #42）；
//   - collectLegs 同逻辑（TRANSLATE 腿 + SPIN 激光摆动 0.14 杆臂）；
//   - planLeg 同调用（with_rects = !rect_exempt）。
//
// 估计时间模型（麦轮运动学，参数可调）：
//   平移方向与航向夹角 φ 的可达速度  v(φ) = v_max / (|cosφ| + |sinφ| / lat_ratio)
//     —— φ=0 纵向 = v_max；φ=90° 横向 = v_max·lat_ratio；lat_ratio=1 为各向同性。
//   每次平移方向切换（折线夹角 > 10°）额外耗时 t_switch（减速→换向→加速，
//   P 环逐点跟踪在拐点处固有降速的等效时间）。
//   估计时间 = Σ 段长/v(φ) + Σ 换向·t_switch。仿真对拍口径（est-truth）不在此列，
//   本工具只做"规划层相对比较"，绝对值不代表真机。
//
// 用法：
//   ./astar_bench [--map config/map_field.yaml] [--zone 1|2] [--stations a,b,c]
//                 [--block x,y ...]（可重复） [--v-max 0.2] [--lat-ratio 1.0]
//                 [--t-switch 0.15] [--penalty 0,3,6]     # 单位：等效格（0=基线）
//
// 退出码 0=全部成功规划；1=地图/骨架失败；2=存在无路腿（此时对比无意义）。
#include <vision/map.h>
#include <vision/pathplanner.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

using namespace vision;

namespace {

constexpr float kPi = 3.14159265f;

// 与 vision_main.cpp collectLegs 同逻辑（复制口径；主程序若改需同步）
struct LegRef { float sx, sy, gx, gy, theta; bool with_rects; };

std::vector<LegRef> collectLegs(const MapData& map) {
    std::vector<LegRef> legs;
    float lx = map.initial_pose.x, ly = map.initial_pose.y, lth = map.initial_pose.theta;
    for (const auto& w : map.waypoints) {
        if (w.motion == Motion::TRANSLATE) {
            legs.push_back({lx, ly, w.x, w.y, w.theta, !w.rect_exempt});
            lx = w.x; ly = w.y; lth = w.theta;
        } else if (w.motion == Motion::SPIN) {
            lx += 0.14f * (std::cos(w.theta) - std::cos(lth));
            ly += 0.14f * (std::sin(w.theta) - std::sin(lth));
            lth = w.theta;
        } else {   // AUTO：位置直接跳到终点
            lx = w.x; ly = w.y; lth = w.theta;
        }
    }
    return legs;
}

struct LegMetrics { float length = 0; int switches = 0; float time_s = 0; };

// 折线（含起点）的 长度 / 换向数 / 估计时间
LegMetrics measure(const std::vector<std::pair<float, float>>& path, float sx, float sy,
                   float theta, float v_max, float lat_ratio, float t_switch) {
    LegMetrics m;
    std::vector<std::pair<float, float>> pts;
    pts.reserve(path.size() + 1);
    pts.push_back({sx, sy});
    for (const auto& p : path) pts.push_back(p);
    const float c0 = std::cos(theta), s0 = std::sin(theta);
    float prevAng = 0;
    bool hasPrev = false;
    for (size_t i = 1; i < pts.size(); ++i) {
        const float dx = pts[i].first - pts[i - 1].first;
        const float dy = pts[i].second - pts[i - 1].second;
        const float len = std::sqrt(dx * dx + dy * dy);
        if (len < 1e-9f) continue;
        m.length += len;
        const float ang = std::atan2(dy, dx);
        if (hasPrev) {
            float d = std::fabs(ang - prevAng);
            if (d > kPi) d = 2 * kPi - d;
            if (d > 10.0f * kPi / 180.0f) { ++m.switches; m.time_s += t_switch; }
        }
        // φ = 平移方向与航向的夹角（0~90°，方向无关）
        const float dot = std::cos(ang) * c0 + std::sin(ang) * s0;
        const float cross = -std::sin(ang) * c0 + std::cos(ang) * s0;
        const float phi = std::atan2(std::fabs(cross), std::fabs(dot));
        const float v = v_max / (std::fabs(std::cos(phi)) + std::fabs(std::sin(phi)) / lat_ratio);
        m.time_s += len / v;
        prevAng = ang;
        hasPrev = true;
    }
    return m;
}

std::vector<float> parseFloatList(const char* s) {
    std::vector<float> out;
    std::string cur;
    for (const char* p = s; ; ++p) {
        if (*p == ',' || *p == '\0') {
            if (!cur.empty()) { out.push_back(float(std::atof(cur.c_str()))); cur.clear(); }
            if (*p == '\0') break;
        } else cur += *p;
    }
    return out;
}

} // namespace

int main(int argc, char** argv) {
    std::string map_file = "config/map_field.yaml";
    int zone = 1;
    std::vector<std::string> stations;
    std::vector<std::pair<float, float>> blocks;
    float v_max_arg = -1.0f, lat_ratio = 1.0f, t_switch = 0.15f;
    std::vector<float> penalties{0.0f, 3.0f, 6.0f};

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto need = [&](const char* name) -> const char* {
            if (i + 1 >= argc) { std::fprintf(stderr, "缺少 %s 的值\n", name); std::exit(1); }
            return argv[++i];
        };
        if (a == "--map") map_file = need("--map");
        else if (a == "--zone") zone = std::atoi(need("--zone"));
        else if (a == "--stations") {
            const std::string s = need("--stations");
            std::string cur;
            for (const char* p = s.c_str(); ; ++p) {
                if (*p == ',' || *p == '\0') {
                    if (!cur.empty()) { stations.push_back(cur); cur.clear(); }
                    if (*p == '\0') break;
                } else cur += *p;
            }
        }
        else if (a == "--block") {
            const std::string s = need("--block");
            const auto xy = parseFloatList(s.c_str());
            if (xy.size() != 2) { std::fprintf(stderr, "--block 需要 x,y\n"); return 1; }
            blocks.push_back({xy[0], xy[1]});
        }
        else if (a == "--v-max") v_max_arg = float(std::atof(need("--v-max")));
        else if (a == "--lat-ratio") lat_ratio = float(std::atof(need("--lat-ratio")));
        else if (a == "--t-switch") t_switch = float(std::atof(need("--t-switch")));
        else if (a == "--penalty") penalties = parseFloatList(need("--penalty"));
        else { std::fprintf(stderr, "未知参数 %s\n", a.c_str()); return 1; }
    }

    MapData map;
    std::string err;
    if (!loadMapFile(map_file, map, err)) { std::fprintf(stderr, "地图加载失败: %s\n", err.c_str()); return 1; }
    if (!selectStartZone(map, zone, err)) { std::fprintf(stderr, "出发点选择失败: %s\n", err.c_str()); return 1; }
    const bool ok_skel = stations.empty() ? buildMissionSkeleton(map, zone, err)
                                          : buildMissionSkeleton(map, zone, stations, err);
    if (!ok_skel) { std::fprintf(stderr, "骨架组装失败: %s\n", err.c_str()); return 1; }

    float v_max = v_max_arg;
    if (v_max < 0) {                       // 缺省读地图 params.v_max
        const auto it = map.params.find("v_max");
        v_max = (it != map.params.end()) ? it->second : 0.2f;
    }

    // 与 vision_main.cpp field_rects 同表（复制口径；决策 #42）
    const std::vector<RectObstacle> field_rects = {
        {0.90f, 2.27f, 1.50f, 2.40f, 0.0f},              // 转盘跑道（胶囊真形外接矩形，保守）
        {0.86f, -0.05f, 1.54f, 0.20f, 0.0f},             // 粗加工板外扩 5cm
        {2.20f, 0.86f, 2.45f, 1.54f, 0.0f},              // 暂存板外扩 5cm
        {1.05f, 2.32f, 1.35f, 2.40f, 0.02f, true},       // 转盘真盘硬核（豁免腿仍查，20mm）
    };

    const auto legs = collectLegs(map);
    std::printf("==== A* 方向代价对比实验 ====\n");
    std::printf("zone=%d 腿数=%zu 块=%zu v_max=%.2f lat_ratio=%.2f t_switch=%.2fs\n",
                zone, legs.size(), blocks.size(), v_max, lat_ratio, t_switch);
    std::printf("penalty 单位=等效格（1 格 = %.3fs）\n\n", 0.01f / v_max);

    struct Result { float pen; float length; int switches; float time_s; int n_astar; };
    std::vector<Result> results;
    bool any_fail = false;

    for (const float pen : penalties) {
        PathPlanner pp(map);
        pp.setRects(field_rects);
        if (!blocks.empty()) {
            std::vector<BlockObstacle> bl;
            bl.reserve(blocks.size());
            for (const auto& b : blocks) bl.push_back({b.first, b.second});
            pp.setBlocks(bl);
        }
        pp.setDirPenalty(pen);

        LegMetrics tot;
        int n_astar = 0;
        std::printf("---- penalty = %.2f 格（=%.3fs）----\n", pen, pen * 0.01f / v_max);
        for (size_t i = 0; i < legs.size(); ++i) {
            const LegRef& L = legs[i];
            const auto path = pp.planLeg(L.sx, L.sy, L.gx, L.gy, L.theta, L.with_rects);
            if (path.empty()) {
                std::printf("[腿 %2zu] (%.2f,%.2f)->(%.2f,%.2f)  无路!\n",
                            i, L.sx, L.sy, L.gx, L.gy);
                any_fail = true;
                continue;
            }
            const auto m = measure(path, L.sx, L.sy, L.theta, v_max, lat_ratio, t_switch);
            tot.length += m.length;
            tot.switches += m.switches;
            tot.time_s += m.time_s;
            if (path.size() > 1) {         // A* 参与的腿：打印明细
                ++n_astar;
                std::printf("[腿 %2zu] A*途经点=%zu 长度=%.3fm 换向=%d 估计耗时=%.2fs\n",
                            i, path.size(), m.length, m.switches, m.time_s);
            }
        }
        std::printf("小计: 总长=%.3fm 总换向=%d A*腿=%zu/%zu 总估计时间=%.2fs\n\n",
                    tot.length, tot.switches, size_t(n_astar), legs.size(), tot.time_s);
        results.push_back({pen, tot.length, tot.switches, tot.time_s, n_astar});
    }

    // ---- 相对基线（penalty=0）比较 ----
    if (!results.empty() && results[0].pen == 0.0f) {
        const Result& base = results[0];
        std::printf("==== 相对基线（距离代价 penalty=0） ====\n");
        for (size_t i = 1; i < results.size(); ++i) {
            const Result& r = results[i];
            const float dT = r.time_s - base.time_s;
            std::printf("penalty=%.1f 格: 时间 %+.2fs (%+.1f%%)  长度 %+.3fm  换向 %+d  A*腿 %d→%d\n",
                        r.pen, dT, base.time_s > 1e-6f ? 100.0f * dT / base.time_s : 0.0f,
                        r.length - base.length, r.switches - base.switches,
                        base.n_astar, r.n_astar);
        }
    }
    return any_fail ? 2 : 0;
}
