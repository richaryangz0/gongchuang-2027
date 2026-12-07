// vision_main.cpp —— M1 全链路主程序：SerialNode + FusionNode + (PlannerNode) + 遥测
//
// 典型跑法（T1，先起 sim 再起主程序）：
//   ./build/sim_f407 --duration 12 --truth-file /tmp/t1.csv --pty-file /tmp/pty.txt &
//   ./build/vision_main --device "$(cat /tmp/pty.txt)" --mode manual --vx 0.2 --time 10 --telemetry /tmp/t1.ndjson --truth /tmp/t1.csv
//
// M1.5b 两出发点骨架验证（sim 初始位姿要配 --pose 同一出发点）：
//   ./build/sim_f407 --duration 90 --pose 0.14,0.28,1.5708 --truth-file /tmp/z2.csv --pty-file /tmp/pty.txt &
//   ./build/vision_main --device "$(cat /tmp/pty.txt)" --mode plan --zone 2 --time 90 --truth /tmp/z2.csv
// zone1 出发段为倒车腿（M1.5b-r1）：保持 θ=+90° 直接后退扫 QR，全程无掉头。
//
// M1.5c 实时图（PC 上位机，另开终端）：
//   ./build/vision_main ... --tcp-port 9000 ...
//   python3 tools/pc_viewer.py --port 9000          # PIL 实时渲染，eog 看 build/viewer.png
//
// 关键事件日志（赛后回放，docs/关键事件日志格式.md）：
//   ./build/vision_main ... --log /tmp/z2.evlog --log-hz 10 --truth /tmp/z2.csv
//   ./build/evlog_replay --log /tmp/z2.evlog --report
//   ./build/evlog_replay --log /tmp/z2.evlog --play --port 9001
//
// 模式：idle(发停指令喂狗) / manual(匀速直行) / plan(航点闭环) / watchdog(1s 后彻底哑火测对端看门狗)
#include <vision/config.h>
#include <vision/evlog.h>
#include <vision/fusion_node.h>
#include <vision/mailbox.h>
#include <vision/map.h>
#include <vision/messages.h>
#include <vision/obs_node.h>
#include <vision/planner_node.h>
#include <vision/serial_node.h>
#include <vision/servo.h>
#include <vision/telemetry.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

using namespace vision;
using clock_ = std::chrono::steady_clock;

namespace {

volatile std::sig_atomic_t g_run = 1;
void onSig(int) { g_run = 0; }

double nowSec() {
    return std::chrono::duration<double>(clock_::now().time_since_epoch()).count();
}

struct Args {
    std::string device;        // --device
    std::string mode = "idle"; // --mode
    double time_s = 10;        // --time
    double vx = 0;             // --vx（manual 用）
    std::string map_file;      // --map（plan 用）
    int zone = 0;              // --zone 1|2（plan 用：选出发点，缺省 0=未选）
    std::string telemetry;     // --telemetry
    std::string log_file;      // --log（关键事件日志，docs/关键事件日志格式.md）
    int log_hz = 10;           // --log-hz 位姿/指令日志采样上限（10=约 1MB/10min，100=严格复现）
    std::string truth;         // --truth（对拍）
    int pose_hz = 50;          // --pose-hz 遥测采样
    int tcp_port = 0;          // --tcp-port（M1.5c：TCP NDJSON 推流，PC 上位机连此端口看实时图）
    int obs_port = 0;          // --obs-port（V2：视觉观测 TCP 监听，0=关；top 相机用 6000）
    double servo_tol = 1.0;    // --servo-tol 径向误差阈值 px
    double servo_timeout_s = 0.5;  // --servo-timeout 没有新 grasp 就超时
    std::vector<std::pair<float, float>> blocks;   // --block x,y（可重复，M1.7 A* 避障注入）
    std::string random_spec;                       // --block random:N[:seed]（决策 #49 随机撒块，
                                                   //   骨架组装后用真规划器展开为具体块位）
    bool dump_blocks = false;                      // --dump-blocks：只展开并打印块位（x,y 每行）后退出
    std::vector<std::string> stations;             // --stations a,b,c（决策 #47 通用启动模式：
    // ---- 速度剖面 CLI 调参（2026-12-06：真机/现场调参不重编译）----
    // 缺省 -1 = 不覆盖（保持 map.params 与编译期默认）。正值才生效，负值/0 静默忽略。
    double v_max = -1;             // --v-max 限速 m/s（优先级：CLI > 地图 > 默认）
    double kp_xy = -1;             // --kp-xy 直行速度 P 增益（1/s）
    double hold_s = -1;            // --hold 到位需持续时长 s（每个航点停移计时）
    double arrive_m = -1;          // --arrive 到位距离阈值 m
    double via_arrive_m = -1;      // --via-arrive A* 子点切换半径 m（不停车）
    double acc_lin = -1;           // --acc-lin 线加速度限幅 m/s²
    double acc_ang = -1;           // --acc-ang 角加速度限幅 rad/s²
    std::string profile;           // --profile z1|z2：双起点速度参数档位（从 config/ 加载）
    std::string profile_file;      // --profile-file 显式指定档位文件（覆盖自动定位）
                                                   //   用户手动编排工位序列测鲁棒性；缺省=固定任务）
};

Args parseArgs(int argc, char** argv) {
    Args a;
    auto need = [&](int& i) { return (i + 1 < argc) ? argv[++i] : ""; };
    for (int i = 1; i < argc; ++i) {
        const std::string s = argv[i];
        if      (s == "--device")    a.device = need(i);
        else if (s == "--mode")      a.mode = need(i);
        else if (s == "--time")      a.time_s = std::atof(need(i));
        else if (s == "--vx")        a.vx = std::atof(need(i));
        else if (s == "--map")       a.map_file = need(i);
        else if (s == "--zone")      a.zone = std::atoi(need(i));
        else if (s == "--telemetry") a.telemetry = need(i);
        else if (s == "--log")       a.log_file = need(i);
        else if (s == "--log-hz")    a.log_hz = std::atoi(need(i));
        else if (s == "--tcp-port")  a.tcp_port = std::atoi(need(i));
        else if (s == "--obs-port")  a.obs_port = std::atoi(need(i));
        else if (s == "--servo-tol") a.servo_tol = std::atof(need(i));
        else if (s == "--servo-timeout") a.servo_timeout_s = std::atof(need(i));
        else if (s == "--v-max")      a.v_max = std::atof(need(i));
        else if (s == "--kp-xy")      a.kp_xy = std::atof(need(i));
        else if (s == "--hold")       a.hold_s = std::atof(need(i));
        else if (s == "--arrive")     a.arrive_m = std::atof(need(i));
        else if (s == "--via-arrive") a.via_arrive_m = std::atof(need(i));
        else if (s == "--acc-lin")    a.acc_lin = std::atof(need(i));
        else if (s == "--acc-ang")    a.acc_ang = std::atof(need(i));
        else if (s == "--profile")    a.profile = need(i);
        else if (s == "--profile-file") a.profile_file = need(i);
        else if (s == "--truth")     a.truth = need(i);
        else if (s == "--pose-hz")   a.pose_hz = std::atoi(need(i));
        else if (s == "--block") {   // M1.7：世界系块心 "x,y"（40×40 足迹，可重复）
            const std::string v = need(i);
            if (v.rfind("random:", 0) == 0) {   // 决策 #49：random:N[:seed] 骨架后展开
                if (!a.random_spec.empty()) {
                    std::fprintf(stderr, "--block random: 只能给一次\n");
                    std::exit(2);
                }
                a.random_spec = v;
                continue;
            }
            const auto comma = v.find(',');
            if (comma == std::string::npos) {
                std::fprintf(stderr, "--block 需要 x,y 或 random:N[:seed] 格式 -> %s\n", v.c_str());
                std::exit(2);
            }
            a.blocks.emplace_back(float(std::atof(v.substr(0, comma).c_str())),
                                  float(std::atof(v.substr(comma + 1).c_str())));
        }
        else if (s == "--dump-blocks") a.dump_blocks = true;
        else if (s == "--stations") {   // 决策 #47：工位名序列（逗号分隔，可配 --block 测鲁棒性）
            const std::string v = need(i);
            std::stringstream ss(v);
            std::string item;
            while (std::getline(ss, item, ',')) {
                // 去空白（容忍 "coarse1, store2" 写法）
                const auto a0 = item.find_first_not_of(" \t");
                const auto a1 = item.find_last_not_of(" \t");
                if (a0 != std::string::npos)
                    a.stations.push_back(item.substr(a0, a1 - a0 + 1));
            }
            if (a.stations.empty()) {
                std::fprintf(stderr, "--stations 需要逗号分隔的工位名，如 coarse2,store2\n");
                std::exit(2);
            }
        }
        else { std::fprintf(stderr, "未知参数: %s\n", s.c_str()); std::exit(2); }
    }
    if (a.device.empty() && !a.dump_blocks) {
        std::fprintf(stderr, "缺 --device /dev/pts/N（sim_f407 启动时打印）\n");
        std::exit(2);
    }
    return a;
}

// ---- 真值 CSV 对拍：t_us,x,y,theta,... ----
struct TruthRow { double t; float x, y, th; };

bool loadTruth(const std::string& path, std::vector<TruthRow>& out) {
    std::FILE* f = std::fopen(path.c_str(), "r");
    if (!f) return false;
    char line[256];
    // 跳过表头
    if (!std::fgets(line, sizeof line, f)) { std::fclose(f); return false; }
    while (std::fgets(line, sizeof line, f)) {
        unsigned long long us; double x, y, th, vx, vy, w; int wd;
        if (std::sscanf(line, "%llu,%lf,%lf,%lf,%lf,%lf,%lf,%d",
                        &us, &x, &y, &th, &vx, &vy, &w, &wd) == 8)
            out.push_back({us * 1e-6, float(x), float(y), float(th)});
    }
    std::fclose(f);
    return true;
}

// 按时间二分 + 线性插值取真值（t 必须落在记录范围内才插，端点外取最近）
TruthRow truthAt(const std::vector<TruthRow>& tv, double t) {
    size_t lo = 0, hi = tv.size() - 1;
    if (t <= tv[lo].t) return tv[lo];
    if (t >= tv[hi].t) return tv[hi];
    while (hi - lo > 1) {
        const size_t mid = (lo + hi) / 2;
        (tv[mid].t <= t ? lo : hi) = mid;
    }
    const double a = (t - tv[lo].t) / (tv[hi].t - tv[lo].t);
    return {t,
            float(tv[lo].x + a * (tv[hi].x - tv[lo].x)),
            float(tv[lo].y + a * (tv[hi].y - tv[lo].y)),
            float(tv[lo].th + a * (tv[hi].th - tv[lo].th))};
}

void reportCompare(const std::vector<TruthRow>& tv, const std::vector<TruthRow>& est) {
    if (tv.size() < 2 || est.empty()) {
        std::printf("对拍：数据不足（truth=%zu est=%zu），跳过\n", tv.size(), est.size());
        return;
    }
    double sum2 = 0, maxe = 0;
    size_t n = 0;
    const TruthRow* last_in_range = nullptr;   // 终点取"落在真值范围内的最后样本"，避免钳位假误差
    for (const auto& e : est) {
        if (e.t < tv.front().t || e.t > tv.back().t) continue;
        const TruthRow r = truthAt(tv, e.t);
        const double err = std::hypot(e.x - r.x, e.y - r.y);
        sum2 += err * err;
        if (err > maxe) maxe = err;
        last_in_range = &e;
        ++n;
    }
    if (!n || !last_in_range) { std::printf("对拍：样本未落在真值时间范围内，跳过\n"); return; }
    const TruthRow last_true = truthAt(tv, last_in_range->t);
    std::printf("对拍: 样本=%zu 位置RMS=%.4fm 最大=%.4fm | 终点: est=(%.4f,%.4f) true=(%.4f,%.4f) 误差=%.4fm\n",
                n, std::sqrt(sum2 / n), maxe, last_in_range->x, last_in_range->y,
                last_true.x, last_true.y,
                std::hypot(last_in_range->x - last_true.x, last_in_range->y - last_true.y));
}

// ---- 随机撒块（决策 #49）：候选来自骨架腿，可行性用真规划器验证 ----
// d-T20 用户实测教训：旧"外围候选带"为防封死站点，把所有靠近路径的位置全部排除，
// 结果块落点离所有骨架腿 ≥0.25m——A* 根本不需要绕，"测不到算法"（用户："块都放在
// 我不经过的路线上面""这是偷懒"）。新口径反过来：**候选必须骑在路径上**（沿腿线取点，
// 侧偏 |d| ≤ 0.12 < 0.18 = 车半宽+块有效半边 → 必挡直连），再用 PathPlanner 逐腿验证
// "该腿确实产生绕障子航点、且全部腿（含豁免腿）仍可绕通"——只保留真影响路径且绕得开
// 的位置；多块组合在累积块集上整体验证（逐步贪心），避免并排夹死走廊。

struct LegRef {
    float sx, sy, gx, gy, theta;
    bool with_rects;
};

// 骨架腿集合（起点=上一位置；AUTO 直接跳到终点）。SPIN 原地转身：车中心不动，但
// 激光（=车前缘参考点，所有航点坐标都是激光语义）绕中心摆 0.14·(新朝向 − 旧朝向)
//  ——漏掉这个摆动会让转身后的腿起点错位（d-T21 实测：raw_spin 转身后激光
//  (1.20,2.15)→(1.20,1.87)，若仍按 2.15 起算，起点落在转盘跑道膨胀带内 → A* 起点
//  四周全禁、无法出格 → 该腿判"无路"，基线就误报封死）。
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

// 块位物理合法性：场内留边 / 不压禁行区本体 / 不压板本体 / 不压转盘 / 不压启停区
bool blockPlaceLegal(const MapData& map, float bx, float by) {
    if (bx < 0.06f || bx > 2.34f || by < 0.06f || by > 2.34f) return false;
    auto inRect = [&](float x0, float y0, float x1, float y1, float pad) {
        return bx > x0 - pad && bx < x1 + pad && by > y0 - pad && by < y1 + pad;
    };
    for (const auto& f : map.forbidden)
        if (inRect(f.x0, f.y0, f.x1, f.y1, 0.03f)) return false;
    if (inRect(0.91f, 0.0f, 1.49f, 0.15f, 0.03f)) return false;    // 粗加工板本体（平面地标，不放块）
    if (inRect(2.25f, 0.91f, 2.40f, 1.49f, 0.03f)) return false;   // 暂存板本体
    if (std::hypot(bx - 1.20f, by - 2.47f) < 0.18f) return false;  // 转盘（盘心在场外 y=2.47）
    if (bx < 0.30f && (by > 2.10f || by < 0.30f)) return false;    // 启停区
    return true;
}

std::vector<std::pair<float, float>> expandRandomBlocks(
        const MapData& map, const std::vector<RectObstacle>& rects,
        const std::string& spec, const std::vector<std::pair<float, float>>& explicit_blocks) {
    const std::string rs = spec.substr(std::string("random:").size());
    const auto colon = rs.find(':');
    const int want = std::atoi((colon == std::string::npos ? rs : rs.substr(0, colon)).c_str());
    const unsigned seed = (colon != std::string::npos)
        ? unsigned(std::strtoul(rs.substr(colon + 1).c_str(), nullptr, 10))
        : std::random_device{}();
    if (want <= 0) {
        std::fprintf(stderr, "random:N 的 N 必须 ≥1 -> %s\n", spec.c_str());
        std::exit(2);
    }

    // 1) 候选池：按腿分组。站位数**按腿长归一**（每 0.10m 一个，t∈[0.15,0.85]）——
    //    旧固定 15 站位让长腿候选虚多：6 种子 ×15 块统计里中轴长腿一条就吃 26/90≈29%
    //    （用户 d-T21："随机种子有倾向性"实锤）。侧偏 11 档（|d|≤0.15 步 0.03）保留——
    //    窄走廊（西廊激光自由带 24cm、中轴 6cm、南带 24cm）里"能挡路且绕得开"的
    //    可行 d 窗只有几 cm 宽（块禁带 36cm 比走廊宽），采样必须够细才碰得到（d-T21）。
    //    腿序 = 任务时序（collectLegs 顺序），轮转采样即"块沿任务全程铺开"。
    const std::vector<LegRef> legs = collectLegs(map);
    struct Cand { float x, y; size_t leg; };
    std::vector<std::vector<Cand>> byLeg(legs.size());
    std::vector<std::pair<float, float>> ends{{map.initial_pose.x, map.initial_pose.y}};
    for (const auto& L : legs) { ends.push_back({L.sx, L.sy}); ends.push_back({L.gx, L.gy}); }
    auto farFromEnds = [&](float bx, float by) {   // 端点保护区：车停在那里，块贴车不安全
        for (const auto& e : ends)
            if (std::hypot(bx - e.first, by - e.second) < 0.24f) return false;
        return true;
    };
    for (size_t li = 0; li < legs.size(); ++li) {
        const LegRef& L = legs[li];
        const float dx = L.gx - L.sx, dy = L.gy - L.sy;
        const float len = std::hypot(dx, dy);
        if (len < 0.30f) continue;                 // 对准微调段不做候选源
        const float nx = -dy / len, ny = dx / len;
        const int n_st = std::max(3, int(len / 0.10f));   // 站位 ∝ 腿长（0.10m 格）
        for (int ti = 0; ti < n_st; ++ti) {
            const float t = 0.15f + 0.70f * (float(ti) + 0.5f) / float(n_st);
            const float px = L.sx + dx * t, py = L.sy + dy * t;
            for (int di = -5; di <= 5; ++di) {
                const float d = di * 0.03f;
                const float bx = px + nx * d, by = py + ny * d;
                if (blockPlaceLegal(map, bx, by) && farFromEnds(bx, by))
                    byLeg[li].push_back({bx, by, li});
            }
        }
    }
    std::mt19937 rng(seed);
    size_t pool = 0;
    for (auto& v : byLeg) {   // 腿内 shuffle（腿间轮转用），统计候选总量
        std::shuffle(v.begin(), v.end(), rng);
        pool += v.size();
    }

    // 2) 贪心接受 + **腿间轮转**（round-robin：每轮从每条未耗尽的腿各取一个候选）——
    //    旧"全池 shuffle 后顺序遍历"接受块在腿间严重偏斜（长腿/开阔区吃掉大半），
    //    用户观感"块都堆在一段路/禁区缝里"；轮转 = 沿任务时序均匀铺开（d-T21）。
    //    源腿必须产生绕障（size>1，排除 0=封死/1=不影响）、全部腿必须可绕通（非空）。
    //    源腿先查——不挡路的候选在第一条腿就被拒，省掉其余网格。
    PathPlanner pp(map);
    pp.setRects(rects);
    std::vector<BlockObstacle> blk;
    for (const auto& b : explicit_blocks) blk.push_back({b.first, b.second});
    std::vector<std::pair<float, float>> out;
    size_t tried = 0, n_no_block = 0, n_sealed = 0, n_leg_blocked = 0;
    for (size_t r = 0; int(out.size()) < want; ++r) {
        bool exhausted = true;
        for (size_t li = 0; li < legs.size() && int(out.size()) < want; ++li) {
            if (r >= byLeg[li].size()) continue;
            exhausted = false;
            const Cand& c = byLeg[li][r];
            ++tried;
            blk.push_back({c.x, c.y});
            pp.setBlocks(blk);
            const LegRef& SRC = legs[c.leg];
            const auto sp = pp.planLeg(SRC.sx, SRC.sy, SRC.gx, SRC.gy, SRC.theta, SRC.with_rects);
            if (sp.empty()) { n_sealed++; blk.pop_back(); continue; }   // 源腿被封死
            if (sp.size() == 1) { n_no_block++; blk.pop_back(); continue; }  // 挡不住直连 → 无意义
            bool ok = true;
            for (size_t lj = 0; lj < legs.size(); ++lj) {
                if (lj == c.leg) continue;
                const LegRef& L = legs[lj];
                if (pp.planLeg(L.sx, L.sy, L.gx, L.gy, L.theta, L.with_rects).empty()) {
                    ok = false;
                    ++n_leg_blocked;
                    break;
                }
            }
            if (ok) {
                out.push_back({c.x, c.y});
                std::fprintf(stderr, "    [随机撒块] 接受 (%.2f,%.2f)：腿 %zu 绕障 %zu 点，其余 %zu 腿全可绕通\n",
                             c.x, c.y, c.leg, sp.size(), legs.size() - 1);
            } else {
                blk.pop_back();                                    // 回退：该候选不要
            }
        }
        if (exhausted) break;
    }
    std::fprintf(stderr, "[随机撒块] random:%d 种子=%u：候选池 %zu 个（%zu 腿轮转），试 %zu 个，接受 %zu 块"
                         "（拒因：不挡路 %zu / 封死源腿 %zu / 别的腿走不通 %zu）\n",
                 want, seed, pool, legs.size(), tried, out.size(), n_no_block, n_sealed, n_leg_blocked);
    if (int(out.size()) < want)
        std::fprintf(stderr, "    ⚠ 候选耗尽，只撒了 %zu/%d 块（能挡路且绕得通的合法位置就这么多）\n",
                     out.size(), want);
    return out;
}

} // namespace

int main(int argc, char** argv) {
    Args a = parseArgs(argc, argv);   // 非 const：随机撒块展开会向 a.blocks 追加块位（决策 #49）
    if (a.obs_port < 0 || a.obs_port > 65535) {
        std::fprintf(stderr, "--obs-port 必须在 0..65535（0=关闭）\n");
        return 2;
    }
    if (a.servo_tol <= 0.0 || a.servo_timeout_s <= 0.0) {
        std::fprintf(stderr, "--servo-tol/--servo-timeout 必须 > 0\n");
        return 2;
    }
    if (!a.profile.empty() && a.profile != "z1" && a.profile != "z2") {
        std::fprintf(stderr, "--profile 只能是 z1 或 z2（收到 %s）\n", a.profile.c_str());
        return 2;
    }
    std::signal(SIGINT, onSig);
    std::signal(SIGTERM, onSig);

    const bool is_plan = (a.mode == "plan");
    MapData map;
    std::unordered_map<std::string, float> profile_params;   // --profile 档位文件内容（空=未启用）
    if (is_plan) {
        std::string err;
        // 缺省地图：给了 --zone 用全局地图 map_field.yaml，否则保持旧 T5 航点图
        const std::string path = !a.map_file.empty() ? a.map_file
                               : a.zone ? "config/map_field.yaml" : "config/map_t5.yaml";
        if (!loadMapFile(path, map, err)) {
            std::fprintf(stderr, "地图加载失败: %s\n", err.c_str());
            return 1;
        }
        // 双起点速度参数档位（2026-12-07）：--profile z1|z2 从地图同目录自动定位
        // config/speed_profile_z1.txt / z2.txt；--profile-file 可显式指定任意路径。
        // 只读文本文件，现场改数值重启即可，无需重新编译。
        if (!a.profile.empty() || !a.profile_file.empty()) {
            std::string pf = a.profile_file;
            if (pf.empty()) {
                const size_t slash = path.find_last_of("/\\");
                const std::string dir = (slash == std::string::npos) ? "." : path.substr(0, slash);
                pf = dir + "/speed_profile_" + a.profile + ".txt";
            }
            if (!loadKeyFloatFile(pf, profile_params, err)) {
                std::fprintf(stderr, "参数档位加载失败: %s\n", err.c_str());
                return 1;
            }
            std::fprintf(stderr, "速度参数档位已加载: %s\n", pf.c_str());
        }
        // 出发区选择（决策 #34）：地图定义了 start_zone 就必须显式 --zone，错得响亮
        if (map.has_start[0] || map.has_start[1]) {
            if (a.zone != 1 && a.zone != 2) {
                std::fprintf(stderr, "地图含 start_zone1/2，必须用 --zone 1|2 选出发点\n");
                return 1;
            }
            if (!selectStartZone(map, a.zone, err)) {
                std::fprintf(stderr, "出发点选择失败: %s\n", err.c_str());
                return 1;
            }
            // 信息日志一律走 stderr：dump 模式的 stdout 必须只有块坐标行——
            // d-T21 事故：这行 printf 混进 dump 输出，run_sim.sh 把它当块透传，
            // atof 解析出幻影块 (0,2.4) 封死发车角 → 腿 0 全程保持。
            std::fprintf(stderr, "出发区 %d：初始位姿 (%.2f, %.2f, %.1f°)\n",
                         a.zone, map.initial_pose.x, map.initial_pose.y,
                         map.initial_pose.theta * 180.0 / 3.14159265358979);
        } else if (a.zone) {
            std::fprintf(stderr, "警告：--zone %d 被忽略（%s 未定义 start_zone）\n",
                         a.zone, path.c_str());
        }
        // M1.6 任务骨架（路线B + 决策 #45 直来直往 + #46 对准位 0.2 + #47 通用序列）：出发
        //   →qr_pre(内收10cm+东移10cm 斜腿)→qr(扫QR)→via_top→raw→raw_spin 转身→走廊下行
        //   对准线 y=0.20→粗加工组横移→出场窗(东→南落 pivot_se→转身→西)→暂存组纵移
        //   →(z1: pivot_n 转身→via_top / z2: pivot_s 转身→via_west→west_s)→贴角停车。
        // 转身只发生在扫掠核准的安全枢轴（决策 #35）；合法性由单测 mission_sweep_legal 锁定。
        // --stations 给定工位序列时按序列驱动（决策 #47，缺省 raw→coarse2→store2）。
        // 仅当地图没有显式航点时组装（T5 图不受影响）。
        if (map.waypoints.empty()) {
            if (map.stations.count("via_top") == 0) {
                std::fprintf(stderr, "地图无 waypoints 也无 via_top 经由点，无导航目标\n");
                return 1;
            }
            std::string seq_str;
            for (size_t i = 0; i < a.stations.size(); ++i)
                seq_str += (i ? "," : "") + a.stations[i];
            std::string skerr;
            if (!buildMissionSkeleton(map, a.zone, a.stations, skerr)) {
                std::fprintf(stderr, "骨架组装失败: %s\n", skerr.c_str());
                return 1;
            }
            std::fprintf(stderr, "骨架(路线B+直来直往+0.2对准): 出发→qr→via_top→raw→raw_spin转身→[%s]"
                                 "→出场窗→出发（%zu 点）\n",
                         seq_str.empty() ? "raw,coarse2,store2（缺省）" : seq_str.c_str(),
                         map.waypoints.size());
        }
        if (!map.waypoints.empty())
            std::fprintf(stderr, "地图: %zu 个航点，第一个 (%.2f, %.2f, %.2f)\n",
                         map.waypoints.size(), map.waypoints[0].x, map.waypoints[0].y,
                         map.waypoints[0].theta);
    }

    // 静态矩形禁区（决策 #42，2026-09-21 用户拍板"地标整体外扩 5cm 当禁区"）：
    // 转盘跑道外接矩形（盘心带 x∈[1.1,1.3] ⊕ r0.15 ⊕ 外扩 0.05，含盘心 ±10cm 浮动 → x∈[0.90,1.50]）、
    // 粗加工板 (0.91,0,1.49,0.15) 外扩 → (0.86,-0.05,1.54,0.20)、
    // 暂存板 (2.25,0.91,2.40,1.49) 外扩 → (2.20,0.86,2.45,1.54)。
    // 工位对准/抓取腿由 Waypoint.rect_exempt 豁免（前缘伸进外扩区是放置/抓取几何设计必然），
    // 但转盘真盘硬核 (1.05,2.32,1.35,2.40)（盘心带 x∈[1.05,1.35] 含 ±10cm 浮动、场内 y≥2.32）
    // core=true：豁免腿也查——撞盘 = 真碰（d-T15 块场景贴上边界北绕实证）。raw 停位方
    // y1=2.29 距硬核净 30mm，抓取不受影响。margin 20mm：A* 绕行贴裕量层走（同禁区 30mm
    // 教训），绕行贴真核下缘时车方北缘距真盘 ≥25mm，不再是 9mm 的贴盘穿行。
    // 一份定义两处共用：planner 注入 + 随机撒块候选项验（零漂移）。
    const std::vector<RectObstacle> field_rects = {
        {0.90f, 2.27f, 1.50f, 2.40f, 0.0f},              // 转盘跑道（胶囊真形的外接矩形，保守）
        {0.86f, -0.05f, 1.54f, 0.20f, 0.0f},             // 粗加工板外扩 5cm
        {2.20f, 0.86f, 2.45f, 1.54f, 0.0f},              // 暂存板外扩 5cm
        {1.05f, 2.32f, 1.35f, 2.40f, 0.02f, true},       // 转盘真盘硬核（豁免腿仍查，裕量 20mm）
    };

    // ---- 随机撒块展开（决策 #49）：骨架组装后立刻展开（需 waypoints 与禁区矩形）----
    if (!a.random_spec.empty()) {
        if (!is_plan) {
            std::fprintf(stderr, "--block random:N 只在 --mode plan 下有意义\n");
            return 1;
        }
        auto rb = expandRandomBlocks(map, field_rects, a.random_spec, a.blocks);
        a.blocks.insert(a.blocks.end(), rb.begin(), rb.end());
    }
    if (a.dump_blocks) {   // run_sim.sh 用：展开后打印块位（x,y 每行）即退，不碰串口
        {   // TEMP 诊断：无块 / 带全部块 两遍逐腿可规划性（腿 0 保持事故复现用）
            PathPlanner dbg(map);
            dbg.setRects(field_rects);
            const auto legs = collectLegs(map);
            std::fprintf(stderr, "==== 无块基线 ====\n");
            for (size_t i = 0; i < legs.size(); ++i) {
                const auto pth = dbg.planLeg(legs[i].sx, legs[i].sy, legs[i].gx, legs[i].gy,
                                             legs[i].theta, legs[i].with_rects);
                std::fprintf(stderr, "[基线腿 %zu] (%.2f,%.2f)->(%.2f,%.2f) th=%.3f rects=%d size=%zu\n",
                             i, legs[i].sx, legs[i].sy, legs[i].gx, legs[i].gy, legs[i].theta,
                             int(legs[i].with_rects), pth.size());
            }
            if (!a.blocks.empty()) {
                std::vector<BlockObstacle> bl;
                for (const auto& b : a.blocks) bl.push_back({b.first, b.second});
                dbg.setBlocks(bl);
                std::fprintf(stderr, "==== 带 %zu 块 ====\n", bl.size());
                for (size_t i = 0; i < legs.size(); ++i) {
                    const auto pth = dbg.planLeg(legs[i].sx, legs[i].sy, legs[i].gx, legs[i].gy,
                                                 legs[i].theta, legs[i].with_rects);
                    std::fprintf(stderr, "[块腿 %zu] (%.2f,%.2f)->(%.2f,%.2f) th=%.3f rects=%d size=%zu\n",
                                 i, legs[i].sx, legs[i].sy, legs[i].gx, legs[i].gy, legs[i].theta,
                                 int(legs[i].with_rects), pth.size());
                }
                const bool b0 = dbg.collides(0.14f, 2.40f, 1.5708f);
                const bool b1 = dbg.collides(0.24f, 2.30f, 1.5708f);
                const bool bm = dbg.collides(0.19f, 2.35f, 1.5708f);
                std::fprintf(stderr, "[腿0点检] start blocked=%d mid blocked=%d goal blocked=%d\n",
                             int(b0), int(bm), int(b1));
            }
        }
        for (const auto& b : a.blocks) std::printf("%.2f,%.2f\n", b.first, b.second);
        return 0;
    }

    // ---- 接线（与 plan-A-node-architecture 图一致）----
    Mailbox<SensorMsg> mb_sensor;
    Mailbox<PoseMsg>   mb_pose;
    Mailbox<CmdMsg>    mb_cmd;

    SerialNode  serial(mb_cmd, mb_sensor, a.device);
    // EKF 初值 = 地图 initial_pose（用户系出发点；旧航点图为 0,0,0）
    FusionNode  fusion(mb_sensor, mb_pose,
                       map.initial_pose.x, map.initial_pose.y, map.initial_pose.theta);

    PlannerLimits lim;   // 默认参数（M1 基线，T5 后按数据微调）
    // 地图 params 段可覆盖限速（map_field.yaml: v_max 0.2）
    if (auto it = map.params.find("v_max"); it != map.params.end()) lim.v_max = it->second;
    // 参数档位覆盖（优先级：CLI > 档位文件 > 地图 > 编译期默认；2026-12-07 双起点档位）
    if (!profile_params.empty()) {
        const auto apply = [&](const char* key, float& dst) {
            const auto it = profile_params.find(key);
            if (it != profile_params.end()) dst = it->second;  // 读取时已校验为正有限数
        };
        apply("v_max", lim.v_max);
        apply("kp_xy", lim.kp_xy);
        apply("acc_lin", lim.acc_lin);
        apply("acc_ang", lim.acc_ang);
        apply("hold", lim.hold_s);
        apply("arrive", lim.arrive_m);
        apply("via_arrive", lim.via_arrive_m);
        for (const auto& kv : profile_params) {
            if (kv.first != "v_max" && kv.first != "kp_xy" && kv.first != "acc_lin" &&
                kv.first != "acc_ang" && kv.first != "hold" && kv.first != "arrive" &&
                kv.first != "via_arrive") {
                std::fprintf(stderr, "警告：参数档位未知键 %s（已忽略）\n", kv.first.c_str());
            }
        }
    }
    // CLI 速度剖面覆盖（优先级最高：CLI > 档位 > 地图 > 编译期默认；2026-12-06 真机调参通道）
    if (a.v_max > 0)         lim.v_max        = float(a.v_max);
    if (a.kp_xy > 0)         lim.kp_xy        = float(a.kp_xy);
    if (a.hold_s > 0)        lim.hold_s       = float(a.hold_s);
    if (a.arrive_m > 0)      lim.arrive_m     = float(a.arrive_m);
    if (a.via_arrive_m > 0)  lim.via_arrive_m = float(a.via_arrive_m);
    if (a.acc_lin > 0)       lim.acc_lin      = float(a.acc_lin);
    if (a.acc_ang > 0)       lim.acc_ang      = float(a.acc_ang);

    // Telemetry 先于 planner 构造（M1.7：planner 需要遥测句柄——A* 绕障时发子路径行、
    //   无路兜底时发 astar_fail 事件）
    Telemetry tele;
    if (!a.telemetry.empty()) {
        if (!tele.open(a.telemetry))
            std::printf("警告：遥测文件打不开 %s（继续跑）\n", a.telemetry.c_str());
    }
    if (a.tcp_port > 0 && !tele.listenTcp(uint16_t(a.tcp_port)))
        std::printf("警告：TCP 端口 %d 监听失败（继续跑）\n", a.tcp_port);

    // 关键事件日志（docs/关键事件日志格式.md）：与遥测并存；默认 10Hz，约 1MB/10min
    EventLog evlog;
    if (!a.log_file.empty()) {
        char run_id[64];
        const std::time_t tt = std::time(nullptr);
        std::tm tmv{};
        localtime_r(&tt, &tmv);
        std::strftime(run_id, sizeof run_id, "%Y%m%dT%H%M%S", &tmv);
        if (!evlog.open(a.log_file, run_id)) {
            std::printf("警告：事件日志打不开 %s（继续跑）\n", a.log_file.c_str());
        } else {
            const uint64_t hz = a.log_hz > 0 ? uint64_t(a.log_hz) : 10;
            evlog.setMinIntervalUs(1000000 / hz, 1000000 / hz, 200000, 500000, 100000);
            evlog.event(evlogNowUs(), "pi:main", "SYS_BOOT", "ver=1");
            for (size_t i = 0; i < map.waypoints.size(); ++i) {
                const auto& w = map.waypoints[i];
                evlog.waypoint(evlogNowUs(), "pi:main", uint32_t(i), w.x, w.y, w.theta,
                               int(w.motion), w.reverse, w.rect_exempt);
            }
            for (size_t i = 0; i < field_rects.size(); ++i) {
                const auto& r = field_rects[i];
                evlog.rect(evlogNowUs(), "pi:main", uint32_t(i),
                           r.x0, r.y0, r.x1, r.y1, r.margin, r.core);
            }
            for (const auto& b : a.blocks) {
                char q[64];
                std::snprintf(q, sizeof q, "x=%.4f;y=%.4f", b.first, b.second);
                evlog.event(evlogNowUs(), "pi:main", "PLAN_BLOCK", q);
            }
            std::printf("事件日志: %s（位姿/指令 %lluHz，约 %.1fMB/10min）\n",
                        a.log_file.c_str(), static_cast<unsigned long long>(hz),
                        hz <= 10 ? 1.0 : (hz <= 50 ? 5.0 : 10.0));
        }
    }

    PlannerNode planner(mb_pose, mb_cmd, map, lim, &tele,
                        evlog.enabled() ? &evlog : nullptr);
    planner.setRects(field_rects);   // 定义与注释见上方 field_rects（决策 #42）
    std::printf("避障: 外扩禁区 3 矩形 + 真盘硬核已注入（转盘跑道/粗板/暂存板，决策 #42）\n");
    // M1.7 黑块注入（世界系块心，40×40 足迹）：A* 网格含块重建；未注入 = 无块直连（零行为变化）
    if (!a.blocks.empty()) {
        std::vector<BlockObstacle> bl;
        for (const auto& b : a.blocks) bl.push_back({b.first, b.second});
        planner.setBlocks(bl);
        std::printf("避障: 注入 %zu 个黑块（1cm 网格 + 车廓膨胀 20mm 裕量）\n", bl.size());
    }
    if (tele.enabled()) {
        std::vector<float> pts;
        for (const auto& w : map.waypoints) { pts.push_back(w.x); pts.push_back(w.y); }
        if (!pts.empty()) {
            tele.mapPoints(pts.data(), map.waypoints.size());   // 底图关键点（一次性）
            tele.path(0.0, pts.data(), map.waypoints.size());   // 规划路径（M1.5c，viewer 画绿线）
        }
    }

    serial.start();
    fusion.start();
    if (is_plan) planner.start();

    // ---- V2 视觉观测：grasp 行 -> 伺服状态机（只记录，不执行）----
    Mailbox<GraspObs> mb_grasp;
    std::unique_ptr<ObsNode> obs_node;
    ServoConfig servo_cfg;
    servo_cfg.tol_px = a.servo_tol;
    servo_cfg.timeout_s = a.servo_timeout_s;
    ServoController servo(servo_cfg);
    bool servo_started = false;
    ServoState servo_prev = ServoState::Idle;
    uint32_t mb_seq_grasp = 0;
    if (a.obs_port > 0) {
        obs_node.reset(new ObsNode(mb_grasp, uint16_t(a.obs_port)));
        obs_node->start();
        std::printf("视觉观测: --obs-port %d（grasp 行；只记录，不执行）\n", a.obs_port);
    }
    auto logServo = [&](const ServoStatus& st, double t) {
        if (st.state == servo_prev) return;
        servo_prev = st.state;
        std::printf("[servo] %s err=%.2fpx reason=%s\n",
                    servoStateName(st.state), st.err_px, st.reason);
        if (tele.enabled()) tele.event(t, std::string("SERVO_") + servoStateName(st.state));
        if (evlog.enabled()) {
            char q[160];
            std::snprintf(q, sizeof q, "state=%s;err=%.2f;reason=%s",
                          servoStateName(st.state), st.err_px, st.reason);
            evlog.event(evlogNowUs(), "pi:main", "SERVO_STATE", q);
        }
    };

    std::printf("=== vision_main 模式=%s 时长=%.1fs 设备=%s ===\n",
                a.mode.c_str(), a.time_s, a.device.c_str());

    // ---- 主循环：命令源(manual/idle/watchdog) + 遥测采样 + 对拍记录 ----
    std::vector<TruthRow> est;      // EKF 位姿（对拍用）
    std::vector<TruthRow> tv;       // sim 真值（退出后加载）
    const double t_start = nowSec();
    double t_tx_off = -1, t_wheel_zero = -1;
    double t_mission_done = -1;   // plan 模式任务完成时刻（提前收尾用，见下方主循环注释）
    uint32_t mb_seq_pose = 0, mb_seq_sensor = 0;
    uint32_t evlog_pose_seq = 0, evlog_cmd_seq = 0;
    uint64_t evlog_anchor_us = 0;      // 最近一条 P 的 Pi 时钟
    double   evlog_anchor_ts = 0;      // 同一时刻的 F407 采样时间戳
    bool     evlog_anchor_ok = false;
    const double min_pose_dt = 1.0 / a.pose_hz;
    double last_pose_logged = 0;
    size_t last_wp_sent = size_t(-1);   // M1.5c：已发 target 的航点下标（首次必发）

    while (g_run && nowSec() - t_start < a.time_s) {
        const double t = nowSec() - t_start;

        // V2 视觉抓取：有 grasp 就喂状态机，没有就 tick 检查超时；只记录，不执行
        GraspObs grasp_obs;
        if (mb_grasp.consume(grasp_obs, mb_seq_grasp, std::chrono::milliseconds(0))) {
            if (!servo_started || servo.state() == ServoState::Timeout ||
                servo.state() == ServoState::Aborted) {
                servo.start(nowSec());
                servo_started = true;
            }
            logServo(servo.update(grasp_obs, nowSec()), t);
        } else if (servo_started) {
            logServo(servo.tick(nowSec()), t);
        }

        // 任务完成即收尾（d-T21 用户"还没跑完进程就结束了"）：随机多块绕行显著拉长
        // 全程（15 块 >145s），固定时长会把后半程任务掐断。--time 只作上限，兜住
        // "块真封死 → 原地保持到超时"的决策 #48 场景；plan 模式 done() 后缓冲 1s
        // （末次零速指令下发/遥测落盘）即提前收尾，正常跑和超时跑的收尾统计完全一致。
        if (is_plan && t_mission_done < 0 && planner.done()) {
            t_mission_done = t;
            std::printf("=== 任务完成（%zu/%zu 航点，用时 %.1fs），1s 后收尾 ===\n",
                        planner.reachedCount(), map.waypoints.size(), t);
        }
        if (t_mission_done >= 0 && t - t_mission_done >= 1.0) break;

        // 命令源
        if (!is_plan) {
            if (a.mode == "watchdog") {
                if (t >= 1.0 && t_tx_off < 0) {
                    serial.setTxEnabled(false);   // 模拟 Pi 死机：一个字节都不发
                    t_tx_off = t;
                    tele.event(t, "tx_off");
                    evlog.event(evlogNowUs(), "pi:main", "SYS_TX_OFF", "");
                    std::printf("[EVENT] t=%.3f 停止发送（等对端看门狗）\n", t);
                } else if (t_tx_off < 0) {
                    CmdMsg c{};
                    c.mode = 0x01;
                    const BodyVel bv{float(a.vx), 0, 0};
                    const WheelSpeeds ws = mecanumIK(bv, MecanumParams{
                        float(HALF_TRACK_M), float(HALF_WHEELBASE_M), float(WHEEL_RADIUS_M)});
                    const float steps[4] = {
                        wheelToSteps(ws.fl, GEAR_RATIO, STEPS_PER_REV),
                        wheelToSteps(ws.fr, GEAR_RATIO, STEPS_PER_REV),
                        wheelToSteps(ws.rl, GEAR_RATIO, STEPS_PER_REV),
                        wheelToSteps(ws.rr, GEAR_RATIO, STEPS_PER_REV)};
                    for (int i = 0; i < 4; ++i) c.wheel[i] = int16_t(steps[i]);
                    mb_cmd.publish(c);
                    if (evlog.enabled())
                        evlog.cmd(evlogNowUs(), "pi:main", ++evlog_cmd_seq, c.mode, c.wheel);
                }
            } else if (a.mode == "manual") {
                CmdMsg c{};
                c.mode = 0x01;
                const BodyVel bv{float(a.vx), 0, 0};
                const WheelSpeeds ws = mecanumIK(bv, MecanumParams{
                    float(HALF_TRACK_M), float(HALF_WHEELBASE_M), float(WHEEL_RADIUS_M)});
                const float steps[4] = {
                    wheelToSteps(ws.fl, GEAR_RATIO, STEPS_PER_REV),
                    wheelToSteps(ws.fr, GEAR_RATIO, STEPS_PER_REV),
                    wheelToSteps(ws.rl, GEAR_RATIO, STEPS_PER_REV),
                    wheelToSteps(ws.rr, GEAR_RATIO, STEPS_PER_REV)};
                for (int i = 0; i < 4; ++i) c.wheel[i] = int16_t(steps[i]);
                mb_cmd.publish(c);
                if (evlog.enabled())
                    evlog.cmd(evlogNowUs(), "pi:main", ++evlog_cmd_seq, c.mode, c.wheel);
            } else { // idle
                CmdMsg c{};
                c.mode = 0x00;
                mb_cmd.publish(c);
                if (evlog.enabled())
                    evlog.cmd(evlogNowUs(), "pi:main", ++evlog_cmd_seq, c.mode, c.wheel);
            }
        }

        // 位姿 → 遥测 + 对拍记录
        PoseMsg p{};
        while (mb_pose.consume(p, mb_seq_pose, std::chrono::milliseconds(0))) {
            const double ts_sim = fusion.clockSync().ready() ? p.t - fusion.clockSync().offset() : p.t;
            if (t - last_pose_logged >= min_pose_dt) {
                last_pose_logged = t;
                tele.pose(t, ts_sim, p.x, p.y, p.theta, p.vx, p.vy, p.w);
                est.push_back({ts_sim, p.x, p.y, p.theta});
            }
            // 事件日志：喂给规划器的那份位姿（内部再按 --log-hz 限频）
            if (evlog.enabled()) {
                const uint64_t t_log = evlogNowUs();
                evlog_pose_seq++;
                evlog.pose(t_log, "pi:fusion", evlog_pose_seq,
                           p.x, p.y, p.theta, p.vx, p.vy, p.w);
                evlog_anchor_us = t_log;
                evlog_anchor_ts = ts_sim;
                evlog_anchor_ok = true;
            }
        }

        // 当前目标航点（M1.5c）：planner 换航点时发一行 target（viewer 画动态目标线）
        if (is_plan) {
            const size_t cur = planner.currentWp();
            if (cur != last_wp_sent && cur < map.waypoints.size()) {
                last_wp_sent = cur;
                const auto& wp = map.waypoints[cur];
                tele.target(t, wp.x, wp.y, wp.theta);
            }
        }

        // watchdog 模式：捕捉第一帧四轮全零（对端看门狗生效的证据）
        SensorMsg s{};
        while (mb_sensor.consume(s, mb_seq_sensor, std::chrono::milliseconds(0))) {
            if (t_wheel_zero < 0 &&
                !s.wheel[0] && !s.wheel[1] && !s.wheel[2] && !s.wheel[3] &&
                t_tx_off >= 0) {
                t_wheel_zero = t;
                tele.sensor(t, s.wheel);
                std::printf("[EVENT] t=%.3f 收到四轮全零 SENSOR（看门狗生效）\n", t);
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    // ---- 收尾（先停上游）----
    if (is_plan) planner.stop();
    fusion.stop();
    serial.stop();

    if (t_tx_off >= 0 && t_wheel_zero >= 0)
        std::printf("看门狗响应: 停发→轮速归零 = %.0f ms（阈值 200ms + 链路余量）\n",
                    (t_wheel_zero - t_tx_off) * 1000);

    const auto& ss = serial.stats();
    std::printf("串口: rx=%u 丢帧=%u(%+.3f%%) crc=%u dup=%u tx=%u stale停发=%u 重连=%u 末帧年龄=%.3fs\n",
                ss.rx_frames, ss.seq_drops,
                (ss.rx_frames + ss.seq_drops)
                    ? 100.0 * ss.seq_drops / (ss.rx_frames + ss.seq_drops) : 0.0,
                ss.crc_errors, ss.seq_dup, ss.tx_frames, ss.tx_stale, ss.reconnects,
                serial.lastRxAgeSec());
    const auto& fs = fusion.stats();
    const PoseMsg fp = fusion.lastPose();
    std::printf("融合: 帧数=%u dt跳过=%u 时钟偏移=%.6fs 抖动=%.6fs | 终点位姿 x=%.4f y=%.4f th=%.4f\n",
                fs.frames, fs.dt_skips, fusion.clockSync().offset(), fusion.clockSync().jitter(),
                fp.x, fp.y, fp.theta);
    if (is_plan)
        std::printf("规划: 到达 %zu/%zu 航点%s 失效保护急停=%u 次 A*绕障腿=%zu\n",
                    planner.reachedCount(), map.waypoints.size(),
                    planner.done() ? "（全部完成）" : "（未完成）", planner.failSafeStops(),
                    planner.aStarLegs());
    if (a.tcp_port > 0)
        std::printf("TCP: 端口=%d 末态=%s（收流总量与文件一致，见遥测行数）\n",
                    a.tcp_port, tele.clients() ? "有客户端连接" : "无客户端连接");

    if (!a.truth.empty() && loadTruth(a.truth, tv)) {
        // 把 sim 真值按 F407 采样时钟映射到 Pi 单调时钟，写进日志（2Hz 限频）
        // 这样日志自带真值，回放不需要外部 CSV，也不存在两个进程起点错位。
        if (evlog.enabled() && evlog_anchor_ok) {
            for (size_t i = 0; i < tv.size(); ++i) {
                const double pi_us = double(evlog_anchor_us) +
                                     (tv[i].t - evlog_anchor_ts) * 1e6;
                if (pi_us < 0) continue;
                evlog.truth(uint64_t(pi_us), "sim:truth", uint32_t(i),
                            tv[i].x, tv[i].y, tv[i].th);
            }
        }
        reportCompare(tv, est);
    }
    evlog.event(evlogNowUs(), "pi:main", "SYS_SHUTDOWN", "reason=normal");
    evlog.flush();
    evlog.close();
    tele.close();
    return 0;
}
