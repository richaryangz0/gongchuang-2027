// evlog_replay.cpp —— 关键事件日志回放（离线，不碰硬件）
//
// 读 EVLOG v1（docs/关键事件日志格式.md），做两件事：
//   1) --report：时长/行数/est vs truth 首次分叉时刻 + 前后事件；
//   2) --play  ：把日志里的位姿按原时间戳喂回真实 PlannerNode，并把
//                pose/truth/cmd/target/path/event 推给现有 pc_viewer.py。
//
// 用法：
//   ./build/evlog_replay --log run.evlog --report
//   ./build/evlog_replay --log run.evlog --play --port 9001
//   ./build/evlog_replay --log run.evlog --play --no-planner --speed 10
//   ./build/evlog_replay --log run.evlog --report --truth run.truth.csv
#include <vision/evlog.h>
#include <vision/mailbox.h>
#include <vision/map.h>
#include <vision/messages.h>
#include <vision/pathplanner.h>
#include <vision/planner_node.h>
#include <vision/telemetry.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

using namespace vision;
using clock_ = std::chrono::steady_clock;

namespace {

struct Args {
    std::string log_file;
    std::string truth_file;
    bool report = false;
    bool play = false;
    bool no_planner = false;
    int port = 9001;
    double speed = 1.0;
    double div_m = 0.05;    // 分叉判定：位置误差超过 5cm
    double truth_offset_s = 0.0;  // 真值 CSV 与日志起点的手工对齐偏移
};

struct PoseRow { uint64_t t_us; float x, y, th, vx, vy, w; };
struct TruthRow { uint64_t t_us; float x, y, th; };
struct CmdRow { uint64_t t_us; uint8_t mode; int16_t wheel[4]; };
struct EvRow { uint64_t t_us; std::string code, params; };
struct ReplayCmd { double t; uint8_t mode; int16_t wheel[4]; };

double nowSec() {
    return std::chrono::duration<double>(clock_::now().time_since_epoch()).count();
}

uint64_t nowUs() {
    return uint64_t(nowSec() * 1e6);
}

float paramF(const std::string& p, const char* k, float def = 0.f) {
    const std::string v = evlogParam(p, k);
    return v.empty() ? def : float(std::atof(v.c_str()));
}

void usage() {
    std::printf(
        "用法: evlog_replay --log <run.evlog> [--report] [--play]\n"
        "  --report        只出报告（默认）\n"
        "  --play          回放到现有 viewer（TCP NDJSON）\n"
        "  --port N        viewer 端口，默认 9001\n"
        "  --speed X       播放倍速，默认 1.0（>1 时相位保持计时会失真，仅快看用）\n"
        "  --no-planner    不重跑规划器，只播日志里的 pose/truth/cmd/event\n"
        "  --truth <csv>   真值 CSV（sim 的 t_us,x,y,theta,...）；日志里有 T 行时可省\n"
        "  --truth-offset-s N  真值相对日志起点的手工对齐偏移（秒），默认 0\n"
        "  --div-m M       分叉阈值（m），默认 0.05\n");
}

bool parseArgs(int argc, char** argv, Args& a) {
    auto need = [&](int& i) { return (i + 1 < argc) ? argv[++i] : ""; };
    for (int i = 1; i < argc; ++i) {
        const std::string s = argv[i];
        if      (s == "--log")        a.log_file = need(i);
        else if (s == "--truth")      a.truth_file = need(i);
        else if (s == "--report")     a.report = true;
        else if (s == "--play")       a.play = true;
        else if (s == "--no-planner") a.no_planner = true;
        else if (s == "--port")       a.port = std::atoi(need(i));
        else if (s == "--speed")      a.speed = std::atof(need(i));
        else if (s == "--div-m")      a.div_m = std::atof(need(i));
        else if (s == "--truth-offset-s") a.truth_offset_s = std::atof(need(i));
        else if (s == "-h" || s == "--help") { usage(); return false; }
        else { std::fprintf(stderr, "未知参数: %s\n", s.c_str()); return false; }
    }
    if (a.log_file.empty()) { std::fprintf(stderr, "缺 --log\n"); return false; }
    if (a.speed <= 0) a.speed = 1.0;
    if (!a.report && !a.play) a.report = true;
    return true;
}

bool loadTruthCsv(const std::string& path, std::vector<TruthRow>& out) {
    std::FILE* f = std::fopen(path.c_str(), "r");
    if (!f) return false;
    char line[256];
    if (!std::fgets(line, sizeof line, f)) { std::fclose(f); return false; }
    while (std::fgets(line, sizeof line, f)) {
        unsigned long long us = 0;
        double x = 0, y = 0, th = 0, vx = 0, vy = 0, w = 0;
        int wd = 0;
        if (std::sscanf(line, "%llu,%lf,%lf,%lf,%lf,%lf,%lf,%d",
                        &us, &x, &y, &th, &vx, &vy, &w, &wd) == 8)
            out.push_back({uint64_t(us), float(x), float(y), float(th)});
    }
    std::fclose(f);
    return true;
}

// 真值线性插值（t 在记录范围内；调用方先裁剪）
TruthRow truthAt(const std::vector<TruthRow>& tv, uint64_t t_us) {
    size_t lo = 0, hi = tv.size() - 1;
    if (t_us <= tv[lo].t_us) return tv[lo];
    if (t_us >= tv[hi].t_us) return tv[hi];
    while (hi - lo > 1) {
        const size_t mid = (lo + hi) / 2;
        (tv[mid].t_us <= t_us ? lo : hi) = mid;
    }
    const double a = double(t_us - tv[lo].t_us) / double(tv[hi].t_us - tv[lo].t_us);
    return {t_us,
            float(tv[lo].x + a * (tv[hi].x - tv[lo].x)),
            float(tv[lo].y + a * (tv[hi].y - tv[lo].y)),
            float(tv[lo].th + a * (tv[hi].th - tv[lo].th))};
}

void printDivergence(const std::vector<PoseRow>& pose, const std::vector<TruthRow>& truth,
                     const std::vector<EvRow>& events, double div_m, double truth_offset_s,
                     bool truth_from_log) {
    if (truth.size() < 2 || pose.empty()) {
        std::printf("\n[分叉] 无真值数据（日志无 T 行且未给 --truth），跳过\n");
        return;
    }
    // 日志自带 T 行：已映射到 Pi 时钟，直接按绝对时间比；
    // 外部 truth CSV：来自另一个进程，按各自首样本对齐，可用 --truth-offset-s 手调。
    const uint64_t p0 = pose.front().t_us;
    const uint64_t r0 = truth.front().t_us;
    const int64_t off_us = int64_t(truth_offset_s * 1e6);
    double sum2 = 0, maxe = 0;
    size_t n = 0;
    bool found = false;
    uint64_t first_rel = 0;
    double first_e = 0;
    PoseRow first_p{};
    TruthRow first_r{};
    for (const auto& p : pose) {
        const int64_t rel = int64_t(p.t_us - p0);
        const int64_t rt = truth_from_log ? int64_t(p.t_us) + off_us
                                          : int64_t(r0) + rel + off_us;
        if (rt < int64_t(truth.front().t_us) || rt > int64_t(truth.back().t_us)) continue;
        const TruthRow r = truthAt(truth, uint64_t(rt));
        const double e = std::hypot(double(p.x - r.x), double(p.y - r.y));
        sum2 += e * e;
        maxe = std::max(maxe, e);
        ++n;
        if (!found && e > div_m) {
            found = true;
            first_rel = uint64_t(std::max<int64_t>(rel, 0));
            first_e = e;
            first_p = p;
            first_r = r;
        }
    }
    if (!n) {
        std::printf("\n[分叉] 位姿与真值时间不重叠，跳过\n");
        return;
    }
    std::printf("\n[分叉] 样本=%zu 位置RMS=%.4fm 最大=%.4fm（真值来源=%s）\n",
                n, std::sqrt(sum2 / n), maxe, truth_from_log ? "日志 T 行" : "外部 CSV");
    if (!found) {
        std::printf("        全程误差 ≤ %.3fm，未分叉\n", div_m);
        return;
    }
    std::printf("        首次 >%.3fm：t=%.3fs err=%.4fm\n",
                div_m, double(first_rel) * 1e-6, first_e);
    std::printf("          est  =(%.4f, %.4f)\n", first_p.x, first_p.y);
    std::printf("          truth=(%.4f, %.4f)\n", first_r.x, first_r.y);

    std::printf("        前后 2s 事件：\n");
    const uint64_t ft = p0 + first_rel;
    const uint64_t lo = ft > 2000000 ? ft - 2000000 : 0;
    const uint64_t hi = ft + 2000000;
    int shown = 0;
    for (const auto& e : events) {
        if (e.t_us < lo) continue;
        if (e.t_us > hi || shown >= 20) break;
        std::printf("          %8.3fs  %-18s %s\n",
                    double(int64_t(e.t_us - p0)) * 1e-6, e.code.c_str(),
                    e.params.c_str());
        ++shown;
    }
    if (!shown) std::printf("          （该窗口无事件）\n");
}

void printSummary(const std::vector<EvRecord>& recs,
                  const std::vector<PoseRow>& pose,
                  const std::vector<TruthRow>& truth,
                  const std::vector<EvRow>& events,
                  const std::vector<CmdRow>& cmds,
                  const std::vector<Waypoint>& wps,
                  const std::vector<RectObstacle>& rects,
                  const std::vector<BlockObstacle>& blocks) {
    uint64_t t0 = UINT64_MAX, t1 = 0;
    for (const auto& r : recs) {
        if (r.kind == 'E' && r.t_us == 0) continue;
        t0 = std::min(t0, r.t_us);
        t1 = std::max(t1, r.t_us);
    }
    if (t0 == UINT64_MAX) t0 = t1 = 0;
    std::printf("日志: %zu 行，时长 %.2fs\n", recs.size(), double(t1 - t0) * 1e-6);
    std::printf("  位姿=%zu 真值=%zu 指令=%zu 事件=%zu | 航点=%zu 矩形=%zu 块=%zu\n",
                pose.size(), truth.size(), cmds.size(), events.size(),
                wps.size(), rects.size(), blocks.size());

    if (!events.empty()) {
        std::printf("  事件类型统计：");
        std::vector<std::pair<std::string, int>> cnt;
        for (const auto& e : events) {
            auto it = std::find_if(cnt.begin(), cnt.end(),
                                   [&](const auto& p) { return p.first == e.code; });
            if (it == cnt.end()) cnt.emplace_back(e.code, 1);
            else ++it->second;
        }
        for (const auto& p : cnt) std::printf(" %s×%d", p.first.c_str(), p.second);
        std::printf("\n");
    }
}

// 回放：把 P 行按原时间戳喂回真实 PlannerNode，并推 NDJSON 给 viewer
void play(const Args& a,
          const std::vector<PoseRow>& pose,
          const std::vector<TruthRow>& truth,
          const std::vector<EvRow>& events,
          const std::vector<CmdRow>& cmds,
          const std::vector<Waypoint>& wps,
          const std::vector<RectObstacle>& rects,
          const std::vector<BlockObstacle>& blocks,
          bool truth_from_log) {
    if (pose.empty()) {
        std::fprintf(stderr, "日志没有 P 行，无法回放\n");
        return;
    }

    Telemetry tele;
    if (!tele.listenTcp(uint16_t(a.port))) {
        std::fprintf(stderr, "TCP 端口 %d 监听失败\n", a.port);
        return;
    }
    std::printf("回放服务已监听 %d，另开终端运行: python3 tools/pc_viewer.py --port %d\n",
                a.port, a.port);

    if (!wps.empty()) {
        std::vector<float> pts;
        for (const auto& w : wps) { pts.push_back(w.x); pts.push_back(w.y); }
        tele.mapPoints(pts.data(), pts.size());
        tele.path(0.0, pts.data(), pts.size());
    }

    MapData map;
    map.waypoints = wps;
    if (!wps.empty()) map.initial_pose = wps.front();

    const bool use_planner = !a.no_planner && !wps.empty();
    Mailbox<PoseMsg> mb_pose;
    Mailbox<CmdMsg>  mb_cmd;
    PlannerLimits lim;
    PlannerNode* planner = nullptr;
    if (use_planner) {
        planner = new PlannerNode(mb_pose, mb_cmd, map, lim, &tele, nullptr);
        planner->setBlocks(blocks);
        planner->setRects(rects);
        planner->start();
    } else if (!a.no_planner) {
        std::printf("日志没有 W 航点行，退化为仅播放轨迹\n");
    }

    const uint64_t t0 = pose.front().t_us;
    const uint64_t r0 = truth.empty() ? 0 : truth.front().t_us;
    const int64_t truth_off_us = int64_t(a.truth_offset_s * 1e6);
    const double wall0 = nowSec();
    size_t ti = 0, ei = 0, ci = 0;
    size_t last_wp = size_t(-1);
    uint32_t pose_seq = 0;
    std::vector<ReplayCmd> replayed;

    auto emitDue = [&](double rel_s) {
        while (ti < truth.size()) {
            const double t_rel = truth_from_log
                ? double(int64_t(truth[ti].t_us) - int64_t(t0)) * 1e-6
                : double(int64_t(truth[ti].t_us) - int64_t(r0) + truth_off_us) * 1e-6;
            if (t_rel > rel_s) break;
            tele.truth(rel_s, truth[ti].x, truth[ti].y, truth[ti].th);
            ++ti;
        }
        while (ei < events.size() && double(events[ei].t_us - t0) * 1e-6 <= rel_s) {
            const float ex = paramF(events[ei].params, "x", 0.f);
            const float ey = paramF(events[ei].params, "y", 0.f);
            const bool has_xy = !evlogParam(events[ei].params, "x").empty();
            if (has_xy) tele.eventAt(rel_s, events[ei].code, ex, ey);
            else        tele.event(rel_s, events[ei].code);
            ++ei;
        }
        if (a.no_planner) {
            while (ci < cmds.size() && double(cmds[ci].t_us - t0) * 1e-6 <= rel_s) {
                tele.cmd(rel_s, cmds[ci].mode, cmds[ci].wheel);
                ++ci;
            }
        }
    };

    for (const auto& p : pose) {
        const double rel = double(p.t_us - t0) * 1e-6;
        const double target_wall = wall0 + rel / a.speed;
        while (nowSec() < target_wall) {
            emitDue(double(nowUs() - t0) * 1e-6 * a.speed);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        emitDue(rel);

        PoseMsg pm{};
        pm.seq = pose_seq++;
        pm.t = nowSec();          // 让规划器的断流检测看到"新鲜"时间
        pm.x = p.x; pm.y = p.y; pm.theta = p.th;
        pm.vx = p.vx; pm.vy = p.vy; pm.w = p.w;
        mb_pose.publish(pm);
        tele.pose(rel, rel, p.x, p.y, p.th, p.vx, p.vy, p.w);

        if (planner) {
            CmdMsg c{};
            if (mb_cmd.consume(c, pose_seq, std::chrono::milliseconds(0))) {
                tele.cmd(rel, c.mode, c.wheel);
                replayed.push_back({rel, c.mode,
                                    {c.wheel[0], c.wheel[1], c.wheel[2], c.wheel[3]}});
            }
            const size_t cur = planner->currentWp();
            if (cur != last_wp && cur < wps.size()) {
                last_wp = cur;
                tele.target(rel, wps[cur].x, wps[cur].y, wps[cur].theta);
            }
        }
    }

    emitDue(double(pose.back().t_us - t0) * 1e-6);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    if (planner) {
        planner->stop();
        std::printf("回放完成：规划器到达 %zu/%zu 航点%s\n",
                    planner->reachedCount(), wps.size(),
                    planner->done() ? "（全部完成）" : "（未完成）");
        delete planner;
    } else {
        std::printf("回放完成\n");
    }

    // 重算指令 vs 日志指令（同时间戳 ±30ms 内取最近样本）
    if (!replayed.empty() && !cmds.empty()) {
        size_t n = 0;
        int maxd = 0;
        double sum = 0;
        for (const auto& c : cmds) {
            const double rel = double(c.t_us - t0) * 1e-6;
            const ReplayCmd* best = nullptr;
            double bd = 1e9;
            for (const auto& r : replayed) {
                const double d = std::fabs(r.t - rel);
                if (d < bd) { bd = d; best = &r; }
            }
            if (!best || bd > 0.03) continue;
            int md = 0;
            for (int i = 0; i < 4; ++i)
                md = std::max(md, std::abs(int(best->wheel[i]) - int(c.wheel[i])));
            maxd = std::max(maxd, md);
            sum += md;
            ++n;
        }
        if (n)
            std::printf("指令复算：样本=%zu 平均轮速差=%.1f 最大=%d（步/秒；按日志抽样输入复算，属参考值）\n",
                        n, sum / n, maxd);
    }
}

} // namespace

int main(int argc, char** argv) {
    Args a;
    if (!parseArgs(argc, argv, a)) return 2;

    std::vector<EvRecord> recs;
    size_t bad = 0;
    std::string err;
    if (!evlogLoad(a.log_file, recs, &bad, &err)) {
        std::fprintf(stderr, "%s\n", err.c_str());
        return 1;
    }

    std::vector<PoseRow> pose;
    std::vector<TruthRow> truth;
    std::vector<CmdRow> cmds;
    std::vector<EvRow> events;
    std::vector<Waypoint> wps;
    std::vector<RectObstacle> rects;
    std::vector<BlockObstacle> blocks;

    for (const auto& r : recs) {
        if (r.kind == 'P') {
            float v[6] = {0};
            std::sscanf(r.rest.c_str(), "%f,%f,%f,%f,%f,%f",
                        &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
            pose.push_back({r.t_us, v[0], v[1], v[2], v[3], v[4], v[5]});
        } else if (r.kind == 'T') {
            float v[3] = {0};
            std::sscanf(r.rest.c_str(), "%f,%f,%f", &v[0], &v[1], &v[2]);
            truth.push_back({r.t_us, v[0], v[1], v[2]});
        } else if (r.kind == 'C') {
            unsigned mode = 0;
            int w[4] = {0};
            std::sscanf(r.rest.c_str(), "%u,%d,%d,%d,%d", &mode, &w[0], &w[1], &w[2], &w[3]);
            CmdRow c{r.t_us, uint8_t(mode), {int16_t(w[0]), int16_t(w[1]),
                                             int16_t(w[2]), int16_t(w[3])}};
            cmds.push_back(c);
        } else if (r.kind == 'E') {
            const size_t comma = r.rest.find(',');
            EvRow e{r.t_us,
                    comma == std::string::npos ? r.rest : r.rest.substr(0, comma),
                    comma == std::string::npos ? std::string() : r.rest.substr(comma + 1)};
            if (e.code == "PLAN_BLOCK") {
                blocks.push_back({paramF(e.params, "x"), paramF(e.params, "y")});
            } else {
                events.push_back(std::move(e));
            }
        } else if (r.kind == 'W') {
            float x = 0, y = 0, th = 0;
            int motion = 0, rev = 0, exempt = 0;
            if (std::sscanf(r.rest.c_str(), "%f,%f,%f,%d,%d,%d",
                            &x, &y, &th, &motion, &rev, &exempt) == 6) {
                Waypoint w;
                w.x = x; w.y = y; w.theta = th;
                w.motion = Motion(uint8_t(motion));
                w.reverse = rev != 0;
                w.rect_exempt = exempt != 0;
                wps.push_back(w);
            }
        } else if (r.kind == 'R') {
            float f[6] = {0};
            int core = 0;
            if (std::sscanf(r.rest.c_str(), "%f,%f,%f,%f,%f,%d",
                            &f[0], &f[1], &f[2], &f[3], &f[4], &core) == 6)
                rects.push_back({f[0], f[1], f[2], f[3], f[4], core != 0});
        }
    }

    const bool truth_from_log = !truth.empty();
    if (truth.empty() && !a.truth_file.empty()) loadTruthCsv(a.truth_file, truth);

    if (a.report) {
        std::printf("=== EVLOG 回放报告 ===\n");
        if (bad) std::printf("  格式不对/跳过的行: %zu\n", bad);
        printSummary(recs, pose, truth, events, cmds, wps, rects, blocks);
        printDivergence(pose, truth, events, a.div_m, a.truth_offset_s, truth_from_log);
    }
    if (a.play) {
        std::printf("\n=== 回放播放 ===\n");
        play(a, pose, truth, events, cmds, wps, rects, blocks, truth_from_log);
    }
    return 0;
}
