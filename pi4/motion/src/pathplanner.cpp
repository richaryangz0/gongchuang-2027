#include <motion/pathplanner.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <queue>

namespace motion {

namespace {
constexpr float kPad = 2.0f;   // 边界虚拟矩形外扩（> 车对角 0.4m，保证区间覆盖全场）
} // namespace

PathPlanner::PathPlanner(const MapData& map) {
    forbidden_.reserve(map.forbidden.size());
    for (const auto& f : map.forbidden)
        forbidden_.push_back({f.x0, f.y0, f.x1, f.y1});
}

void PathPlanner::setBlocks(const std::vector<BlockObstacle>& blocks) {
    blocks_ = blocks;
    grid_key_ = -999;                       // 物块变了，网格缓存作废
}

BlockObstacle PathPlanner::carFrameToWorld(float fwd, float side,
                                           float px, float py, float pth) {
    const float c = std::cos(pth), s = std::sin(pth);
    return {px + fwd * c - side * s, py + fwd * s + side * c};   // world = R(θ)·body
}

int PathPlanner::thetaDeg(float theta) {
    int deg = int(std::lround(theta * 180.0f / 3.14159265f)) % 360;
    if (deg < 0) deg += 360;
    return deg;
}

bool PathPlanner::pointBlocked(float x, float y, float theta, bool with_rects) const {
    float c = std::cos(theta), s = std::sin(theta);
    // 轴对齐航向吸附：cosf/sinf 的 float 残差会让区间端点 0.14f·c ± 漂到 0.14f 两侧，
    // 把贴边腿随机误判撞/不撞。残差有两个来源：cosf(π/2) 本身 ~7.5e-8，以及 YAML 里
    // theta: 1.5708 与真 π/2 的写值差 3.7e-6（qr_pre 贴上边界水平腿 y=2.40 因此被误判，
    // d-T11）。阈值取 1e-5 = 离轴 0.0006° 以内才吸附，真斜航向（|c|,|s| ≫1e-5）不受影响。
    if (std::fabs(c) < 1e-5f) c = 0;
    if (std::fabs(s) < 1e-5f) s = 0;
    const float e = kCarHalf * (std::fabs(c) + std::fabs(s));   // 旋转外接方半轴（轴对齐时=0.14 精确）
    // 轴向禁行区间：[R.min + kLaser·h − e, R.max + kLaser·h + e]
    //   推导：车中心 C = L − kLaser·h，车方 [C−e, C+e] 与障碍 R 重叠 ⇔ L 落在该区间。
    //   严格不等式：车缘恰贴障碍缘（接触零面积）不算撞——与 sweep_check 边界 hard
    //   （角出界才算）口径一致；否则贴边腿（west_s→start 全程激光 x=0.14 车缘贴 x=0）
    //   会被闭区间误判 blocked。物块/禁区骨架净距 ≥25mm，严格与否无差。
    auto hit = [&](float rx0, float ry0, float rx1, float ry1) {
        return x > rx0 + kLaser * c - e && x < rx1 + kLaser * c + e &&
               y > ry0 + kLaser * s - e && y < ry1 + kLaser * s + e;
    };
    // ① 边界（无裕量：贴线行驶 = FLUSH 已知接受，硬规则只禁"出界"）
    if (hit(-kPad, -kPad, 0.0f, kField + kPad)) return true;            // x<0
    if (hit(kField, -kPad, kField + kPad, kField + kPad)) return true;  // x>2.4
    if (hit(-kPad, -kPad, kField + kPad, 0.0f)) return true;            // y<0
    if (hit(-kPad, kField, kField + kPad, kField + kPad)) return true;  // y>2.4
    // ② 禁行区（规划裕量 30mm：A* 绕行贴裕量层走，0 裕量会被 est-truth 扰动吃穿——
    //    d-T15 双块场景回程绕行真值侵 F4 7mm×556 处；sweep_check 真值核查口径仍为 0）
    for (const auto& f : forbidden_)
        if (hit(f.x0 - kForbiddenMargin, f.y0 - kForbiddenMargin,
                f.x1 + kForbiddenMargin, f.y1 + kForbiddenMargin)) return true;
    // ③ 黑块（40×40 足迹 + 20mm 硬裕量，与 sweep_check.py 口径一致）
    for (const auto& b : blocks_)
        if (hit(b.x - kBlockHalf - kBlockMargin, b.y - kBlockHalf - kBlockMargin,
                b.x + kBlockHalf + kBlockMargin, b.y + kBlockHalf + kBlockMargin)) return true;
    // ④ 静态矩形障碍（转盘外扩/板外扩禁区，各自裕量——决策 #42 用户拍板"地标外扩当禁区"）。
    //    工位对准/抓取腿（wp.rect_exempt）豁免本段——前缘伸进外扩区是放置几何设计必然；
    //    但 core=true 的硬核矩形（转盘真盘投影）豁免腿**也查**——撞盘 = 真碰，豁免只
    //    合法化外扩环带侵入，不合法化贴上边界绕行扫过真盘本体（d-T15 块场景实证）。
    for (const auto& r : rects_) {
        if (!with_rects && !r.core) continue;   // 豁免腿跳过外扩禁区，core 硬核仍查
        if (hit(r.x0 - r.margin, r.y0 - r.margin, r.x1 + r.margin, r.y1 + r.margin)) return true;
    }
    return false;
}

bool PathPlanner::collides(float x, float y, float theta) const {
    return pointBlocked(x, y, theta);
}

void PathPlanner::rebuildGrid(int deg, bool with_rects) const {
    const int key = deg * 2 + (with_rects ? 0 : 1);
    if (grid_key_ == key && !grid_.empty()) return;
    grid_.assign(size_t(kN) * kN, 0);
    const float th = deg * 3.14159265f / 180.0f;
    for (int j = 0; j < kN; ++j)
        for (int i = 0; i < kN; ++i)
            if (pointBlocked((i + 0.5f) * kCell, (j + 0.5f) * kCell, th, with_rects))
                grid_[size_t(j) * kN + i] = 1;
    grid_key_ = key;
}

std::vector<std::pair<float, float>> PathPlanner::planLeg(float sx, float sy,
                                                          float gx, float gy,
                                                          float theta, bool with_rects) const {
    const int deg = thetaDeg(theta);
    rebuildGrid(deg, with_rects);
    auto cellOf = [](float v) { return std::clamp(int(v / kCell), 0, kN - 1); };
    const int si = cellOf(sx), sj = cellOf(sy), gi = cellOf(gx), gj = cellOf(gy);
    const int startC = sj * kN + si, goalC = gj * kN + gi;

    // 线段自由（内部 5mm 步距采样；端点豁免——起点允许贴边/贴块，车就停在那）
    auto segFree = [&](float ax, float ay, float bx, float by) {
        const float d = std::sqrt((bx - ax) * (bx - ax) + (by - ay) * (by - ay));
        const int n = std::max(2, int(d / 0.005f));
        for (int k = 1; k < n; ++k) {
            const float t = float(k) / n;
            if (pointBlocked(ax + (bx - ax) * t, ay + (by - ay) * t, theta, with_rects)) return false;
        }
        return true;
    };

    if (startC == goalC) return {{gx, gy}};
    if (segFree(sx, sy, gx, gy)) return {{gx, gy}};   // 直连：无块场景与旧骨架行为一致
    if (pointBlocked(gx, gy, theta, with_rects)) return {};   // 终点本身在障碍里 = 无路（起点豁免）

    // ---- A*（8 连通、禁对角穿缝、octile 启发）----
    auto h = [&](int idx) {
        const int dx = std::abs(idx % kN - gi), dy = std::abs(idx / kN - gj);
        return float(std::max(dx, dy) - std::min(dx, dy)) + 1.4142136f * float(std::min(dx, dy));
    };
    // 终点格放行：终点格心判阻只发生在贴缘腿（如 store2 x=2.20 的格心 2.205 落暂存带
    // 激光禁区 (2.20,2.73) 内 5mm）——精确终点已在上方验证自由，这是 1cm 离散化伪影而非
    // 真封死。不放行会把每条贴缘工位腿整体打成"兜底直连 + astar_fail 假告警"（每次运行
    // 必发，污染离线事件归因），且"块封接近路"场景会失去绕行能力——放行后 A* 贴裕量层
    // 绕到终点格邻格再进（末点仍用精确终点；进入 goalC 的前驱格必自由，对角穿缝规则照查）。
    auto passable = [&](int idx) { return grid_[size_t(idx)] == 0 || idx == startC || idx == goalC; };
    std::vector<float> g(size_t(kN) * kN, 1e18f);
    std::vector<int> from(size_t(kN) * kN, -1);
    std::vector<signed char> dirArr(size_t(kN) * kN, -1);   // 到达各格的移动方向索引（-1=未定/起点）
    using QN = std::pair<float, int>;
    std::priority_queue<QN, std::vector<QN>, std::greater<QN>> open;
    g[size_t(startC)] = 0;
    open.push({h(startC), startC});
    static constexpr int di[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static constexpr int dj[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    bool found = false;
    while (!open.empty()) {
        const auto [f, cur] = open.top();
        open.pop();
        if (cur == goalC) { found = true; break; }
        if (f > g[size_t(cur)] + h(cur) + 1e-6f) continue;   // 过期堆条目
        const int ci = cur % kN, cj = cur / kN;
        for (int k = 0; k < 8; ++k) {
            const int ni = ci + di[k], nj = cj + dj[k];
            if (ni < 0 || ni >= kN || nj < 0 || nj >= kN) continue;
            const int nid = nj * kN + ni;
            if (!passable(nid)) continue;
            if (di[k] != 0 && dj[k] != 0 &&                  // 对角移动：两正交邻格须至少一通
                grid_[size_t(cj) * kN + ni] != 0 && grid_[size_t(nj) * kN + ci] != 0)
                continue;
            // 步代价 = 格长（正交 1 / 对角 1.414）+ 方向切换代价（dir_penalty_=0 时恒为 0，
            // 与旧八格距离代价逐位一致）。切换判定：本步方向 k ≠ 到达 cur 的方向。
            const float step = (di[k] && dj[k]) ? 1.4142136f : 1.0f;
            const float extra = (dirArr[size_t(cur)] >= 0 && k != dirArr[size_t(cur)])
                                    ? dir_penalty_ : 0.0f;
            const float ng = g[size_t(cur)] + step + extra;
            if (ng < g[size_t(nid)] - 1e-6f) {
                g[size_t(nid)] = ng;
                from[size_t(nid)] = cur;
                dirArr[size_t(nid)] = static_cast<signed char>(k);
                open.push({ng + h(nid), nid});
            }
        }
    }
    if (!found) return {};

    // ---- 回溯 + string-pull 拉直（锚点视线自由就跳过中间格点）----
    std::vector<int> cells;
    for (int c = goalC; c != -1; c = from[size_t(c)]) cells.push_back(c);
    std::reverse(cells.begin(), cells.end());
    std::vector<std::pair<float, float>> out;
    std::pair<float, float> anchor{sx, sy}, prev{};
    bool has_prev = false;
    for (size_t k = 1; k < cells.size(); ++k) {
        std::pair<float, float> p{(float(cells[k] % kN) + 0.5f) * kCell,
                                  (float(cells[k] / kN) + 0.5f) * kCell};
        if (k == cells.size() - 1) p = {gx, gy};             // 末点用精确终点
        if (has_prev && !segFree(anchor.first, anchor.second, p.first, p.second)) {
            out.push_back(prev);                             // 前一格点必须保留
            anchor = prev;
        }
        prev = p;
        has_prev = true;
    }
    out.push_back({gx, gy});                                 // 相邻保留点间必通（≤1.41cm 邻格）
    return out;
}

} // namespace motion
