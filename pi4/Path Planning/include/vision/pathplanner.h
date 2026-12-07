#pragma once
// pathplanner.h —— 分段网格 A* 避障（M1.7，2026-09-21 用户指令"好了的话就开始A星"）
//
// 职责：对任务骨架（buildMissionSkeleton，路线B+L形避角）的每条 TRANSLATE 腿做
//   "等航向平移"的避障细化——黑块（决策 #26，10mm 高 40×40 足迹）位置向量注入后，
//   在 1cm 网格上为**激光参考点**搜索一条绕障路径，输出途经点序列插入腿内；
//   PlannerNode 保持航向逐点平移（麦轮横移），转身仍只发生在骨架安全枢轴（决策 #35）。
//
// 关键建模（与 sweep_check.py / mission_sweep_legal 同一几何口径）：
//   - 位姿参考点 = 红点激光；车中心 = 激光 − 0.14·(cosθ,sinθ)（决策 #35 杆臂）；
//     车体按 0.28×0.28 外接方保守处理（凹形廓忽略，偏安全）。
//   - 障碍三类的 hard 规则与 sweep_check 一致：
//       边界（出 [0,2.4]² 即撞，裕量 0——贴边行驶是已知接受的 FLUSH 设计）；
//       禁行区（重叠即撞，裕量 0——骨架对禁区已有 ≥34mm 实际净距）；
//       黑块（40×40 足迹 + 20mm 硬裕量——控制误差吸收层）。
//   - 给定航向 θ，激光点的禁行区域 = 每个障碍矩形 R 扩张车体投影后沿杆臂平移：
//       x ∈ [R.x0 + kLaser·cosθ − e, R.x1 + kLaser·cosθ + e]
//       y ∈ [R.y0 + kLaser·sinθ − e, R.y1 + kLaser·sinθ + e]
//     其中 e = 0.14·(|cosθ|+|sinθ|) 为旋转外接方的半轴投影。轴对齐航向（0/±90/180°，
//     骨架全部腿都是）时 e=0.14，公式**精确**；斜航向时是保守外包（安全侧）。
//     因此每个航向一张 240×240 占用网格（按度数缓存），A* 只搜自由格。
//
// 分段语义：planLeg 只规划**单腿**（等航向），调用方（PlannerNode）在每条腿开始时
//   用最新物块集懒规划——中途新发现的块下一腿自动生效，当前腿可 setBlocks 强制重规划。
//   直线可行时直接返回终点（不跑 A*），无块场景与 d-T9 行为完全一致。
// 无路（返回空）由调用方兜底直连并告警——比急停更适合 M1 阶段（sim 物块是注入的）。
#include <vision/map.h>

#include <cstdint>
#include <utility>
#include <vector>

namespace vision {

struct BlockObstacle {
    float x, y;   // 世界系块心（40×40 足迹；与 sweep_check.py BLOCK_HALF=0.02 一致）
};

// 静态矩形障碍（决策 #42 用户拍板"地标外扩当禁区"）：转盘跑道外扩 + 矩形板外扩，
// 各自带硬裕量。工位对准/抓取腿（Waypoint::rect_exempt）豁免外扩禁区——前缘伸进
// 外扩区是放置几何（压板 10mm / 抓取距盘 25mm）的设计必然；但 core=true 的
// "硬核矩形"（转盘真盘投影）**豁免腿也查**——撞盘 = 真碰，豁免只合法化外扩环带，
// 不合法化贴上边界绕行时扫过真盘本体（d-T15 块场景实证 16.8mm 标称撞盘后加）。
struct RectObstacle {
    float x0, y0, x1, y1;
    float margin;   // 硬裕量 m
    bool core = false;   // true = 硬核（rect_exempt 腿仍查）；false = 外扩禁区（可豁免）
};

class PathPlanner {
public:
    // ---- 几何常数（唯一权威，与 config.h / sweep_check.py 对齐）----
    static constexpr float kField = 2.4f;        // 场地边长
    static constexpr float kCell = 0.01f;        // 网格 1cm（与可转身区域验算同分辨率）
    static constexpr int kN = 240;               // kField / kCell
    static constexpr float kCarHalf = 0.14f;     // 车外接方半边长
    static constexpr float kLaser = 0.14f;       // 车中心在激光正后方（决策 #35）
    static constexpr float kBlockHalf = 0.02f;   // 物块半边（40×40 足迹）
    static constexpr float kBlockMargin = 0.02f; // 物块硬裕量 20mm
    static constexpr float kForbiddenMargin = 0.03f;
    // 禁区规划裕量 30mm（d-T15 双块场景教训：A* 绕行必然贴着障碍裕量层走最短路——
    // 物块有 20mm 裕量层净 20mm，禁区裕量 0 则贴本体走，est-truth 扰动 ~5-7mm 吃穿
    // → 回程绕行真值侵 F4 达 7mm×556 处。30mm 后北绕净 35mm。骨架最近点
    // raw_spin 格心 x=1.205 距 F4 判定缘 1.23 余 25mm，不杀骨架腿）

    explicit PathPlanner(const MapData& map);    // 拷贝禁区矩形（不持引用，避免悬垂）

    // 物块注入（世界系）：清网格缓存，下一次 planLeg 用新块集。
    void setBlocks(const std::vector<BlockObstacle>& blocks);
    const std::vector<BlockObstacle>& blocks() const { return blocks_; }

    // 静态矩形障碍注入（转盘外扩/板外扩禁区，决策 #42）：同清缓存。构造后注入一次，运行期不变。
    void setRects(const std::vector<RectObstacle>& rects) { rects_ = rects; grid_key_ = -999; }

    // A* 平移方向切换代价（单位 = 等效格代价，2026-12-05 时间代价实验）：
    //   网格搜索中相邻两步平移方向不同时附加此代价——建模麦轮横移"换向 = 减速→换向→
    //   加速"的时间损耗（P 环逐点跟踪在拐点处固有降速）。默认 0 = 纯 octile 距离代价，
    //   与旧行为逐位一致（零回归）；>0 时 A* 偏好少换向路径。
    //   单位换算：penalty_cells = T_switch[s] · v_max[m/s] / kCell[m]（1 格 = 0.05s @0.2m/s）。
    //   可容许性：octile 启发不含此代价，而额外代价 ≥0，故启发仍可容许（最优性保持）。
    //   负值防御性钳到 0：负切换代价会让边代价低于 octile 下界、启发失效（次优解风险）。
    void setDirPenalty(float cells) { dir_penalty_ = cells < 0.0f ? 0.0f : cells; }

    // 车系块心 → 世界系：world = pose + R(θ)·(fwd, side)，R 与 TRANSLATE 的
    // v_b = R(−θ)·v_u 互逆（planner_node.cpp 同一约定）。黑块位置向量注入用（决策 #26）。
    static BlockObstacle carFrameToWorld(float fwd, float side,
                                         float px, float py, float pth);

    // 碰撞查询：激光位姿 (x,y,θ) 的车外接方是否撞 边界/禁区/物块(+20mm)。测试与 LOS 校验共用。
    bool collides(float x, float y, float theta) const;

    // 单腿规划：等航向 theta 从 (sx,sy) 平移到 (gx,gy)。
    // with_rects=false：跳过静态矩形障碍（决策 #42 工位豁免腿——对准/抓取前缘伸进
    // 外扩区是设计必然，但仍查边界/禁区/黑块）。返回激光点途经序列
    // （**不含起点、含终点**；直线可行时只含终点 1 个点）。
    // 无路返回空向量（调用方兜底）。theta 非轴对齐时用保守外包网格（骨架不出现）。
    std::vector<std::pair<float, float>> planLeg(float sx, float sy,
                                                 float gx, float gy, float theta,
                                                 bool with_rects = true) const;

private:
    struct RectF { float x0, y0, x1, y1; };

    // 激光点 (x,y) 在航向 theta 下是否落在障碍（已按车体投影+杆臂平移）内；
    // with_rects=false 跳过 ④ 静态矩形障碍（工位豁免腿，决策 #42）
    bool pointBlocked(float x, float y, float theta, bool with_rects = true) const;

    // 按航向（四舍五入到整度作缓存键，with_rects 并入键位）重建占用网格；
    // 轴对齐航向精确，斜航向保守。
    void rebuildGrid(int deg, bool with_rects) const;
    static int thetaDeg(float theta);            // 弧度 → [0,360) 整度

    std::vector<RectF> forbidden_;               // 禁行区（裕量 0，hard=重叠）
    std::vector<BlockObstacle> blocks_;          // 动态物块（+20mm 裕量）
    std::vector<RectObstacle> rects_;            // 静态矩形障碍（转盘包络，各自裕量）
    mutable std::vector<uint8_t> grid_;          // kN*kN 占用（1=禁行），按 (航向,with_rects) 缓存
    mutable int grid_key_ = -999;                // 当前缓存网格键 = deg*2 + (with_rects?0:1)
    float dir_penalty_ = 0.0f;                   // 平移方向切换代价（等效格数，默认 0=距离代价）
};

} // namespace vision
