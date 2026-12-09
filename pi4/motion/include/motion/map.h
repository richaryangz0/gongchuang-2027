#pragma once
// map.h —— 全局地图 / 出发区 / 工位 / 禁行区（决策 #25、#29、#34；坐标依据 docs/competition-map.md §1~§2）
//
// 单一用户系全局地图：config/map_field.yaml。用户系原点 = 场地右下角，x+ 向左、y+ 向上
// （z 朝下右手系，θ=0 在 x+ 轴、正角朝 y+，即正旋转 = 俯视顺时针）。
// 文件内所有坐标**直接抄官方图纸数字，无任何换算**——2026-09-20 决策 #34：
// 曾用"两套地图系展开值"，手工换算把 zone1 粗加工对准位算到场外（-2.26 bug），故整层删除。
// 启停区抽签差异只有出发点：start_zone1 / start_zone2 两个顶层键，
// 运行时 selectStartZone(zone) 把选中的出发点写入 initial_pose（EKF 初值、停车目标都用它；
// 文件不再设 park 工位——停车 = 回出发点）。
//
// x86 机无 sudo 装不了 libyaml-cpp，自带"YAML 子集"解析器，只支持本文件语法：
//   start_zone1: {x: 0.14, y: 2.40, theta: 1.5708}  # 启停区1 出发点（激光初始位）
//   start_zone2: {x: 0.14, y: 0.28, theta: 1.5708}  # 启停区2 出发点
//   initial_pose: {x: 0.0, y: 0.0, theta: 1.5708}   # 可省，默认 {0,0,0}；被 selectStartZone 覆盖
//   forbidden:                                      # 禁行区矩形（不可通行，角点写反自动归一）
//     - {x0: 0.55, y0: 0.55, x1: 1.00, y1: 1.00}
//   stations:                                       # 命名工位（对准位姿）
//     raw: {x: 1.20, y: 2.22, theta: 1.5708}
//   waypoints:                                      # 通用航点序列（T5 旧用法保留）
//     - {x: 1.0, y: 0.0, theta: 0.0}                # theta/reverse/motion 可省
//                                                     # reverse: true|false|1|0（倒车腿，M1.5b-r1）
//                                                     # motion: auto|spin|translate（M1.6 路线B，缺省 auto）
//   params:                                         # 浮点参数（PlannerLimits 从这读）
//     v_max: 0.2
// 顶层键仅限任何段之前。注释(#)与空行忽略。等树莓派装上 yaml-cpp 后可整体替换实现，接口不变。
#include <cstdint>   // uint8_t（Motion 底层类型；GCC13 的 <string> 不再传递引入，缺了会炸 enum class）
#include <string>
#include <unordered_map>
#include <vector>

namespace motion {

// 腿运动类型（M1.6 路线B 耦合平移，决策 #36）：
//   AUTO       旧解耦"转向→直行→转向"三段（T5 兼容，缺省）
//   SPIN       原地转身到 theta——只允许出现在扫掠检查核准的安全枢轴点
//              （车中心离边界/禁区 ≥ 外接半径 0.198+裕量，决策 #35；单测锁定）
//   TRANSLATE  保持 theta 航向平移到 (x,y)：位置环用户系 P → R(−θ) 映射车体系速度，
//              麦轮横移/斜移，航向保持。贴边走廊、对准位进出全用它（零转身）
enum class Motion : uint8_t { AUTO, SPIN, TRANSLATE };

struct Waypoint {
    float x = 0, y = 0;
    float theta = 0;   // 到点后的目标朝向（弧度，用户系约定见文件头）
    // 腿属性（非工位属性）：true = 到达该点的这一段倒着开（车尾对目标、vx 为负）。
    // 用途：AUTO 腿的倒车语义（M1.5b-r1）。路线B 的 TRANSLATE 腿不需要 reverse——
    // 航向保持、平移方向由位置误差矢量决定，倒着平移与前进平移对麦轮等价。
    bool reverse = false;
    // 腿属性：true = 本腿不查静态矩形障碍（转盘外扩/板外扩禁区，决策 #42）。
    // 用途：工位对准/抓取腿——前缘伸进外扩区是放置/抓取几何的设计必然
    // （压板 10mm、抓取距盘 25mm），与"通过段不得侵入"的硬约束区分。
    bool rect_exempt = false;
    Motion motion = Motion::AUTO;
};

struct Rect {
    float x0 = 0, y0 = 0, x1 = 0, y1 = 0;   // 角点（解析时保证 x0<x1, y0<y1）
};

struct MapData {
    Waypoint initial_pose;   // 出发位姿（selectStartZone 写入；也可由文件 initial_pose 直接给）
    Waypoint start_zone[2];  // 出发点：[0]=启停区1 (0.14,2.40,+90°)，[1]=启停区2 (0.14,0.28,+90°)
    bool has_start[2] = {false, false};  // 对应 start_zoneN 是否出现在文件里
    std::vector<Rect> forbidden;                         // 禁行区 ×4
    std::unordered_map<std::string, Waypoint> stations;  // 命名工位：
                                                         //   qr / raw / raw_far
                                                         //   coarse1..3（环号沿 x+）
                                                         //   store1..3（环号沿 y+）
                                                         // （无 park：停车目标 = initial_pose）
    std::vector<Waypoint> waypoints;                     // 通用航点序列（旧 T5 用法）
    std::unordered_map<std::string, float> params;
};

// 纯函数（可单测）：解析失败返回 false，err 带行号说明
bool parseMapText(const std::string& text, MapData& out, std::string& err);

// 从文件加载（文件级错误：打不开/读不了）
bool loadMapFile(const std::string& path, MapData& out, std::string& err);

// 通用 key: value 浮点配置读取（2026-12-07 双起点速度参数档位）：
//   每行 "键: 数值"，# 起为注释，空行忽略；数值必须为正有限数。
//   供速度参数档位文件 speed_profile_z1.txt / z2.txt 使用（与地图 YAML 子集解耦）。
//   解析失败返回 false，err 带行号说明。
bool loadKeyFloatFile(const std::string& path,
                      std::unordered_map<std::string, float>& out,
                      std::string& err);

// 按抽签结果选出发区（zone ∈ {1,2}）：把 start_zone[zone-1] 写入 initial_pose。
// zone 非法或对应出发点缺失返回 false（带原因）。
bool selectStartZone(MapData& m, int zone, std::string& err);

// 组装任务骨架（M1.6 路线B 耦合平移版，决策 #36；前提：已 selectStartZone）：
//   出发 → qr(平移扫QR) → via_top → raw → raw_spin 原地转身 → 中轴走廊下行到粗加工
//   对准线(1.20,0.20) → [粗加工组] → 出场窗(正东→pivot_se 落轴转身→正西→正北进暂存)
//   → [暂存组] →（zone1: pivot_n 转身 / zone2: pivot_s 转身 → via_west → west_s）→ 回出发。
// 设计约束（用户规则 2026-09-21）：全程车廓扫掠不与禁区/边界外重叠——
// 转身只发生在安全枢轴（pivot_* / raw），贴边走廊全用 TRANSLATE（航向保持），
// 全程转身总量 ~360°（旧解耦骨架 ~1400°，量化随机游走误差源砍到 ~1/4）。
// 合法性由单测 mission_sweep_legal 锁定（SAT 凸包扫掠 vs 禁区膨胀/边界）。
// 缺工位返回 false（带原因）。
bool buildMissionSkeleton(MapData& m, int zone, std::string& err);

// 序列驱动版（决策 #47 通用启动模式，2026-09-22）：stations 为用户给定的工位名序列
// （如 {coarse1, coarse3, store1, store3}），空 = 缺省任务 {raw, coarse2, store2}。
// 规则：raw 只能排首位（北廊抓取位，固定出发段必经，写不写路径相同）；
//   粗加工组（coarse*）必须整体先于暂存组（store*）——出场窗是单向几何；
//   组内顺序自由（粗加工沿 y=0.20 对准线横移、暂存沿 x=2.20 纵移，两向都贴缘零侵）。
//   违例返回 false（带原因）。
bool buildMissionSkeleton(MapData& m, int zone,
                          const std::vector<std::string>& stations, std::string& err);

} // namespace motion
