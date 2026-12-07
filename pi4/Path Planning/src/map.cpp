#include <vision/map.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <utility>

namespace vision {

namespace {

std::string trim(const std::string& s) {
    size_t a = 0, b = s.size();
    while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

// 去掉行内 # 注释（不处理引号内 # ——本子集语法没有字符串值，够用）
std::string stripComment(const std::string& s) {
    const size_t p = s.find('#');
    return p == std::string::npos ? s : s.substr(0, p);
}

struct KV { std::string key; float val; std::string raw; };   // raw = 未转 float 的原始值（布尔字段用）

// 解析 "{k: v, k: v, ...}" 大括号内的 k:v 对
bool parseBraceKV(const std::string& s, std::vector<KV>& out, std::string& err, int line) {
    const size_t l = s.find('{'), r = s.find('}');
    if (l == std::string::npos || r == std::string::npos || r < l) {
        err = "第 " + std::to_string(line) + " 行：缺 { }";
        return false;
    }
    std::string body = s.substr(l + 1, r - l - 1);
    std::stringstream ss(body);
    std::string item;
    while (std::getline(ss, item, ',')) {
        const size_t c = item.find(':');
        if (c == std::string::npos) {
            err = "第 " + std::to_string(line) + " 行：项缺冒号 -> " + trim(item);
            return false;
        }
        const std::string raw = trim(item.substr(c + 1));
        out.push_back({trim(item.substr(0, c)), std::strtof(raw.c_str(), nullptr), raw});
    }
    return true;
}

// KV → Waypoint（只允许 x/y/theta/reverse/motion）。what 用于错误信息（如 "航点"、"工位 raw"）
bool kvToWaypoint(const std::vector<KV>& kv, Waypoint& wp,
                  std::string& err, int line, const std::string& what) {
    for (const auto& p : kv) {
        if      (p.key == "x")     wp.x = p.val;
        else if (p.key == "y")     wp.y = p.val;
        else if (p.key == "theta") wp.theta = p.val;
        else if (p.key == "reverse") {          // 布尔：true/false 或 1/0（M1.5b-r1 倒车腿）
            if      (p.raw == "true"  || p.raw == "1") wp.reverse = true;
            else if (p.raw == "false" || p.raw == "0") wp.reverse = false;
            else {
                err = "第 " + std::to_string(line) + " 行：" + what +
                      "reverse 需 true/false/1/0 -> " + p.raw;
                return false;
            }
        }
        else if (p.key == "rect_exempt") {      // 决策 #42：工位腿豁免矩形外扩禁区
            if      (p.raw == "true"  || p.raw == "1") wp.rect_exempt = true;
            else if (p.raw == "false" || p.raw == "0") wp.rect_exempt = false;
            else {
                err = "第 " + std::to_string(line) + " 行：" + what +
                      "rect_exempt 需 true/false/1/0 -> " + p.raw;
                return false;
            }
        }
        else if (p.key == "motion") {           // M1.6 路线B（决策 #36）：腿运动类型
            if      (p.raw == "auto")      wp.motion = Motion::AUTO;
            else if (p.raw == "spin")      wp.motion = Motion::SPIN;
            else if (p.raw == "translate") wp.motion = Motion::TRANSLATE;
            else {
                err = "第 " + std::to_string(line) + " 行：" + what +
                      "motion 需 auto/spin/translate -> " + p.raw;
                return false;
            }
        }
        else {
            err = "第 " + std::to_string(line) + " 行：未知" + what + "字段 -> " + p.key;
            return false;
        }
    }
    return true;
}

// KV → 禁行区矩形（x0/y0/x1/y1，角点顺序自动归一）
bool kvToRect(const std::vector<KV>& kv, Rect& r, std::string& err, int line) {
    for (const auto& p : kv) {
        if      (p.key == "x0") r.x0 = p.val;
        else if (p.key == "y0") r.y0 = p.val;
        else if (p.key == "x1") r.x1 = p.val;
        else if (p.key == "y1") r.y1 = p.val;
        else {
            err = "第 " + std::to_string(line) + " 行：禁行区未知字段 -> " + p.key;
            return false;
        }
    }
    if (r.x0 > r.x1) std::swap(r.x0, r.x1);
    if (r.y0 > r.y1) std::swap(r.y0, r.y1);
    return true;
}

} // namespace

bool parseMapText(const std::string& text, MapData& out, std::string& err) {
    out = MapData{};
    std::string section;   // "waypoints" / "params" / "forbidden" / "stations" / ""

    std::istringstream ss(text);
    std::string raw;
    int line = 0;
    while (std::getline(ss, raw)) {
        ++line;
        std::string s = trim(stripComment(raw));
        if (s.empty()) continue;

        const size_t brace = s.find('{');
        const size_t colon = s.find(':');

        // 顶层单行键（仅限任何段之前）：initial_pose / start_zone1 / start_zone2: {x: .., y: .., theta: ..}
        if (section.empty() && brace != std::string::npos &&
            colon != std::string::npos && colon < brace && s[0] != '-') {
            const std::string key = trim(s.substr(0, colon));
            Waypoint* dst = nullptr;
            if (key == "initial_pose") {
                dst = &out.initial_pose;
            } else if (key == "start_zone1" || key == "start_zone2") {
                const int zi = key.back() - '1';
                dst = &out.start_zone[zi];
                out.has_start[zi] = true;
            } else {
                err = "第 " + std::to_string(line) + " 行：未知顶层键 -> " + key;
                return false;
            }
            std::vector<KV> kv;
            if (!parseBraceKV(s.substr(colon + 1), kv, err, line)) return false;
            if (!kvToWaypoint(kv, *dst, err, line, key + " ")) return false;
            continue;
        }

        // 段声明：xxx:
        if (s.back() == ':' && s.find(' ') == std::string::npos) {
            section = s.substr(0, s.size() - 1);
            if (section != "waypoints" && section != "params" &&
                section != "forbidden" && section != "stations") {
                err = "第 " + std::to_string(line) + " 行：未知段 -> " + section;
                return false;
            }
            continue;
        }

        if (section == "waypoints" || section == "forbidden") {
            if (s[0] != '-') {
                err = "第 " + std::to_string(line) + " 行：列表项必须以 '- ' 开头";
                return false;
            }
            std::vector<KV> kv;
            if (!parseBraceKV(s.substr(1), kv, err, line)) return false;
            if (section == "waypoints") {
                Waypoint wp;
                if (!kvToWaypoint(kv, wp, err, line, "航点")) return false;
                out.waypoints.push_back(wp);
            } else {
                Rect r;
                if (!kvToRect(kv, r, err, line)) return false;
                out.forbidden.push_back(r);
            }
        } else if (section == "stations") {
            // 形如 "raw: {x: .., y: .., theta: ..}"
            const size_t b = s.find('{');
            if (colon == std::string::npos || b == std::string::npos || colon > b) {
                err = "第 " + std::to_string(line) + " 行：工位必须是 名称: {…} 形式";
                return false;
            }
            const std::string name = trim(s.substr(0, colon));
            if (name.empty()) {
                err = "第 " + std::to_string(line) + " 行：工位名为空";
                return false;
            }
            std::vector<KV> kv;
            if (!parseBraceKV(s.substr(colon + 1), kv, err, line)) return false;
            Waypoint wp;
            if (!kvToWaypoint(kv, wp, err, line, "工位 " + name + " ")) return false;
            if (!out.stations.emplace(name, wp).second) {
                err = "第 " + std::to_string(line) + " 行：工位重复定义 -> " + name;
                return false;
            }
        } else if (section == "params") {
            if (colon == std::string::npos || brace != std::string::npos) {
                err = "第 " + std::to_string(line) + " 行：参数必须是 key: 数值";
                return false;
            }
            out.params[trim(s.substr(0, colon))] = std::strtof(s.substr(colon + 1).c_str(), nullptr);
        } else {
            err = "第 " + std::to_string(line) + " 行：内容出现在任何段之前";
            return false;
        }
    }

    if (out.waypoints.empty() && out.stations.empty()) {
        err = "地图没有航点也没有工位（waypoints / stations 至少其一）";
        return false;
    }
    return true;
}

bool loadMapFile(const std::string& path, MapData& out, std::string& err) {
    std::ifstream f(path);
    if (!f) {
        err = "打不开地图文件: " + path;
        return false;
    }
    std::stringstream buf;
    buf << f.rdbuf();
    return parseMapText(buf.str(), out, err);
}

bool loadKeyFloatFile(const std::string& path,
                      std::unordered_map<std::string, float>& out,
                      std::string& err) {
    std::ifstream f(path);
    if (!f) {
        err = "打不开参数档位文件: " + path;
        return false;
    }
    out.clear();
    std::string raw;
    int line = 0;
    while (std::getline(f, raw)) {
        ++line;
        const std::string s = trim(stripComment(raw));
        if (s.empty()) continue;
        const size_t colon = s.find(':');
        if (colon == std::string::npos) {
            err = "参数档位第 " + std::to_string(line) + " 行：缺冒号 -> " + s;
            return false;
        }
        const std::string key = trim(s.substr(0, colon));
        const std::string val = trim(s.substr(colon + 1));
        if (key.empty() || val.empty()) {
            err = "参数档位第 " + std::to_string(line) + " 行：键或值为空";
            return false;
        }
        char* end = nullptr;
        const float v = std::strtof(val.c_str(), &end);
        if (end != val.c_str() + val.size() || !std::isfinite(v) || v <= 0.0f) {
            err = "参数档位第 " + std::to_string(line) + " 行：数值须为正有限数 -> " + val;
            return false;
        }
        out[key] = v;
    }
    return true;
}

bool selectStartZone(MapData& m, int zone, std::string& err) {
    if (zone != 1 && zone != 2) {
        err = "出发区必须是 1 或 2，收到 " + std::to_string(zone);
        return false;
    }
    if (!m.has_start[zone - 1]) {
        err = "地图缺少 start_zone" + std::to_string(zone) + " 出发点";
        return false;
    }
    m.initial_pose = m.start_zone[zone - 1];
    return true;
}

bool buildMissionSkeleton(MapData& m, int zone, std::string& err) {
    return buildMissionSkeleton(m, zone, {}, err);   // 缺省序列 = raw,coarse2,store2（决策 #47）
}

bool buildMissionSkeleton(MapData& m, int zone,
                          const std::vector<std::string>& seq_in, std::string& err) {
    // 工位表（map_field.yaml，单一来源）：翻译腿用工位自身 theta，转身腿由本函数给固定角。
    // 每条腿的扫掠合法性见 tests/test_m1.cpp mission_sweep_legal（SAT 凸包 vs 禁区膨胀）。
    // 对准位几何（决策 #46，2026-09-22"0.2 方案"）：红点距板贴的边界线 0.2m = 车前缘
    //   （激光）贴板外扩带外缘，全程零侵零豁免；孔在前缘前方 125mm，放块 = 机构前伸
    //   释放（reach 0.23 内）——取代旧"压板 10mm、孔前 65mm"的 0.14 方案。
    // 出场窗（决策 #45 直来直往 + #46 贴缘化）：正东 → 正南落 pivot_se → 转身 →
    //   正西对齐 → 正北进暂存；仅 pivot_se 落轴腿+转身腿保留 rect_exempt（贴边转身窗，
    //   豁免外扩、仍查真核/边界/块），其余腿全部交 A* 真查。
    // 发车第一步 qr_pre（骨架合成，非工位）：x+ 平移到 qr.x——车右缘距 QR 板面 100mm
    //   侧装摄像头工作距离（2026-09-21 用户更正：上轮 10mm 系笔误）。
    //
    // 决策 #47 通用启动模式：seq_in 为用户给定工位序列（空 = 缺省任务 raw→coarse2→store2）。
    std::vector<std::string> seq = seq_in;
    if (seq.empty()) seq = {"raw", "coarse2", "store2"};

    // 序列校验：名字合法 / raw 仅首位 / 粗加工组先于暂存组（出场窗单向）/ 相邻不重复，
    // 且至少一个 coarse*/store*（raw 单独成序列没有可放的板位，拒绝）。
    auto zoneOf = [](const std::string& n) {
        if (n == "raw") return 0;                    // 0 = 北廊抓取位（固定途经）
        if (n.rfind("coarse", 0) == 0) return 1;     // 1 = 粗加工组
        if (n.rfind("store", 0) == 0) return 2;      // 2 = 暂存组
        return -1;
    };
    {
        int last_zone = 0;
        bool have_station = false;
        for (size_t i = 0; i < seq.size(); ++i) {
            const int z = zoneOf(seq[i]);
            if (z < 0) {
                err = "未知工位 '" + seq[i] + "'（可用：raw / coarse1..3 / store1..3）";
                return false;
            }
            if (z == 0 && i != 0) {
                err = "raw 只能排在序列首位（北廊抓取位在固定出发段上）";
                return false;
            }
            if (z > 0) {
                if (z < last_zone) {
                    err = "暂存工位之后不能再回粗加工（出场窗单向）-> " + seq[i];
                    return false;
                }
                last_zone = z;
                have_station = true;
            }
            if (i > 0 && seq[i] == seq[i - 1]) {
                err = "相邻重复工位 -> " + seq[i];
                return false;
            }
        }
        if (!have_station) {
            err = "工位序列需含至少一个粗加工/暂存工位（coarse1..3 / store1..3）";
            return false;
        }
    }

    // 需要的工位 = 固定出发/走廊/枢轴/停车集合 + 序列工位（缺哪个报哪个，m3 单测锚 via_top）
    std::vector<std::string> need = {"qr", "via_top", "raw", "raw_spin", "pivot_se"};
    if (zone == 1) need.push_back("pivot_n");
    else           need.insert(need.end(), {"pivot_s", "via_west", "west_s"});
    need.push_back(zone == 1 ? "park1" : "park2");
    for (const auto& n : seq)
        if (std::find(need.begin(), need.end(), n) == need.end()) need.push_back(n);
    for (const auto& n : need) {
        if (m.stations.count(n) == 0) {
            err = std::string("骨架缺工位 -> ") + n;
            return false;
        }
    }
    const auto S = [&](const std::string& k) -> const Waypoint& { return m.stations.at(k); };
    const auto T = [](float x, float y, float th) {   // TRANSLATE 腿航点
        Waypoint w; w.x = x; w.y = y; w.theta = th; w.motion = Motion::TRANSLATE; return w;
    };
    const auto TE = [&T](float x, float y, float th) {  // 同 T + 豁免矩形外扩禁区（决策 #42）：
        // 工位抓取/落轴腿——前缘伸进外扩区（抓取距盘 25mm / pivot_se 贴边转身窗）是
        // 放置与转身几何的设计必然；决策 #46 后对准/进站腿已全部零豁免，只剩这一类
        Waypoint w = T(x, y, th); w.rect_exempt = true; return w;
    };
    const auto P = [](float x, float y, float th) {   // SPIN 枢轴航点（安全转身）
        Waypoint w; w.x = x; w.y = y; w.theta = th; w.motion = Motion::SPIN; return w;
    };
    const auto PE = [&P](float x, float y, float th) {  // 同 P + 豁免标记（SPIN 腿不走 A*，
        Waypoint w = P(x, y, th); w.rect_exempt = true; return w;   //   纯语义自文档，决策 #46）
    };
    constexpr float kHalfPi = 1.5707963f;
    constexpr float kAlignY = 0.20f;   // 粗加工对准线（决策 #46）：前缘贴粗板外扩带外缘零侵
    constexpr float kLaserSwing = 0.14f;   // 转身前后激光摆动量 = 杆臂（θ=-90°→0°，车中心不动）

    const Waypoint& qr = S("qr");
    const Waypoint& via_top = S("via_top");
    const Waypoint& raw = S("raw");
    const Waypoint& raw_spin = S("raw_spin");
    const Waypoint& pivot_se = S("pivot_se");
    const Waypoint& park = S(zone == 1 ? "park1" : "park2");
    // 发车一步斜腿（决策 #44，用户"两段正交不如一段斜线"）：出发点 → qr_pre=(qr.x, 内收 y)
    // 合并成一条 TRANSLATE 斜腿——向场心内收 10cm 与 x+ 10cm 同时完成。
    const float inset_dy = (zone == 1) ? -0.10f : 0.10f;      // 决策 #43 启停内收（仅发车，停车改贴角）

    m.waypoints.clear();
    // ---- 固定出发段：发车斜腿 → 贴右边界北上扫 QR → via_top 拐点 → raw 抓取 → 南退 → 转身 ----
    m.waypoints.push_back(T(qr.x, m.initial_pose.y + inset_dy, m.initial_pose.theta)); // 发车斜腿（=qr_pre）
    m.waypoints.push_back(T(qr.x, qr.y, qr.theta));               // 贴右边界北上扫QR（车中心落在板带中点 y=1.20）
    m.waypoints.push_back(T(via_top.x, via_top.y, via_top.theta));// 北上拐点
    m.waypoints.push_back(TE(raw.x, raw.y, raw.theta));           // 斜切到原料抓取停位（前缘距盘 25mm，豁免转盘外扩）
    m.waypoints.push_back(TE(raw_spin.x, raw_spin.y, raw.theta)); // 南退 14cm 到转身位（SPIN 腿只对准航向
                                                                  //   不消费 (x,y)——南退必须显式平移腿，
                                                                  //   否则车停在 raw 原地转身扫掠撞盘）
    m.waypoints.push_back(P(raw_spin.x, raw_spin.y, -kHalfPi));   // raw_spin 原地转身：面盘→面南下行
                                                                  //   （中心(1.2,2.01)扫掠北缘 2.208 对盘净 107mm）
    // ---- 粗加工组（决策 #46）：中轴走廊下行到对准线 (1.20,0.20)——前缘贴外扩带外缘
    //      零侵（终点格心 y=0.205 在带外，A* 直连），不豁免交 A* 真查；组内沿对准线
    //      横移依次访问（前后缘都在带外，两向贴缘零侵）。
    m.waypoints.push_back(T(1.20f, kAlignY, -kHalfPi));           // 走廊下行对准（x=1.20 对 F1/F3 膨胀界净 30mm）
    float cur_x = 1.20f;
    for (const auto& n : seq) {
        if (zoneOf(n) != 1) continue;
        const Waypoint& s = S(n);
        if (s.x != cur_x) {
            m.waypoints.push_back(T(s.x, kAlignY, s.theta));      // 对准线横移（不豁免=真查）
            cur_x = s.x;
        }
    }
    // ---- 出场窗（粗→暂存单向，决策 #45 直来直往 + #46 贴缘化）：正东（车顶缘 0.48 <
    //      F3 膨胀界 0.52 净 40mm）→ 正南 2cm 落 pivot_se（豁免）→ 转身 0°（激光摆到
    //      (2.32,0.32)，扫掠圆对粗板带 x 向净 442mm / 对 F3 膨胀 x 向净 102mm）→
    //      正西对齐暂存对准线 → 正北进暂存（前缘贴带内缘零侵，不豁免）。
    m.waypoints.push_back(T(pivot_se.x, kAlignY, -kHalfPi));      // 正东平移（全程带外，不豁免=真查）
    m.waypoints.push_back(TE(pivot_se.x, pivot_se.y, -kHalfPi));  // 正南 2cm 落枢轴（豁免外扩，仍查真核/边界/块）
    m.waypoints.push_back(PE(pivot_se.x, pivot_se.y, 0.0f));      // 右下枢轴：-90°→0°（贴边转身窗，豁免标记）
    m.waypoints.push_back(T(S("store2").x, pivot_se.y + kLaserSwing, 0.0f)); // 转身后激光 (2.32,0.32)
                                                                  //   正西对齐暂存对准线（不豁免）
    // ---- 暂存组：沿 x=2.20 纵移依次访问（前缘贴外扩带内缘零侵，两向不豁免）。
    float cur_y = pivot_se.y + kLaserSwing;                       // 转身窗西移后的激光 y（0.32）
    for (const auto& n : seq) {
        if (zoneOf(n) != 2) continue;
        const Waypoint& s = S(n);
        if (s.y != cur_y) {
            m.waypoints.push_back(T(s.x, s.y, s.theta));          // 纵移进站/换环（不豁免=真查）
            cur_y = s.y;
        }
    }
    // ---- 回程：贴缘纵移到回程枢轴纬度 → 原地转身 → 西廊 → 贴角停车（决策 #44）。
    if (zone == 1) {
        const Waypoint& pivot_n = S("pivot_n");
        m.waypoints.push_back(T(pivot_n.x, pivot_n.y, 0.0f));     // 正北出暂存（前缘 x 2.20→2.18 贴缘零侵，不豁免）
        m.waypoints.push_back(P(pivot_n.x, pivot_n.y, kHalfPi));  // 右上枢轴：0°→+90°
        // 回程中继（决策 #44）：pivot_n 直奔贴角停车会贴顶横穿转盘外扩区（y≈2.38 段），
        //   先回落 via_top（y=2.15）再北上停车，两腿全程避开转盘外扩 x∈[0.90,1.50]
        m.waypoints.push_back(T(via_top.x, via_top.y, via_top.theta));
    } else {
        const Waypoint& pivot_s = S("pivot_s");
        const Waypoint& via_west = S("via_west");
        const Waypoint& west_s = S("west_s");
        m.waypoints.push_back(TE(pivot_s.x, pivot_s.y, 0.0f));    // 南下+东漂 6cm 落 pivot_s（工位出场窗：
                                                                  //   x 进暂存外扩带 ≤60mm，豁免；store3 起步
                                                                  //   对 F4 膨胀界净 40mm）
        m.waypoints.push_back(P(pivot_s.x, pivot_s.y, kHalfPi));  // 右下枢轴：0°→+90°
        m.waypoints.push_back(T(via_west.x, via_west.y, via_west.theta)); // 先爬高再西行：车尾避开粗加工环块带
        m.waypoints.push_back(T(west_s.x, west_s.y, west_s.theta));    // 西走廊（禁区以南）
    }
    m.waypoints.push_back(T(park.x, park.y, park.theta)); // 停车贴角（决策 #44：车外缘离墙 1cm，激光=前缘语义换算）
    return true;
}

} // namespace vision
