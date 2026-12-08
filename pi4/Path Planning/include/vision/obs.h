#pragma once
// obs.h -- Python 视觉 -> C++ 规划的文本观测行（TCP，一行一条）
//
// 现有行（disk/block/ring/landmark/qr/lost）见 pi4/vision/detect/obs_client.py。
// V2 新增抓取行（本文件先只实现它）：
//
//   grasp <t> <x_mm> <y_mm> <z_mm> <du_px> <dv_px> <conf>
//
// 字段口径：
//   t      发送端单调时钟，秒
//   x/y/z  物块顶面中心，相机系 mm（x 右、y 下、z 沿光轴向前）
//   du/dv  伺服目标像素 - 当前像素，px；符号由外环/机构方向决定
//   conf   0..1
//
// 解析纪律：字段数必须精确；所有数必须是有限值；t>=0、z>0、0<=conf<=1。
// 不合法返回 false，不把半条数据塞给控制环。

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace vision {

struct GraspObs {
    double t = 0.0;
    float  x_mm = 0.0f;
    float  y_mm = 0.0f;
    float  z_mm = 0.0f;
    float  du_px = 0.0f;
    float  dv_px = 0.0f;
    float  conf = 0.0f;
};

namespace obs_detail {

inline std::vector<std::string> splitWs(const std::string& s) {
    std::vector<std::string> out;
    size_t i = 0;
    while (i < s.size()) {
        while (i < s.size() &&
               (s[i] == ' ' || s[i] == '\t' || s[i] == '\r' || s[i] == '\n')) {
            ++i;
        }
        size_t j = i;
        while (j < s.size() &&
               !(s[j] == ' ' || s[j] == '\t' || s[j] == '\r' || s[j] == '\n')) {
            ++j;
        }
        if (j > i) out.emplace_back(s.substr(i, j - i));
        i = j;
    }
    return out;
}

inline bool toDouble(const std::string& s, double& out) {
    if (s.empty()) return false;
    char* end = nullptr;
    errno = 0;
    const double v = std::strtod(s.c_str(), &end);
    if (end != s.c_str() + s.size()) return false;
    if (errno == ERANGE) return false;
    if (!std::isfinite(v)) return false;
    out = v;
    return true;
}

} // namespace obs_detail

// 解析一行 grasp；失败时 err 可给出原因（不保证线程安全，调用方自备）。
inline bool parseGraspLine(const std::string& line, GraspObs& out,
                           std::string* err = nullptr) {
    const auto tok = obs_detail::splitWs(line);
    auto fail = [&](const char* msg) {
        if (err) *err = msg;
        return false;
    };
    if (tok.size() != 8) return fail("grasp 需要 8 个字段（kind + 7）");
    if (tok[0] != "grasp") return fail("不是 grasp 行");

    double v[7];
    for (int i = 0; i < 7; ++i) {
        if (!obs_detail::toDouble(tok[i + 1], v[i])) return fail("字段不是有限数字");
    }
    if (v[0] < 0.0) return fail("t 不能为负");
    if (!(v[3] > 0.0)) return fail("z 必须 > 0");
    if (v[6] < 0.0 || v[6] > 1.0) return fail("conf 必须在 [0,1]");

    GraspObs o;
    o.t = v[0];
    o.x_mm = float(v[1]);
    o.y_mm = float(v[2]);
    o.z_mm = float(v[3]);
    o.du_px = float(v[4]);
    o.dv_px = float(v[5]);
    o.conf = float(v[6]);
    out = o;
    return true;
}

// 生成一行 grasp；字段格式必须与 Python obs_client.fmt_grasp 逐字节一致。
inline std::string formatGraspLine(const GraspObs& o) {
    char buf[256];
    std::snprintf(buf, sizeof(buf), "grasp %.3f %.2f %.2f %.2f %.2f %.2f %.3f",
                  o.t, double(o.x_mm), double(o.y_mm), double(o.z_mm),
                  double(o.du_px), double(o.dv_px), double(o.conf));
    return std::string(buf);
}

// ---------------------------------------------------------------- turntable
//
//   turntable <t> <0|1> <cw|ccw|na> <conf>
//
// 字段口径：
//   t      发送端单调时钟，秒；必须 >= 0
//   rot    0=转盘静止，1=转动中；只接受精确的 "0"/"1"
//   dir    cw/ccw/na；na **只**表示"从未判出过方向"（静止时保留最近方向）
//   conf   0..1；样本不足时 Python 侧给 0，调用方不得把 conf=0 当结论
//
// 语义约束：rot=1 时必须有方向，dir=na 视为坏行（转动却说不知道方向 = 自相矛盾）。
// 与 Python obs_client.fmt_turntable 逐字节一致。

struct TurntableObs {
    double t = 0.0;
    int rot = 0;
    std::string dir = "na";
    float conf = 0.0f;
};

inline bool parseTurntableLine(const std::string& line, TurntableObs& out,
                               std::string* err = nullptr) {
    const auto tok = obs_detail::splitWs(line);
    auto fail = [&](const char* msg) {
        if (err) *err = msg;
        return false;
    };
    if (tok.size() != 5) return fail("turntable 需要 5 个字段（kind + 4）");
    if (tok[0] != "turntable") return fail("不是 turntable 行");

    double t = 0.0;
    if (!obs_detail::toDouble(tok[1], t)) return fail("t 不是有限数字");
    if (t < 0.0) return fail("t 不能为负");

    if (tok[2] != "0" && tok[2] != "1") return fail("rot 只能是 0 或 1");
    const int rot = (tok[2] == "1") ? 1 : 0;

    if (tok[3] != "cw" && tok[3] != "ccw" && tok[3] != "na")
        return fail("dir 只能是 cw/ccw/na");
    if (rot == 1 && tok[3] == "na") return fail("rot=1 时不能 na");

    double conf = 0.0;
    if (!obs_detail::toDouble(tok[4], conf)) return fail("conf 不是有限数字");
    if (conf < 0.0 || conf > 1.0) return fail("conf 必须在 [0,1]");

    TurntableObs o;
    o.t = t;
    o.rot = rot;
    o.dir = tok[3];
    o.conf = float(conf);
    out = o;
    return true;
}

// 生成一行 turntable；调用方必须已保证 rot/dir/conf 合法（与 Python 侧同口径）。
inline std::string formatTurntableLine(const TurntableObs& o) {
    char buf[128];
    std::snprintf(buf, sizeof(buf), "turntable %.3f %d %s %.3f",
                  o.t, o.rot, o.dir.c_str(), double(o.conf));
    return std::string(buf);
}

} // namespace vision
