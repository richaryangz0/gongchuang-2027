// test_obs_fixture.cpp -- 观测行 fixture 的 C++ 侧回归
//
// 读 pi4/vision/detect/tests/fixtures/obs_lines.txt（Python tests/test_obs_lines.py
// 读同一份），保证两端的字段格式没有漂移：
//
//   VALID| 行：C++ 解析必须成功，且 format 回去与原文**逐字节**一致
//   BAD|   行：C++ 解析必须失败（坏观测不许进控制环）
//
// 目前 C++ 侧只实现了 grasp / turntable 两个解析器；disk/block/ring/landmark/qr/lost
// 归视觉侧（Python）自测，这里跳过并计数，不冒充覆盖。
//
// 夹具路径由 CMake 的 OBS_FIXTURE_PATH 注入；没注入时退回相对路径（从源码目录跑）。

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <vision/obs.h>

#ifndef OBS_FIXTURE_PATH
#define OBS_FIXTURE_PATH "../vision/detect/tests/fixtures/obs_lines.txt"
#endif

static int g_checks = 0;
static int g_fails = 0;

#define CHECK(cond) do {                                                    \
    ++g_checks;                                                             \
    if (!(cond)) {                                                          \
        ++g_fails;                                                          \
        std::printf("    [FAIL] %s:%d  %s\n", __FILE__, __LINE__, #cond);   \
    }                                                                       \
} while (0)

namespace {

std::string firstToken(const std::string& s) {
    const auto tok = vision::obs_detail::splitWs(s);
    return tok.empty() ? std::string() : tok[0];
}

bool knownKind(const std::string& kind) {
    return kind == "grasp" || kind == "turntable";
}

} // namespace

int main() {
    std::FILE* f = std::fopen(OBS_FIXTURE_PATH, "rb");
    if (!f) {
        std::printf("[FAIL] 打不开 fixture: %s\n", OBS_FIXTURE_PATH);
        return 1;
    }

    std::vector<std::string> lines;
    {
        char buf[4096];
        while (std::fgets(buf, sizeof(buf), f)) {
            std::string line(buf);
            while (!line.empty() && (line.back() == '\n' || line.back() == '\r'))
                line.pop_back();
            lines.push_back(line);
        }
        std::fclose(f);
    }

    int valid_grasp = 0, valid_turntable = 0;
    int bad_turntable = 0, skipped = 0;

    for (const auto& raw : lines) {
        if (raw.empty() || raw[0] == '#') continue;

        bool is_valid = false;
        std::string payload;
        if (raw.rfind("VALID|", 0) == 0) {
            is_valid = true;
            payload = raw.substr(6);
        } else if (raw.rfind("BAD|", 0) == 0) {
            payload = raw.substr(4);
        } else {
            CHECK(false);   // fixture 行必须以 VALID|/BAD| 开头
            continue;
        }

        const std::string kind = firstToken(payload);
        if (!knownKind(kind)) {
            ++skipped;
            continue;
        }

        if (kind == "grasp") {
            vision::GraspObs o;
            std::string err;
            const bool ok = vision::parseGraspLine(payload, o, &err);
            if (is_valid) {
                ++valid_grasp;
                CHECK(ok);
                if (ok) CHECK(vision::formatGraspLine(o) == payload);
            } else {
                CHECK(!ok);
            }
            continue;
        }

        // turntable
        vision::TurntableObs o;
        std::string err;
        const bool ok = vision::parseTurntableLine(payload, o, &err);
        if (is_valid) {
            ++valid_turntable;
            CHECK(ok);
            if (ok) {
                CHECK(vision::formatTurntableLine(o) == payload);
                CHECK(o.t >= 0.0);
                CHECK(o.rot == 0 || o.rot == 1);
                CHECK(o.dir == "cw" || o.dir == "ccw" || o.dir == "na");
                CHECK(!(o.rot == 1 && o.dir == "na"));
                CHECK(o.conf >= 0.0f && o.conf <= 1.0f);
            }
        } else {
            ++bad_turntable;
            CHECK(!ok);
        }
    }

    // 覆盖度：fixture 里必须真的有三类方向（cw/ccw/na）和足够多的坏行
    CHECK(valid_grasp >= 2);
    CHECK(valid_turntable >= 3);
    CHECK(bad_turntable >= 6);
    std::printf("fixture: valid_grasp=%d valid_turntable=%d bad_turntable=%d skipped_other=%d\n",
                valid_grasp, valid_turntable, bad_turntable, skipped);

    std::printf("%s: checks=%d fails=%d\n", g_fails == 0 ? "PASS" : "FAIL", g_checks, g_fails);
    return g_fails == 0 ? 0 : 1;
}
