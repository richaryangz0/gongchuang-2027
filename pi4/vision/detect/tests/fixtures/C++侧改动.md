# C++ 侧要配合的三处改动（跨语言 fixture）

> 本目录的 `obs_lines.txt` 是**唯一**的观测行测试向量。Python 侧已经用
> `tests/test_obs_lines.py` 锁住了"格式化不漂"；C++ 侧还差下面三步才算闭环。
> 视觉代码搬进 `pi4/` 时，把这个文件一并放到 `Path Planning/tests/fixtures/obs_lines.txt`。

## 1. `include/vision/obs.h`：ring 的 idx 放宽到 1..6

```diff
-            if (m.idx < 1 || m.idx > 3) return fail("ring index out of 1..3");
+            // 2026-11-05：赛题每组 6 个同心环（外径 53/58/65/75/85/95），
+            // 环号 = 位置码 1..6。若最终确认只有 3 环，改回 1..3 并同步 obs_lines.txt。
+            if (m.idx < 1 || m.idx > 6) return fail("ring index out of 1..6");
```

文件头注释里 `ring <t> <station> <idx> ...` 那行的 `idx: 1..3` 也要改成 `1..6`。

## 2. `tests/test_obs_fixture.cpp`（新增）

```cpp
// test_obs_fixture.cpp —— 用 Python 侧同一份向量锁住观测行格式（2026-11-05）
// 契约：VALID 行必须解析成功且 formatObsLine 往返逐字节一致；BAD 行必须被拒。
#include <vision/obs.h>

#include <cstdio>
#include <fstream>
#include <string>

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "tests/fixtures/obs_lines.txt";
    std::ifstream f(path);
    if (!f) {
        std::printf("FAIL 打不开 %s（从源码根跑，或把路径当 argv[1] 传进来）\n", path.c_str());
        return 2;
    }
    int n_valid = 0, n_bad = 0, fail = 0;
    std::string line;
    while (std::getline(f, line)) {
        while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) line.pop_back();
        if (line.empty() || line[0] == '#') continue;
        const size_t sep = line.find('|');
        const std::string tag = (sep == std::string::npos) ? line : line.substr(0, sep);
        const std::string payload = (sep == std::string::npos) ? "" : line.substr(sep + 1);
        const bool want_valid = (tag == "VALID");
        const bool want_bad = (tag == "BAD");
        if (!want_valid && !want_bad) {
            std::printf("FAIL 未知前缀: %s\n", line.c_str());
            ++fail;
            continue;
        }
        vision::ObsMsg m;
        std::string err;
        const bool parsed = vision::parseObsLine(payload, m, &err);
        if (want_valid) {
            if (!parsed) {
                std::printf("FAIL 该解析成功: %s (%s)\n", payload.c_str(), err.c_str());
                ++fail;
            } else if (vision::formatObsLine(m) != payload) {
                std::printf("FAIL 往返不一致: %s -> %s\n",
                            payload.c_str(), vision::formatObsLine(m).c_str());
                ++fail;
            } else {
                ++n_valid;
            }
        } else {
            if (parsed) {
                std::printf("FAIL 该被拒绝: %s\n", payload.c_str());
                ++fail;
            } else {
                ++n_bad;
            }
        }
    }
    std::printf("obs fixture: valid=%d bad=%d fail=%d\n", n_valid, n_bad, fail);
    return fail ? 1 : 0;
}
```

## 3. `CMakeLists.txt`

```cmake
# 观测行格式跨语言锁定：和 vision/tests/fixtures/obs_lines.txt 是同一份
add_executable(vision_test_obs_fixture tests/test_obs_fixture.cpp)
target_link_libraries(vision_test_obs_fixture PRIVATE vision_core)
target_compile_options(vision_test_obs_fixture PRIVATE -Wall -Wextra)
add_test(NAME obs_fixture
         COMMAND vision_test_obs_fixture ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/obs_lines.txt)
set_tests_properties(obs_fixture PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
```

## 为什么值得做

现在是"Python 只测格式化、C++ 只测自己手写的字符串"。真出过的事故类型是：
一端把 `%.2f` 改成 `%.1f`、或 ring 的字段顺序换了、或 idx 范围改了 —— 两端测试
都还是绿的，直到上车才发现对端拒收/数值错位。这一份 fixture 让"改协议"必须先改
数据文件，两边测试同时红。
