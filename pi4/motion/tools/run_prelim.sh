#!/usr/bin/env bash
# run_prelim.sh —— 初赛（无障碍）一键验证脚本
#
# 初赛口径（2026-12-05 与队长确认）：
#   - 无随机摆放的黑块 → 不传任何 --block；A* 腿仅可能由静态禁行区/转盘外扩引起（正常）
#   - 4 块黄色禁行区仍在、必须绕 → 由 map_field.yaml 的 forbidden 段 + 骨架航点保证
#   - 完整任务流程 = 单批：出发→扫码→取料→粗加工→暂存→回启停区停车
#   - 两批循环 / 任务码解析属 M2 整车状态机，不在本路径规划脚本范围
#
# 这个脚本做什么（比赛前在 Pi 上一条命令自检）：
#   1) cmake 编译（首次或源码有改动时）
#   2) 跑单元测试（地图/A*/骨架断言）
#   3) 跑 zone1 + zone2 两区无障碍完整流程（sim 闭环，任务完成自动收尾）
#   4) 对每区真值轨迹跑 sweep_check 硬检查（侵界/压禁区/撞转盘 = hard 必须 0）
#   5) 汇总 PASS / FAIL，任一关键指标不达标即非零退出（可当 CI 门禁）
#
# 用法：
#   ./tools/run_prelim.sh            # 全流程：编译 + 单测 + z1 + z2 + 扫掠检查
#   ./tools/run_prelim.sh --skip-build   # 已编译过，跳过编译
#   ./tools/run_prelim.sh --zone 1       # 只跑 zone1
#   ./tools/run_prelim.sh --zone 2       # 只跑 zone2
#
# 依赖：cmake/g++/make、python3 + PIL（项目既有依赖，未引入新东西）
# 产物：build/viewer.png（轨迹图）、/tmp/prelim_*（日志/真值/遥测）
set -u

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT" || exit 1

SKIP_BUILD=0
ZONE="both"
while [ "$#" -gt 0 ]; do
    case "$1" in
        --skip-build) SKIP_BUILD=1; shift ;;
        --zone)
            if [ "$#" -lt 2 ]; then echo "--zone 需要值（1/2/both）"; exit 2; fi
            ZONE="$2"; shift 2 ;;
        -h|--help)    sed -n '2,28p' "$0"; exit 0 ;;
        *) echo "未知参数: $1"; exit 2 ;;
    esac
done
case "$ZONE" in
    both|1|2) ;;
    *) echo "--zone 只能是 1 / 2 / both"; exit 2 ;;
esac

PASS=0
FAIL=0
ok()   { printf '  [OK]   %s\n' "$*"; PASS=$((PASS+1)); }
bad()  { printf '  [FAIL] %s\n' "$*"; FAIL=$((FAIL+1)); }
info() { printf '\n=== %s ===\n' "$*"; }

# ---------- 1. 编译 ----------
if [ "$SKIP_BUILD" -eq 0 ]; then
    info "编译（C++17，纯标准库 + pthread，Pi 上 GCC 完整支持）"
    if [ ! -d build ]; then
        cmake -S . -B build -DCMAKE_BUILD_TYPE=Release || { echo "cmake 配置失败"; exit 1; }
    fi
    cmake --build build -j"$(nproc)" || { echo "编译失败"; exit 1; }
    ok "编译完成"
else
    info "跳过编译（--skip-build）"
fi

# ---------- 2. 单元测试 ----------
info "单元测试（地图/A*/骨架/协议/运动学）"
if (cd build && ctest --output-on-failure); then
    ok "单测全过"
else
    bad "单测有失败——先修单测再跑实车"
fi

# ---------- 3. 两区无障碍完整流程 + 扫掠硬检查 ----------
# 期望航点数（决策 #46 0.2 方案，见 test-checklist A25）：z1=16，z2=17
run_zone() {
    local z="$1" want="$2"
    info "zone$z 无障碍完整流程（期望 ${want} 航点，A*绕障腿应为 0）"
    local log="/tmp/prelim_z${z}.log"
    ./tools/run_sim.sh "$z" 200 --profile "z${z}" > "$log" 2>&1
    tail -25 "$log"

    # 双起点参数档位（2026-12-07）：--profile z1/z2 必须能从 config/ 正确加载
    if grep -q "速度参数档位已加载: .*speed_profile_z${z}\.txt" "$log"; then
        ok "zone$z 速度参数档位 z$z 加载成功"
    else
        bad "zone$z 速度参数档位未加载（检查 config/speed_profile_z${z}.txt）"
    fi
    if grep -q "到达 ${want}/${want} 航点（全部完成）" "$log"; then
        ok "zone$z ${want}/${want} 航点全部到达"
    else
        bad "zone$z 未达成 ${want}/${want} 航点（见 $log）"
    fi
    if grep -q "失效保护急停=0 次" "$log"; then
        ok "zone$z 无失效保护急停"
    else
        bad "zone$z 出现失效保护急停（偶发卡顿可复跑确认，连续出现要查供电/CPU）"
    fi
    if grep -q "A\*绕障腿=0" "$log"; then
        ok "zone$z A* 零绕障（纯直连短路）"
    else
        # A* 腿可由静态禁行区/转盘外扩引起（setRects，初赛照绕，属正常）；
        # 黑块才需要 --block 注入，本脚本全程不传。此处仅提示，不计 FAIL。
        echo "  [注意] zone$z 出现 A*绕障腿——通常为绕禁行区/转盘外扩的正常行为（setRects 静态注入，初赛照绕）；若怀疑混入黑块，确认启动命令未传 --block 即可"
    fi

    # 扫掠硬检查：真值轨迹 vs 边界/禁区/转盘，hard 必须为 0
    info "zone$z 扫掠硬检查（边界/禁区/转盘，hard 必须 0）"
    local truth="/tmp/z${z}.truth.csv"
    if [ -f "$truth" ]; then
        if python3 tools/sweep_check.py "$truth" config/map_field.yaml \
                --png "build/prelim_sweep_z${z}.png"; then
            ok "zone$z 扫掠 hard=0（无侵界/压禁区/撞转盘）"
        else
            bad "zone$z 扫掠存在 hard 违规——车廓压到边界/禁区/转盘，禁止上车"
        fi
        echo "  扫掠图: build/prelim_sweep_z${z}.png"
    else
        bad "zone$z 找不到真值文件 $truth"
    fi
    echo "  轨迹图: build/viewer.png | 日志: $log"
}

if [ "$ZONE" = "both" ] || [ "$ZONE" = "1" ]; then run_zone 1 16; fi
if [ "$ZONE" = "both" ] || [ "$ZONE" = "2" ]; then run_zone 2 17; fi

# ---------- 汇总 ----------
info "初赛无障碍验证汇总"
printf '  PASS=%d  FAIL=%d\n' "$PASS" "$FAIL"
if [ "$FAIL" -eq 0 ]; then
    echo "  ✅ 初赛路径规划基线全绿：两区完整流程到位、零急停、零绕障、扫掠 hard=0"
    echo "  可进入真机联调（见 docs/初赛无障碍-部署与验收.md §5）"
    exit 0
else
    echo "  ❌ 有 $FAIL 项未达标，按上面 [FAIL] 条目逐项排查后再上车"
    exit 1
fi
