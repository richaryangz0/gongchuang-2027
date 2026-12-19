#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="$ROOT/pi4/motion"
VISION="$ROOT/pi4/vision/detect"
cmake -S "$SRC" -B "$SRC/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$SRC/build" --parallel 2
ctest --test-dir "$SRC/build" --output-on-failure
python3 -m unittest discover -s "$ROOT/pi4/tests" -v
python3 -m compileall -q "$ROOT/pi4/tools" "$SRC/tools" "$SRC"/*.py

# v2 链路使用临时 PTY 和本机 UDP。关节正解测试用 NumPy，3D 网格与 Open3D 留在开发机。
python3 "$ROOT/pi4/sim/tests/test_f407sim.py"
python3 "$ROOT/pi4/sim/tests/test_mechanism.py"
python3 "$ROOT/pi4/sim/tests/test_match.py"
python3 "$ROOT/pi4/sim/tests/test_raw_alignment.py"
python3 "$ROOT/pi4/sim/tests/test_runtime.py"
python3 "$ROOT/pi4/sim/tests/test_chassis.py"
python3 "$ROOT/pi4/sim/tests/test_link.py"

# ---------------------------------------------------------------- 视觉测试
# 脚本级 [SKIP] 记账：脚本 exit 0 只表示"没失败"，整套被跳过（环境能力缺失，例如
# 22.04 的 OpenCV 没链 QUIRC）时退出码与"通过"无法区分。这里统一收集 [SKIP] 行并
# 打印汇总；CI 上设 CI_STRICT_NO_SKIP=1 时，未登记在 ALLOWED_SKIPS 的跳过判红，
# 避免"整套静默跳过"退化成零覆盖。
SKIP_TOTAL=0
SKIP_DETAIL=""
# 已登记的已知跳过（按 [SKIP] 行里的原因标识匹配）。新增跳过必须在这里登记并写原因。
ALLOWED_SKIPS="charuco_board_image"

skip_allowed() {
    local line="$1" tok
    for tok in $ALLOWED_SKIPS; do
        case "$line" in *"$tok"*) return 0 ;; esac
    done
    return 1
}

run_py() {
    local path="$1" out rc=0 line
    out=$(python3 "$path" 2>&1) || rc=$?
    printf '%s\n' "$out"
    while IFS= read -r line; do
        case "$line" in
        '[SKIP]'*)
            SKIP_TOTAL=$((SKIP_TOTAL + 1))
            SKIP_DETAIL="${SKIP_DETAIL}  $(basename "$path"): ${line}"$'\n'
            if [ "${CI_STRICT_NO_SKIP:-0}" = "1" ] && ! skip_allowed "$line"; then
                echo "[ci] 严格模式：未登记的跳过 -> ${line}"
                rc=1
            fi
            ;;
        esac
    done <<< "$out"
    return "$rc"
}

# 视觉检测器：先只做语法编译 + 相机解析测试（合成图测试依赖的 PNG 在仓库里，
# 但 .venv 体积大且不入库，用 -x 排除；CI 上本来也没有 .venv）
python3 -m compileall -q -x '(\.venv|__pycache__)' "$VISION"
run_py "$VISION/tests/test_camera_spec.py"
run_py "$VISION/tests/test_start_synthetic.py"
run_py "$VISION/tests/test_block_synthetic.py"
run_py "$VISION/tests/test_grasp_geom.py"
run_py "$VISION/tests/test_placement_geom.py"
run_py "$VISION/tests/test_obs_lines.py"
run_py "$VISION/tests/test_qr_sampling.py"
run_py "$VISION/tests/test_stop_detect.py"
run_py "$VISION/tests/test_turntable.py"
# 抓取校验（grasp_ok）：抬升窗口物块面积一致性判定（Issue #62）
run_py "$VISION/tests/test_verify_grasp_synthetic.py"
# 检测器合成回归：盘/环/二维码/场地坐标换算
# （2026-12-09 补：这 6 套此前不在 CI 里，和 test_calib_intr 一样属于"红了没人知道"的风险面）
run_py "$VISION/tests/test_disk_synthetic.py"
run_py "$VISION/tests/test_ring_synthetic.py"
run_py "$VISION/tests/test_ring_ladder.py"
run_py "$VISION/tests/test_ring_radial.py"
run_py "$VISION/tests/test_qr_synthetic.py"
run_py "$VISION/tests/test_qr_bench.py"
run_py "$VISION/tests/test_geo.py"
# 内参标定自检：合成图按已知内参渲染 -> 反推必须回到真值。
# 2026-12-09 前它从未进过 CI，红了两套环境没人发现（见 PR #43）。
run_py "$VISION/tests/test_calib_intr.py"

if [ "${SKIP_TOTAL:-0}" -gt 0 ]; then
    echo "[ci] 视觉测试共跳过 ${SKIP_TOTAL} 项："
    printf '%s' "$SKIP_DETAIL"
fi

# 决策层：任务码解析 + 观测解析 + 抓取子状态机 + 主状态机 + 薄壳E2E（纯逻辑/localhost，不依赖相机）
python3 "$ROOT/pi4/decision/tests/test_task_code.py"
python3 "$ROOT/pi4/decision/tests/test_observations.py"
python3 "$ROOT/pi4/decision/tests/test_pick.py"
python3 "$ROOT/pi4/decision/tests/test_engine.py"
python3 "$ROOT/pi4/decision/tests/test_main.py"
